"""Ada5000 双独立 FastAPI 服务客户端（:8000 选盒分割 + :8001 双目视差）。

严格对接接口契约：
- 服务一（mask_server_url，默认 :8000）：
  - GET  /health
  - POST /api/v1/target_mask
  - POST /api/v1/debug/yolo
  - POST /api/v1/debug/sam2
- 服务二（stereo_server_url，默认 :8001）：
  - GET  /health
  - POST /api/v1/disparity
- 联合调度 infer_pair()：
  - dispatch_mode="sequential"（默认）：先调 :8000，若 has_target=False 跳过 :8001
  - dispatch_mode="parallel"：用同一 request_id 并发请求 :8000 与 :8001
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from datetime import datetime
import json
import logging
from typing import Any, Dict, List, Optional, Sequence
import uuid

import numpy as np
import requests

from .codec import (
    decode_disparity_lz4_b64,
    decode_mask_png_b64,
    encode_png_lossless,
)

logger = logging.getLogger(__name__)


class RemoteServiceError(RuntimeError):
    """远程 Ada5000 服务调用异常。"""

    def __init__(
        self,
        message: str,
        *,
        service: str = "",
        status_code: Optional[int] = None,
        detail: Any = None,
    ):
        super().__init__(message)
        self.service = service
        self.status_code = status_code
        self.detail = detail


class SlotNotOccupiedError(RemoteServiceError):
    """强制指定的目标槽位未占用（服务端返回 HTTP 422）。"""


@dataclass
class TargetMaskResponse:
    """服务一 (:8000) POST /api/v1/target_mask 响应对象。"""

    ok: bool
    request_id: str
    has_target: bool
    yolo_mode: str = ""
    slots: List[Dict[str, Any]] = field(default_factory=list)
    target_slot_id: Optional[int] = None
    target_bbox_warp: Optional[List[float]] = None
    target_quad_orig: Optional[List[List[float]]] = None
    target_bbox_orig: Optional[List[float]] = None
    target_center_orig: Optional[List[float]] = None
    target_mask_orig: Optional[np.ndarray] = None  # uint8 (H_rgb, W_rgb) 0/255
    mask_shape: Optional[List[int]] = None
    timing_ms: Dict[str, Any] = field(default_factory=dict)
    raw_json: Dict[str, Any] = field(default_factory=dict)


@dataclass
class DisparityResponse:
    """服务二 (:8001) POST /api/v1/disparity 响应对象。"""

    ok: bool
    request_id: str
    disparity: np.ndarray  # float16 (H_rect, W_rect)
    disparity_shape: List[int]
    disparity_dtype: str = "float16"
    timing_ms: Dict[str, Any] = field(default_factory=dict)
    raw_json: Dict[str, Any] = field(default_factory=dict)


@dataclass
class PairInferenceResult:
    """双服务联合推理结果。"""

    request_id: str
    dispatch_mode: str
    mask_result: TargetMaskResponse
    disparity_result: Optional[DisparityResponse]
    skipped_stereo: bool


def generate_request_id(prefix: str = "grasp") -> str:
    """生成贯穿双服务端与本地 debug_dumps 的唯一 request_id。"""
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    short_uid = uuid.uuid4().hex[:6]
    return f"{prefix}_{ts}_{short_uid}"


def _extract_error_detail(resp: requests.Response) -> Any:
    try:
        payload = resp.json()
        return payload.get("detail", payload)
    except Exception:
        return resp.text[:500]


def _validate_server_url(url: str, label: str) -> str:
    cleaned = (url or "").strip().rstrip("/")
    if not cleaned or "<ADA5000_IP>" in cleaned:
        raise ValueError(
            f"{label} 未配置有效地址（当前值：{url!r}）。"
            "请在 config/grasp_pipeline.yaml 中填写局域网 Ada5000 IP，或通过 CLI 参数传入。"
        )
    return cleaned


class DualRemoteClient:
    """局域网 Ada5000 双独立 FastAPI 服务客户端。"""

    def __init__(
        self,
        mask_server_url: str,
        stereo_server_url: str,
        *,
        mask_timeout_sec: float = 180.0,
        stereo_timeout_sec: float = 60.0,
        dispatch_mode: str = "sequential",
        save_debug_on_server: bool = True,
        default_priority_order: Optional[Sequence[int]] = None,
        session: Optional[requests.Session] = None,
    ):
        self.mask_server_url = (mask_server_url or "").strip().rstrip("/")
        self.stereo_server_url = (stereo_server_url or "").strip().rstrip("/")
        self.mask_timeout_sec = float(mask_timeout_sec)
        self.stereo_timeout_sec = float(stereo_timeout_sec)
        self.dispatch_mode = str(dispatch_mode).lower().strip()
        if self.dispatch_mode not in ("sequential", "parallel"):
            raise ValueError(
                f"dispatch_mode 必须为 'sequential' 或 'parallel'，收到：{dispatch_mode!r}"
            )
        self.save_debug_on_server = bool(save_debug_on_server)
        self.default_priority_order = (
            [int(x) for x in default_priority_order]
            if default_priority_order is not None
            else None
        )
        self._owns_session = session is None
        self._session = session or requests.Session()

    @classmethod
    def from_config(
        cls, remote_cfg: Dict[str, Any], session: Optional[requests.Session] = None
    ) -> "DualRemoteClient":
        return cls(
            mask_server_url=str(remote_cfg["mask_server_url"]),
            stereo_server_url=str(remote_cfg["stereo_server_url"]),
            mask_timeout_sec=float(remote_cfg.get("mask_timeout_sec", 180.0)),
            stereo_timeout_sec=float(remote_cfg.get("stereo_timeout_sec", 60.0)),
            dispatch_mode=str(remote_cfg.get("dispatch_mode", "sequential")),
            save_debug_on_server=bool(remote_cfg.get("save_debug_on_server", True)),
            default_priority_order=remote_cfg.get("priority_order"),
            session=session,
        )

    def close(self) -> None:
        if self._owns_session and self._session is not None:
            self._session.close()

    def __enter__(self) -> "DualRemoteClient":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # ------------------------------------------------------------------
    # 服务一：2D 选盒与分割服务 (:8000)
    # ------------------------------------------------------------------

    def check_mask_health(self, timeout_sec: float = 5.0) -> Dict[str, Any]:
        """GET :8000/health"""
        base = _validate_server_url(self.mask_server_url, "remote.mask_server_url")
        url = f"{base}/health"
        try:
            resp = self._session.get(url, timeout=timeout_sec)
        except requests.RequestException as exc:
            raise RemoteServiceError(
                f"无法连接选盒分割服务 {url}：{exc}", service="mask_server"
            ) from exc
        if resp.status_code != 200:
            detail = _extract_error_detail(resp)
            raise RemoteServiceError(
                f"选盒分割服务健康检查失败 (HTTP {resp.status_code})：{detail}",
                service="mask_server",
                status_code=resp.status_code,
                detail=detail,
            )
        return resp.json()

    def request_target_mask(
        self,
        lane_warp_rgb: np.ndarray,
        orig_rgb: np.ndarray,
        homography_H: np.ndarray | Sequence[Sequence[float]],
        *,
        request_id: Optional[str] = None,
        target_slot_id: Optional[int] = None,
        priority_order: Optional[Sequence[int]] = None,
        save_debug: Optional[bool] = None,
    ) -> TargetMaskResponse:
        """POST :8000/api/v1/target_mask（multipart/form-data 无损 PNG + meta JSON）。"""
        base = _validate_server_url(self.mask_server_url, "remote.mask_server_url")
        url = f"{base}/api/v1/target_mask"
        req_id = request_id or generate_request_id()

        H = np.asarray(homography_H, dtype=np.float64)
        if H.shape != (3, 3) or not np.isfinite(H).all():
            raise ValueError(f"homography_H 必须为有限 3×3 矩阵，当前 shape={H.shape}")

        meta: Dict[str, Any] = {
            "request_id": req_id,
            "homography_H": H.tolist(),
            "save_debug": (
                self.save_debug_on_server if save_debug is None else bool(save_debug)
            ),
        }
        if target_slot_id is not None:
            meta["target_slot_id"] = int(target_slot_id)
        order = priority_order if priority_order is not None else self.default_priority_order
        if order is not None:
            meta["priority_order"] = [int(x) for x in order]

        warp_png = encode_png_lossless(lane_warp_rgb)
        orig_png = encode_png_lossless(orig_rgb)

        files = {
            "lane_warp_rgb": ("lane_warp_rgb.png", warp_png, "image/png"),
            "orig_rgb": ("orig_rgb.png", orig_png, "image/png"),
        }
        data = {"meta": json.dumps(meta, ensure_ascii=False)}

        try:
            resp = self._session.post(
                url, files=files, data=data, timeout=self.mask_timeout_sec
            )
        except requests.RequestException as exc:
            raise RemoteServiceError(
                f"请求 {url} 失败（request_id={req_id}）：{exc}",
                service="mask_server",
            ) from exc

        if resp.status_code == 422:
            detail = _extract_error_detail(resp)
            raise SlotNotOccupiedError(
                f"目标槽位未占用或请求参数校验失败 (HTTP 422, target_slot_id={target_slot_id})：{detail}",
                service="mask_server",
                status_code=422,
                detail=detail,
            )

        if resp.status_code < 200 or resp.status_code >= 300:
            detail = _extract_error_detail(resp)
            raise RemoteServiceError(
                f"选盒分割服务返回错误 (HTTP {resp.status_code})：{detail}",
                service="mask_server",
                status_code=resp.status_code,
                detail=detail,
            )

        payload = resp.json()
        has_target = bool(payload.get("has_target", False))
        mask_arr: Optional[np.ndarray] = None
        mask_shape = payload.get("mask_shape")
        if has_target:
            b64_mask = payload.get("target_mask_orig_png_b64")
            if not b64_mask:
                raise RemoteServiceError(
                    "服务端返回 has_target=True 但缺少 target_mask_orig_png_b64",
                    service="mask_server",
                    status_code=resp.status_code,
                    detail=payload,
                )
            exp_shape = (int(orig_rgb.shape[0]), int(orig_rgb.shape[1]))
            mask_arr = decode_mask_png_b64(b64_mask, expected_shape=exp_shape)
            if mask_shape is not None and tuple(int(v) for v in mask_shape) != exp_shape:
                raise RemoteServiceError(
                    f"服务端返回 mask_shape={mask_shape} 与原图尺寸 {exp_shape} 不一致",
                    service="mask_server",
                    status_code=resp.status_code,
                    detail=payload,
                )

        return TargetMaskResponse(
            ok=bool(payload.get("ok", True)),
            request_id=str(payload.get("request_id", req_id)),
            has_target=has_target,
            yolo_mode=str(payload.get("yolo_mode", "")),
            slots=list(payload.get("slots") or []),
            target_slot_id=(
                int(payload["target_slot_id"])
                if payload.get("target_slot_id") is not None
                else None
            ),
            target_bbox_warp=payload.get("target_bbox_warp"),
            target_quad_orig=payload.get("target_quad_orig"),
            target_bbox_orig=payload.get("target_bbox_orig"),
            target_center_orig=payload.get("target_center_orig"),
            target_mask_orig=mask_arr,
            mask_shape=[int(v) for v in mask_shape] if mask_shape is not None else None,
            timing_ms=dict(payload.get("timing_ms") or {}),
            raw_json=payload,
        )

    def debug_yolo(
        self,
        lane_warp_rgb: np.ndarray,
        *,
        request_id: Optional[str] = None,
        priority_order: Optional[Sequence[int]] = None,
        save_debug: Optional[bool] = None,
    ) -> Dict[str, Any]:
        """POST :8000/api/v1/debug/yolo 单接口调试。"""
        base = _validate_server_url(self.mask_server_url, "remote.mask_server_url")
        url = f"{base}/api/v1/debug/yolo"
        req_id = request_id or generate_request_id(prefix="dbg_yolo")
        meta: Dict[str, Any] = {
            "request_id": req_id,
            "save_debug": (
                self.save_debug_on_server if save_debug is None else bool(save_debug)
            ),
        }
        order = priority_order if priority_order is not None else self.default_priority_order
        if order is not None:
            meta["priority_order"] = [int(x) for x in order]

        files = {
            "lane_warp_rgb": (
                "lane_warp_rgb.png",
                encode_png_lossless(lane_warp_rgb),
                "image/png",
            )
        }
        data = {"meta": json.dumps(meta, ensure_ascii=False)}
        try:
            resp = self._session.post(
                url, files=files, data=data, timeout=self.mask_timeout_sec
            )
        except requests.RequestException as exc:
            raise RemoteServiceError(
                f"请求 {url} 失败：{exc}", service="mask_server"
            ) from exc
        if resp.status_code < 200 or resp.status_code >= 300:
            detail = _extract_error_detail(resp)
            raise RemoteServiceError(
                f"debug_yolo 返回错误 (HTTP {resp.status_code})：{detail}",
                service="mask_server",
                status_code=resp.status_code,
                detail=detail,
            )
        return resp.json()

    def debug_sam2(
        self,
        orig_rgb: np.ndarray,
        bbox_orig: Sequence[float],
        *,
        center_point: Optional[Sequence[float]] = None,
        request_id: Optional[str] = None,
        save_debug: Optional[bool] = None,
    ) -> Dict[str, Any]:
        """POST :8000/api/v1/debug/sam2 单接口调试（自动附带解码后的 target_mask_orig）。"""
        base = _validate_server_url(self.mask_server_url, "remote.mask_server_url")
        url = f"{base}/api/v1/debug/sam2"
        req_id = request_id or generate_request_id(prefix="dbg_sam2")
        meta: Dict[str, Any] = {
            "request_id": req_id,
            "bbox_orig": [float(v) for v in bbox_orig],
            "save_debug": (
                self.save_debug_on_server if save_debug is None else bool(save_debug)
            ),
        }
        if center_point is not None:
            meta["center_point"] = [float(v) for v in center_point]

        files = {
            "orig_rgb": ("orig_rgb.png", encode_png_lossless(orig_rgb), "image/png"),
        }
        data = {"meta": json.dumps(meta, ensure_ascii=False)}
        try:
            resp = self._session.post(
                url, files=files, data=data, timeout=self.mask_timeout_sec
            )
        except requests.RequestException as exc:
            raise RemoteServiceError(
                f"请求 {url} 失败：{exc}", service="mask_server"
            ) from exc
        if resp.status_code < 200 or resp.status_code >= 300:
            detail = _extract_error_detail(resp)
            raise RemoteServiceError(
                f"debug_sam2 返回错误 (HTTP {resp.status_code})：{detail}",
                service="mask_server",
                status_code=resp.status_code,
                detail=detail,
            )
        payload = resp.json()
        if payload.get("target_mask_orig_png_b64"):
            payload["target_mask_orig"] = decode_mask_png_b64(
                payload["target_mask_orig_png_b64"],
                expected_shape=(int(orig_rgb.shape[0]), int(orig_rgb.shape[1])),
            )
        return payload

    # ------------------------------------------------------------------
    # 服务二：双目视差算子服务 (:8001)
    # ------------------------------------------------------------------

    def check_stereo_health(self, timeout_sec: float = 5.0) -> Dict[str, Any]:
        """GET :8001/health"""
        base = _validate_server_url(self.stereo_server_url, "remote.stereo_server_url")
        url = f"{base}/health"
        try:
            resp = self._session.get(url, timeout=timeout_sec)
        except requests.RequestException as exc:
            raise RemoteServiceError(
                f"无法连接双目视差服务 {url}：{exc}", service="stereo_server"
            ) from exc
        if resp.status_code != 200:
            detail = _extract_error_detail(resp)
            raise RemoteServiceError(
                f"双目视差服务健康检查失败 (HTTP {resp.status_code})：{detail}",
                service="stereo_server",
                status_code=resp.status_code,
                detail=detail,
            )
        return resp.json()

    def request_disparity(
        self,
        left_rect: np.ndarray,
        right_rect: np.ndarray,
        *,
        request_id: Optional[str] = None,
        save_debug: Optional[bool] = None,
    ) -> DisparityResponse:
        """POST :8001/api/v1/disparity（multipart/form-data 无损 PNG + float16 LZ4 视差解压）。"""
        base = _validate_server_url(self.stereo_server_url, "remote.stereo_server_url")
        url = f"{base}/api/v1/disparity"
        req_id = request_id or generate_request_id()

        if left_rect.shape[:2] != right_rect.shape[:2]:
            raise ValueError(
                f"双目极线校正图尺寸不一致：left={left_rect.shape[:2]}, right={right_rect.shape[:2]}"
            )

        meta: Dict[str, Any] = {
            "request_id": req_id,
            "save_debug": (
                self.save_debug_on_server if save_debug is None else bool(save_debug)
            ),
        }
        files = {
            "left_rect": ("left_rect.png", encode_png_lossless(left_rect), "image/png"),
            "right_rect": ("right_rect.png", encode_png_lossless(right_rect), "image/png"),
        }
        data = {"meta": json.dumps(meta, ensure_ascii=False)}

        try:
            resp = self._session.post(
                url, files=files, data=data, timeout=self.stereo_timeout_sec
            )
        except requests.RequestException as exc:
            raise RemoteServiceError(
                f"请求 {url} 失败（request_id={req_id}）：{exc}",
                service="stereo_server",
            ) from exc

        if resp.status_code < 200 or resp.status_code >= 300:
            detail = _extract_error_detail(resp)
            raise RemoteServiceError(
                f"双目视差服务返回错误 (HTTP {resp.status_code})：{detail}",
                service="stereo_server",
                status_code=resp.status_code,
                detail=detail,
            )

        payload = resp.json()
        disp_shape = payload.get("disparity_shape")
        disp_dtype = str(payload.get("disparity_dtype", "float16"))
        disp_b64 = payload.get("disparity_lz4_b64")
        if not disp_b64 or not disp_shape:
            raise RemoteServiceError(
                "双目视差服务响应缺少 disparity_lz4_b64 或 disparity_shape",
                service="stereo_server",
                status_code=resp.status_code,
                detail=payload,
            )

        exp_shape = (int(left_rect.shape[0]), int(left_rect.shape[1]))
        disparity = decode_disparity_lz4_b64(
            disp_b64,
            disp_shape,
            disparity_dtype=disp_dtype,
            expected_shape=exp_shape,
        )

        return DisparityResponse(
            ok=bool(payload.get("ok", True)),
            request_id=str(payload.get("request_id", req_id)),
            disparity=disparity,
            disparity_shape=[int(v) for v in disp_shape],
            disparity_dtype=disp_dtype,
            timing_ms=dict(payload.get("timing_ms") or {}),
            raw_json=payload,
        )

    # ------------------------------------------------------------------
    # 双服务联合调度（sequential / parallel）
    # ------------------------------------------------------------------

    def infer_pair(
        self,
        lane_warp_rgb: np.ndarray,
        orig_rgb: np.ndarray,
        homography_H: np.ndarray | Sequence[Sequence[float]],
        left_rect: np.ndarray,
        right_rect: np.ndarray,
        *,
        request_id: Optional[str] = None,
        target_slot_id: Optional[int] = None,
        priority_order: Optional[Sequence[int]] = None,
        save_debug: Optional[bool] = None,
        dispatch_mode: Optional[str] = None,
    ) -> PairInferenceResult:
        """按串行或并发模式联合调用 :8000 与 :8001，共用同一 request_id。"""
        req_id = request_id or generate_request_id()
        mode = (dispatch_mode or self.dispatch_mode).lower().strip()
        if mode not in ("sequential", "parallel"):
            raise ValueError(f"不支持的 dispatch_mode={mode!r}")

        if mode == "sequential":
            mask_res = self.request_target_mask(
                lane_warp_rgb=lane_warp_rgb,
                orig_rgb=orig_rgb,
                homography_H=homography_H,
                request_id=req_id,
                target_slot_id=target_slot_id,
                priority_order=priority_order,
                save_debug=save_debug,
            )
            if not mask_res.has_target:
                logger.info(
                    "request_id=%s 选盒服务返回 has_target=False（空料道），跳过 :8001 双目视差请求。",
                    req_id,
                )
                return PairInferenceResult(
                    request_id=req_id,
                    dispatch_mode=mode,
                    mask_result=mask_res,
                    disparity_result=None,
                    skipped_stereo=True,
                )
            disp_res = self.request_disparity(
                left_rect=left_rect,
                right_rect=right_rect,
                request_id=req_id,
                save_debug=save_debug,
            )
            return PairInferenceResult(
                request_id=req_id,
                dispatch_mode=mode,
                mask_result=mask_res,
                disparity_result=disp_res,
                skipped_stereo=False,
            )

        # parallel 模式：同一 request_id 并发请求 :8000 和 :8001
        with ThreadPoolExecutor(max_workers=2) as pool:
            f_mask = pool.submit(
                self.request_target_mask,
                lane_warp_rgb,
                orig_rgb,
                homography_H,
                request_id=req_id,
                target_slot_id=target_slot_id,
                priority_order=priority_order,
                save_debug=save_debug,
            )
            f_disp = pool.submit(
                self.request_disparity,
                left_rect,
                right_rect,
                request_id=req_id,
                save_debug=save_debug,
            )
            mask_res = f_mask.result()
            disp_res = f_disp.result()

        return PairInferenceResult(
            request_id=req_id,
            dispatch_mode=mode,
            mask_result=mask_res,
            disparity_result=disp_res,
            skipped_stereo=False,
        )
