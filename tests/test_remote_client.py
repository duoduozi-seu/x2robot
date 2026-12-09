"""验收测试 3：Ada5000 双服务无损编解码与串行/并发调度客户端单测（Mock HTTP）。"""

from __future__ import annotations

import base64
import json
import threading
import time
from typing import Any, Dict, List

import lz4.frame
import numpy as np
import pytest

from grasp_box_remote.client import (
    DualRemoteClient,
    RemoteServiceError,
    SlotNotOccupiedError,
)
from grasp_box_remote.codec import (
    decode_disparity_lz4_b64,
    decode_mask_png_b64,
    decode_png_bytes,
    encode_disparity_lz4_b64,
    encode_mask_png_b64,
    encode_png_lossless,
)


class _FakeResponse:
    def __init__(self, status_code: int, payload: Any):
        self.status_code = status_code
        self._payload = payload
        self.text = json.dumps(payload) if not isinstance(payload, str) else payload

    def json(self):
        return self._payload


class _MockSession:
    """线程安全的 Mock requests.Session，校验双端口请求路由、PNG/meta 载荷与并发行为。"""

    def __init__(
        self,
        *,
        has_target: bool = True,
        mask_status: int = 200,
        mask_error_detail: str = "slot not occupied",
        mask_arr: np.ndarray | None = None,
        disp_arr: np.ndarray | None = None,
        barrier: threading.Barrier | None = None,
    ):
        self.has_target = has_target
        self.mask_status = mask_status
        self.mask_error_detail = mask_error_detail
        self.mask_arr = mask_arr
        self.disp_arr = disp_arr
        self.barrier = barrier
        self.calls: List[Dict[str, Any]] = []
        self._lock = threading.Lock()

    def get(self, url: str, timeout: float = 5.0):
        with self._lock:
            self.calls.append({"method": "GET", "url": url, "timeout": timeout})
        if ":8000/health" in url:
            return _FakeResponse(
                200,
                {
                    "service": "box_mask",
                    "yolo_mode": "ultralytics",
                    "yolo_ready": True,
                    "sam2_ready": True,
                },
            )
        if ":8001/health" in url:
            return _FakeResponse(
                200,
                {
                    "service": "stereo_disparity",
                    "stereo_ready": True,
                    "fp16": True,
                },
            )
        return _FakeResponse(404, {"detail": "not found"})

    def post(self, url: str, files=None, data=None, timeout: float = 60.0):
        meta = json.loads(data["meta"]) if data and "meta" in data else {}
        with self._lock:
            self.calls.append(
                {
                    "method": "POST",
                    "url": url,
                    "meta": meta,
                    "file_keys": sorted(files.keys()) if files else [],
                    "files": files,
                    "timeout": timeout,
                    "time": time.monotonic(),
                }
            )

        if self.barrier is not None and (
            "/api/v1/target_mask" in url or "/api/v1/disparity" in url
        ):
            # 若两个请求不是并发发起，Barrier 会在 timeout 后抛出 BrokenBarrierError
            self.barrier.wait(timeout=3.0)

        if url.endswith("/api/v1/target_mask"):
            if self.mask_status != 200:
                return _FakeResponse(self.mask_status, {"detail": self.mask_error_detail})
            if not self.has_target:
                return _FakeResponse(
                    200,
                    {
                        "ok": True,
                        "request_id": meta["request_id"],
                        "has_target": False,
                        "yolo_mode": "ultralytics",
                        "slots": [],
                        "target_slot_id": None,
                        "timing_ms": {"total": 12.3},
                    },
                )
            assert self.mask_arr is not None
            return _FakeResponse(
                200,
                {
                    "ok": True,
                    "request_id": meta["request_id"],
                    "has_target": True,
                    "yolo_mode": "ultralytics",
                    "slots": [{"slot_id": 7, "occupied": True}],
                    "target_slot_id": 7,
                    "target_bbox_warp": [10.0, 20.0, 80.0, 120.0],
                    "target_quad_orig": [[50, 60], [110, 60], [110, 160], [50, 160]],
                    "target_bbox_orig": [50.0, 60.0, 110.0, 160.0],
                    "target_center_orig": [80.0, 110.0],
                    "target_mask_orig_png_b64": encode_mask_png_b64(self.mask_arr),
                    "mask_shape": list(self.mask_arr.shape),
                    "timing_ms": {"yolo": 8.0, "sam2": 32.0},
                },
            )

        if url.endswith("/api/v1/disparity"):
            assert self.disp_arr is not None
            disp_b64, disp_shape = encode_disparity_lz4_b64(self.disp_arr, dtype="float16")
            return _FakeResponse(
                200,
                {
                    "ok": True,
                    "request_id": meta["request_id"],
                    "disparity_lz4_b64": disp_b64,
                    "disparity_shape": disp_shape,
                    "disparity_dtype": "float16",
                    "timing_ms": {"stereo": 65.0},
                },
            )

        if url.endswith("/api/v1/debug/yolo"):
            return _FakeResponse(
                200,
                {"ok": True, "slots": [{"slot_id": 7, "occupied": True}], "target_slot_id": 7},
            )

        if url.endswith("/api/v1/debug/sam2"):
            assert self.mask_arr is not None
            return _FakeResponse(
                200,
                {
                    "ok": True,
                    "target_mask_orig_png_b64": encode_mask_png_b64(self.mask_arr),
                    "mask_shape": list(self.mask_arr.shape),
                    "timing_ms": {"sam2": 29.0},
                },
            )

        return _FakeResponse(404, {"detail": f"unexpected url {url}"})


def test_codecs_lossless_and_validation():
    """验证 PNG 无损编解码、Base64 PNG mask 解码、float16+LZ4 视差无损与异常拦截。"""
    rng = np.random.default_rng(123)
    img = rng.integers(0, 256, size=(120, 160, 3), dtype=np.uint8)
    png_bytes = encode_png_lossless(img)
    decoded_img = decode_png_bytes(png_bytes)
    assert np.array_equal(decoded_img, img)

    mask = np.zeros((120, 160), dtype=np.uint8)
    mask[30:90, 40:120] = 255
    mask_b64 = encode_mask_png_b64(mask)
    decoded_mask = decode_mask_png_b64(mask_b64, expected_shape=(120, 160))
    assert decoded_mask.dtype == np.uint8
    assert np.array_equal(decoded_mask, mask)
    assert set(np.unique(decoded_mask)).issubset({0, 255})

    with pytest.raises(ValueError):
        decode_mask_png_b64(mask_b64, expected_shape=(100, 160))

    disp = rng.uniform(5.0, 95.0, size=(96, 128)).astype(np.float16)
    disp_b64, disp_shape = encode_disparity_lz4_b64(disp, dtype="float16")
    assert disp_shape == [96, 128]
    decoded_disp = decode_disparity_lz4_b64(
        disp_b64, disp_shape, disparity_dtype="float16", expected_shape=(96, 128)
    )
    assert decoded_disp.dtype == np.float16
    assert np.array_equal(decoded_disp, disp)

    # 校验 NaN / Inf 拦截
    bad_disp = disp.copy()
    bad_disp[10, 10] = np.float16(np.nan)
    bad_b64 = base64.b64encode(lz4.frame.compress(bad_disp.tobytes())).decode("ascii")
    with pytest.raises(ValueError, match="NaN"):
        decode_disparity_lz4_b64(bad_b64, [96, 128], disparity_dtype="float16")

    # 校验 shape 字节数不匹配拦截
    with pytest.raises(ValueError):
        decode_disparity_lz4_b64(disp_b64, [96, 127], disparity_dtype="float16")


def test_dual_client_sequential_hit_and_empty_lane_skip():
    """验证 sequential 模式：有目标时顺序调 :8000→:8001；空料道时跳过 :8001。"""
    orig = np.full((120, 160, 3), 80, dtype=np.uint8)
    warp = np.full((160, 60, 3), 120, dtype=np.uint8)
    left = np.full((96, 128, 3), 40, dtype=np.uint8)
    right = np.full((96, 128, 3), 45, dtype=np.uint8)
    mask = np.zeros((120, 160), dtype=np.uint8)
    mask[20:80, 30:90] = 255
    disp = np.full((96, 128), 32.5, dtype=np.float16)
    H = np.eye(3, dtype=np.float64)

    # 1. 有目标：顺序调 :8000 -> :8001，且共用 request_id
    sess_hit = _MockSession(has_target=True, mask_arr=mask, disp_arr=disp)
    client = DualRemoteClient(
        "http://192.168.10.200:8000",
        "http://192.168.10.200:8001",
        dispatch_mode="sequential",
        session=sess_hit,
    )
    assert client.check_mask_health()["service"] == "box_mask"
    assert client.check_stereo_health()["service"] == "stereo_disparity"

    res = client.infer_pair(warp, orig, H, left, right, request_id="req_seq_001")
    assert res.skipped_stereo is False
    assert res.request_id == "req_seq_001"
    assert res.mask_result.has_target is True
    assert res.mask_result.target_slot_id == 7
    assert np.array_equal(res.mask_result.target_mask_orig, mask)
    assert res.disparity_result is not None
    assert np.array_equal(res.disparity_result.disparity, disp)

    post_calls = [c for c in sess_hit.calls if c["method"] == "POST"]
    assert len(post_calls) == 2
    assert post_calls[0]["url"].endswith(":8000/api/v1/target_mask")
    assert post_calls[1]["url"].endswith(":8001/api/v1/disparity")
    assert post_calls[0]["meta"]["request_id"] == "req_seq_001"
    assert post_calls[1]["meta"]["request_id"] == "req_seq_001"
    assert post_calls[0]["file_keys"] == ["lane_warp_rgb", "orig_rgb"]
    assert post_calls[1]["file_keys"] == ["left_rect", "right_rect"]

    # 验证上传 PNG 无损可还原
    uploaded_left = decode_png_bytes(post_calls[1]["files"]["left_rect"][1])
    assert np.array_equal(uploaded_left, left)

    # 2. 空料道：has_target=False，严格跳过 :8001
    sess_empty = _MockSession(has_target=False, mask_arr=mask, disp_arr=disp)
    client_empty = DualRemoteClient(
        "http://192.168.10.200:8000",
        "http://192.168.10.200:8001",
        dispatch_mode="sequential",
        session=sess_empty,
    )
    res_empty = client_empty.infer_pair(warp, orig, H, left, right, request_id="req_empty_002")
    assert res_empty.mask_result.has_target is False
    assert res_empty.disparity_result is None
    assert res_empty.skipped_stereo is True
    assert len(sess_empty.calls) == 1
    assert sess_empty.calls[0]["url"].endswith(":8000/api/v1/target_mask")


def test_dual_client_422_and_parallel_and_debug_endpoints():
    """验证 HTTP 422 未占用槽位异常处理、parallel 真并发调度与 debug 接口。"""
    orig = np.full((120, 160, 3), 80, dtype=np.uint8)
    warp = np.full((160, 60, 3), 120, dtype=np.uint8)
    left = np.full((96, 128, 3), 40, dtype=np.uint8)
    right = np.full((96, 128, 3), 45, dtype=np.uint8)
    mask = np.zeros((120, 160), dtype=np.uint8)
    mask[20:80, 30:90] = 255
    disp = np.full((96, 128), 28.0, dtype=np.float16)
    H = np.eye(3, dtype=np.float64)

    # HTTP 422
    sess_422 = _MockSession(mask_status=422, mask_error_detail="Slot 9 is empty")
    c422 = DualRemoteClient(
        "http://192.168.10.200:8000",
        "http://192.168.10.200:8001",
        session=sess_422,
    )
    with pytest.raises(SlotNotOccupiedError) as exc_info:
        c422.request_target_mask(warp, orig, H, target_slot_id=9)
    assert exc_info.value.status_code == 422
    assert isinstance(exc_info.value, RemoteServiceError)

    # Parallel 模式使用 Barrier(2) 证明 :8000 与 :8001 确实在两个线程中并发进入
    barrier = threading.Barrier(2)
    sess_par = _MockSession(has_target=True, mask_arr=mask, disp_arr=disp, barrier=barrier)
    cpar = DualRemoteClient(
        "http://192.168.10.200:8000",
        "http://192.168.10.200:8001",
        dispatch_mode="parallel",
        session=sess_par,
    )
    res_par = cpar.infer_pair(warp, orig, H, left, right, request_id="req_par_003")
    assert res_par.dispatch_mode == "parallel"
    assert res_par.skipped_stereo is False
    assert res_par.mask_result.request_id == "req_par_003"
    assert res_par.disparity_result is not None
    assert res_par.disparity_result.request_id == "req_par_003"

    # Debug 接口：yolo & sam2
    sess_dbg = _MockSession(has_target=True, mask_arr=mask, disp_arr=disp)
    cdbg = DualRemoteClient(
        "http://192.168.10.200:8000",
        "http://192.168.10.200:8001",
        session=sess_dbg,
    )
    y_res = cdbg.debug_yolo(warp)
    assert y_res["target_slot_id"] == 7
    s_res = cdbg.debug_sam2(orig, bbox_orig=[30, 20, 90, 80], center_point=[60, 50])
    assert np.array_equal(s_res["target_mask_orig"], mask)
