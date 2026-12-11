"""通道正面透视变换模块：支持手动弹窗 4 角点选与 AprilTag 自动投影切换。

核心约定：
- 4 角点顺序严格为顺时针：1: 左上(TL) → 2: 右上(TR) → 3: 右下(BR) → 4: 左下(BL)
- 单应矩阵 homography_H 严格定义为 orig_rgb → lane_warp_rgb，满足：
    [u_w, v_w, 1]^T ~ H @ [u_o, v_o, 1]^T
- 目标正视图尺寸 (W_warp, H_warp) 由固定长边 warp_max_side_px（默认 640）与宽/高比计算。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Callable, Dict, Optional, Sequence, Tuple

import cv2
import numpy as np

from .camera_capture import HeadCameraCalibration
from .shelf_locator import ShelfLocator, get_default_lane_aspect_ratio
from .shelf_pose_refiner import make_vertical_4dof_refiner


class UserCancelledError(RuntimeError):
    """用户在交互弹窗中主动取消操作。"""


@dataclass
class LaneWarpResult:
    """通道透视变换结果。"""

    lane_warp_rgb: np.ndarray
    homography_H: np.ndarray        # (3, 3) float64, orig_rgb -> lane_warp_rgb
    src_corners_orig: np.ndarray    # (4, 2) float32, TL, TR, BR, BL
    dst_corners_warp: np.ndarray    # (4, 2) float32, [[0,0],[W-1,0],[W-1,H-1],[0,H-1]]
    aspect_ratio: float             # width / height
    warp_size: Tuple[int, int]      # (W_warp, H_warp)
    mode: str = "manual"            # "manual" | "apriltag" | "preset"
    lane_id: Optional[str] = None


def parse_aspect_ratio(text: str, default_ratio: float) -> float:
    """解析用户输入的宽/高比：支持留空（默认）、小数（如 0.375）或比值（如 105:280 / 3/8）。"""
    s = (text or "").strip()
    if not s:
        return float(default_ratio)
    for sep in (":", "/"):
        if sep in s:
            parts = s.split(sep)
            if len(parts) != 2:
                raise ValueError(f"无法解析宽高比：{text!r}")
            w = float(parts[0].strip())
            h = float(parts[1].strip())
            if not (math.isfinite(w) and math.isfinite(h) and w > 0 and h > 0):
                raise ValueError(f"宽高比分子分母必须为正数：{text!r}")
            return w / h
    val = float(s)
    if not (math.isfinite(val) and val > 0):
        raise ValueError(f"宽高比必须为正数：{text!r}")
    return val


def compute_warp_size(aspect_ratio: float, warp_max_side_px: int = 640) -> Tuple[int, int]:
    """根据宽/高比（W/H）与固定长边像素计算整数 (W_warp, H_warp)。"""
    ratio = float(aspect_ratio)
    max_side = int(warp_max_side_px)
    if not math.isfinite(ratio) or ratio <= 0:
        raise ValueError(f"非法宽高比：{aspect_ratio}")
    if max_side < 16:
        raise ValueError(f"warp_max_side_px 过小：{warp_max_side_px}")

    if ratio >= 1.0:
        w = max_side
        h = max(16, int(round(max_side / ratio)))
    else:
        h = max_side
        w = max(16, int(round(max_side * ratio)))
    return w, h


def warp_lane(
    orig_rgb: np.ndarray,
    src_corners_orig: Sequence[Sequence[float]] | np.ndarray,
    aspect_ratio: float,
    warp_max_side_px: int = 640,
    mode: str = "manual",
    lane_id: Optional[str] = None,
) -> LaneWarpResult:
    """根据原图 4 角点与宽/高比计算单应矩阵 H(orig→warp) 并生成正视图。"""
    src = np.asarray(src_corners_orig, dtype=np.float32).reshape(4, 2)
    area = float(cv2.contourArea(src))
    if not np.isfinite(src).all() or area < 10.0:
        raise ValueError(f"所选 4 角点退化或面积过小（area={area:.2f} px²）")

    w_warp, h_warp = compute_warp_size(aspect_ratio, warp_max_side_px=warp_max_side_px)
    dst = np.array(
        [
            [0.0, 0.0],
            [float(w_warp - 1), 0.0],
            [float(w_warp - 1), float(h_warp - 1)],
            [0.0, float(h_warp - 1)],
        ],
        dtype=np.float32,
    )
    homography = cv2.getPerspectiveTransform(src, dst).astype(np.float64)
    lane_warp_rgb = cv2.warpPerspective(
        orig_rgb, homography, (w_warp, h_warp), flags=cv2.INTER_LINEAR
    )
    return LaneWarpResult(
        lane_warp_rgb=lane_warp_rgb,
        homography_H=homography,
        src_corners_orig=src,
        dst_corners_warp=dst,
        aspect_ratio=float(aspect_ratio),
        warp_size=(w_warp, h_warp),
        mode=mode,
        lane_id=lane_id,
    )


def map_warp_points_to_orig(
    points_warp: Sequence[Sequence[float]] | np.ndarray,
    homography_H: np.ndarray,
) -> np.ndarray:
    """用 H⁻¹ 将 lane_warp_rgb 坐标系中的 2D 点精确映射回 orig_rgb。"""
    pts = np.asarray(points_warp, dtype=np.float64).reshape(-1, 2)
    h_inv = np.linalg.inv(np.asarray(homography_H, dtype=np.float64).reshape(3, 3))
    hom = np.concatenate([pts, np.ones((len(pts), 1), dtype=np.float64)], axis=1)
    mapped = hom @ h_inv.T
    if np.any(np.abs(mapped[:, 2]) < 1e-12):
        raise ValueError("透视逆变换出现齐次坐标 w≈0 的奇异点")
    return mapped[:, :2] / mapped[:, 2:3]


def map_warp_bbox_to_orig(
    bbox_warp: Sequence[float],
    homography_H: np.ndarray,
) -> Tuple[np.ndarray, Tuple[float, float, float, float], Tuple[float, float]]:
    """复现 Ada5000 侧 H⁻¹ 单框还原逻辑：返回 (quad_4x2, bbox_xyxy, center_xy)。"""
    x1, y1, x2, y2 = [float(v) for v in bbox_warp]
    quad_warp = np.array(
        [[x1, y1], [x2, y1], [x2, y2], [x1, y2]], dtype=np.float64
    )
    quad_orig = map_warp_points_to_orig(quad_warp, homography_H)
    ox1 = float(np.min(quad_orig[:, 0]))
    oy1 = float(np.min(quad_orig[:, 1]))
    ox2 = float(np.max(quad_orig[:, 0]))
    oy2 = float(np.max(quad_orig[:, 1]))
    cx = float(np.mean(quad_orig[:, 0]))
    cy = float(np.mean(quad_orig[:, 1]))
    return quad_orig, (ox1, oy1, ox2, oy2), (cx, cy)


# ==============================================================================
# 手动弹窗 4 角点选 UI（manual_lane_corners=true）
# ==============================================================================

_CORNER_LABELS = ("1:TL", "2:TR", "3:BR", "4:BL")
_CORNER_COLORS = (
    (0, 255, 255),
    (0, 255, 0),
    (255, 180, 0),
    (255, 0, 255),
)


def _draw_corner_canvas(orig_rgb: np.ndarray, points: list[Tuple[int, int]]) -> np.ndarray:
    canvas = orig_rgb.copy()
    # 顶部提示条
    overlay = canvas.copy()
    cv2.rectangle(overlay, (0, 0), (canvas.shape[1], 44), (20, 20, 20), -1)
    cv2.addWeighted(overlay, 0.72, canvas, 0.28, 0.0, canvas)

    next_hint = (
        f"Next: {_CORNER_LABELS[len(points)]}"
        if len(points) < 4
        else "4 corners ready! Press Enter/Space to confirm"
    )
    status = (
        f"Click 4 lane corners CW (1:TL->2:TR->3:BR->4:BL) | "
        f"[z/RClick]=Undo [c]=Clear [Enter/Space]=OK [Esc/q]=Cancel | {next_hint}"
    )
    cv2.putText(
        canvas, status, (12, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (240, 240, 240), 1, cv2.LINE_AA
    )

    # 连线与半透明多边形
    if len(points) >= 2:
        pts_arr = np.asarray(points, dtype=np.int32)
        if len(points) == 4:
            poly = canvas.copy()
            cv2.fillPoly(poly, [pts_arr], (0, 200, 120))
            cv2.addWeighted(poly, 0.18, canvas, 0.82, 0.0, canvas)
            cv2.polylines(canvas, [pts_arr], isClosed=True, color=(0, 255, 160), thickness=2)
        else:
            cv2.polylines(canvas, [pts_arr], isClosed=False, color=(0, 230, 255), thickness=2)

    for idx, (x, y) in enumerate(points):
        color = _CORNER_COLORS[idx]
        cv2.circle(canvas, (x, y), 6, color, -1, cv2.LINE_AA)
        cv2.circle(canvas, (x, y), 9, (0, 0, 0), 1, cv2.LINE_AA)
        cv2.putText(
            canvas,
            _CORNER_LABELS[idx],
            (x + 10, max(62, y - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            color,
            2,
            cv2.LINE_AA,
        )
    return canvas


def select_lane_manually(
    orig_rgb: np.ndarray,
    default_aspect_ratio: float,
    warp_max_side_px: int = 640,
    input_fn: Callable[[str], str] = input,
) -> LaneWarpResult:
    """弹出 OpenCV 窗口手动顺时针点选通道 4 角，输入宽/高比并预览确认。"""
    pick_win = "Select Lane 4 Corners (1:TL -> 2:TR -> 3:BR -> 4:BL)"
    preview_win = "Lane Warp Preview (Enter/Space=OK, r=Reselect, Esc/q=Cancel)"

    while True:
        points: list[Tuple[int, int]] = []

        def _on_mouse(event: int, x: int, y: int, _flags: int, _param: Any) -> None:
            if event == cv2.EVENT_LBUTTONDOWN:
                if len(points) < 4:
                    points.append((int(x), int(y)))
            elif event == cv2.EVENT_RBUTTONDOWN:
                if points:
                    points.pop()

        cv2.namedWindow(pick_win, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(pick_win, min(1280, orig_rgb.shape[1]), min(720, orig_rgb.shape[0]))
        cv2.setMouseCallback(pick_win, _on_mouse)

        confirmed = False
        try:
            while True:
                canvas = _draw_corner_canvas(orig_rgb, points)
                cv2.imshow(pick_win, canvas)
                key = cv2.waitKey(30) & 0xFF
                if cv2.getWindowProperty(pick_win, cv2.WND_PROP_VISIBLE) < 1:
                    raise UserCancelledError("用户关闭了 4 角点选窗口")
                if key in (27, ord("q"), ord("Q")):
                    raise UserCancelledError("用户取消了通道 4 角点选")
                if key in (ord("z"), ord("Z")):
                    if points:
                        points.pop()
                elif key in (ord("c"), ord("C")):
                    points.clear()
                elif key in (13, 10, 32):  # Enter / Space
                    if len(points) == 4:
                        confirmed = True
                        break
                    print("[lane_warper] 请先按顺时针点击全部 4 个角点（1:左上 → 2:右上 → 3:右下 → 4:左下）。")
        finally:
            cv2.destroyWindow(pick_win)
            cv2.waitKey(1)

        if not confirmed:
            raise UserCancelledError("未确认通道 4 角点")

        # 终端提示输入宽/高比
        while True:
            prompt = (
                f"请输入通道宽/高比 (width/height，支持小数如 0.4 或比值如 105:280；"
                f"直接回车使用默认值 {default_aspect_ratio:.4f}): "
            )
            try:
                raw_ratio = input_fn(prompt)
            except (EOFError, KeyboardInterrupt) as exc:
                raise UserCancelledError("用户中断了宽高比输入") from exc
            try:
                aspect_ratio = parse_aspect_ratio(raw_ratio, default_aspect_ratio)
                break
            except ValueError as exc:
                print(f"[lane_warper] 输入无效：{exc}，请重新输入。")

        result = warp_lane(
            orig_rgb=orig_rgb,
            src_corners_orig=points,
            aspect_ratio=aspect_ratio,
            warp_max_side_px=warp_max_side_px,
            mode="manual",
        )

        # 弹窗预览确认
        cv2.namedWindow(preview_win, cv2.WINDOW_NORMAL)
        pw, ph = result.warp_size
        cv2.resizeWindow(preview_win, max(320, pw), max(320, ph))
        preview_img = result.lane_warp_rgb.copy()
        cv2.putText(
            preview_img,
            f"{pw}x{ph} (W/H={aspect_ratio:.3f}) | Enter/Space=OK  r=Reselect  Esc/q=Cancel",
            (8, 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (0, 255, 255),
            1,
            cv2.LINE_AA,
        )

        reselect = False
        try:
            while True:
                cv2.imshow(preview_win, preview_img)
                key = cv2.waitKey(30) & 0xFF
                if cv2.getWindowProperty(preview_win, cv2.WND_PROP_VISIBLE) < 1:
                    raise UserCancelledError("用户关闭了透视预览窗口")
                if key in (13, 10, 32):  # Enter / Space
                    return result
                if key in (ord("r"), ord("R")):
                    reselect = True
                    break
                if key in (27, ord("q"), ord("Q")):
                    raise UserCancelledError("用户在透视预览阶段取消")
        finally:
            cv2.destroyWindow(preview_win)
            cv2.waitKey(1)

        if not reselect:
            return result


def acquire_lane_warp(
    orig_rgb: np.ndarray,
    lane_warp_cfg: Dict[str, Any],
    *,
    calibration: Optional[HeadCameraCalibration] = None,
    lane_id: Optional[str] = None,
    t_base_cam: Optional[np.ndarray] = None,
    input_fn: Callable[[str], str] = input,
) -> LaneWarpResult:
    """根据 lane_warp.manual_lane_corners 开关执行手动 4 角点选或 AprilTag 自动投影。"""
    manual = bool(lane_warp_cfg.get("manual_lane_corners", True))
    layout_file = lane_warp_cfg.get("shelf_layout_file", "config/coffee_shelf_layout.yaml")
    warp_max_side_px = int(lane_warp_cfg.get("warp_max_side_px", 640))
    chosen_lane = lane_id or lane_warp_cfg.get("default_lane_id", "L1_C1")

    cfg_ratio = lane_warp_cfg.get("default_aspect_ratio")
    if cfg_ratio is not None:
        default_ratio = float(cfg_ratio)
    else:
        default_ratio = get_default_lane_aspect_ratio(layout_file, lane_id=chosen_lane)

    if manual:
        return select_lane_manually(
            orig_rgb=orig_rgb,
            default_aspect_ratio=default_ratio,
            warp_max_side_px=warp_max_side_px,
            input_fn=input_fn,
        )

    if calibration is None:
        raise ValueError("manual_lane_corners=false（AprilTag 自动模式）需要提供 calibration")

    locator = ShelfLocator(layout_file)
    pose_refiner = make_vertical_4dof_refiner(
        t_base_cam, enabled=bool(lane_warp_cfg.get("vertical_z_align", True))
    )
    corners_px, lane_ratio, _ = locator.locate_and_project_lane(
        orig_rgb,
        lane_id=chosen_lane,
        camera_matrix=calibration.rgb.camera_matrix,
        dist_coeffs=calibration.rgb.distortion_coefficients,
        pose_refiner=pose_refiner,
    )
    ratio = float(cfg_ratio) if cfg_ratio is not None else lane_ratio
    return warp_lane(
        orig_rgb=orig_rgb,
        src_corners_orig=corners_px,
        aspect_ratio=ratio,
        warp_max_side_px=warp_max_side_px,
        mode="apriltag",
        lane_id=chosen_lane,
    )
