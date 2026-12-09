"""本地唯一标定 3D 对齐模块：disparity + Q → rectified_left → 单目 RGB 投影 → 腐蚀 mask 筛点云。

严格读取 config/head_camera_calibration.yaml 中的真源参数：
- rectification.Q (4×4)
- extrinsics.rgb_from_rectified_left.matrix_4x4 (4×4)
- cameras.rgb.camera_matrix (3×3) 与 8 参 rational_polynomial 畸变系数
"""

from __future__ import annotations

from dataclasses import dataclass
import logging

import cv2
import numpy as np

from grasp_box_vision.camera_capture import HeadCameraCalibration

logger = logging.getLogger(__name__)


@dataclass
class AlignedFrontCloud:
    """对齐至单目 RGB 光学坐标系并经 mask 筛选后的目标正面 3D 点云。"""

    points_cam: np.ndarray        # (N, 3) float64, in camera_head_front_color_optical_frame
    pixels_uv: np.ndarray         # (N, 2) float64, projected (u, v) in orig_rgb
    eroded_mask: np.ndarray       # (H_rgb, W_rgb) uint8, 0/255 实际生效的筛选 mask
    used_eroded_mask: bool
    total_valid_stereo_points: int
    total_projected_in_rgb: int
    mask_pixel_count: int


def align_disparity_to_rgb_mask(
    disparity: np.ndarray,
    target_mask_orig: np.ndarray,
    calibration: HeadCameraCalibration,
    *,
    min_depth_m: float = 0.20,
    max_depth_m: float = 2.50,
    mask_erode_px: int = 3,
    z_occlusion_tolerance_m: float = 0.03,
) -> AlignedFrontCloud:
    """将极线校正左目视差图反投影并对齐到单目 RGB，筛出目标正面 3D 点云。

    流程：
    1. 有效视差像素（disparity > 0 且有限）经 Q 反投影至 rectified_left 3D 点云，过滤 [min_depth_m, max_depth_m]；
    2. 左乘 rgb_from_rectified_left 转至单目 RGB 光学系 camera_head_front_color_optical_frame；
    3. 使用 cv2.projectPoints（含 8 参 rational_polynomial 畸变）投影至 1280×720 单目像素平面，
       并通过 3×3 局部 Z-buffer 剔除双目↔单目基线视差导致的被前景遮挡背景穿刺点；
    4. 对 target_mask_orig 执行 mask_erode_px 轻腐蚀（若腐蚀为空或无落点则自动回退原 mask），
       输出落入 mask 内的正面 3D 点云 points_cam (N, 3) 与像素坐标 pixels_uv (N, 2)。
    """
    if disparity.ndim != 2:
        raise ValueError(f"disparity 必须为二维数组，当前 shape={disparity.shape}")
    if target_mask_orig.ndim != 2:
        raise ValueError(f"target_mask_orig 必须为二维数组，当前 shape={target_mask_orig.shape}")

    rect_w, rect_h = calibration.rectification.image_size
    if disparity.shape != (rect_h, rect_w):
        raise ValueError(
            f"视差图尺寸与标定不符：收到 {disparity.shape}，标定期望 {(rect_h, rect_w)}"
        )

    rgb_w, rgb_h = calibration.rgb.image_size
    if target_mask_orig.shape != (rgb_h, rgb_w):
        raise ValueError(
            f"target_mask_orig 尺寸与单目 RGB 标定不符：收到 {target_mask_orig.shape}，"
            f"期望 {(rgb_h, rgb_w)}"
        )

    # 1. 有效视差经 Q 反投影到 rectified_left 3D 点云
    disp_f64 = np.asarray(disparity, dtype=np.float64)
    valid_disp = np.isfinite(disp_f64) & (disp_f64 > 0.0)
    v_s, u_s = np.nonzero(valid_disp)
    if v_s.size == 0:
        raise RuntimeError("视差图中没有任何有效像素（disparity > 0）")

    u_f = u_s.astype(np.float64)
    v_f = v_s.astype(np.float64)
    d_f = disp_f64[v_s, u_s]

    Q = calibration.rectification.Q
    w_hom = Q[3, 0] * u_f + Q[3, 1] * v_f + Q[3, 2] * d_f + Q[3, 3]
    good_w = np.isfinite(w_hom) & (np.abs(w_hom) > 1e-12)
    u_f, v_f, d_f, w_hom = u_f[good_w], v_f[good_w], d_f[good_w], w_hom[good_w]

    x_rect = (Q[0, 0] * u_f + Q[0, 1] * v_f + Q[0, 2] * d_f + Q[0, 3]) / w_hom
    y_rect = (Q[1, 0] * u_f + Q[1, 1] * v_f + Q[1, 2] * d_f + Q[1, 3]) / w_hom
    z_rect = (Q[2, 0] * u_f + Q[2, 1] * v_f + Q[2, 2] * d_f + Q[2, 3]) / w_hom

    depth_ok = (
        np.isfinite(x_rect)
        & np.isfinite(y_rect)
        & np.isfinite(z_rect)
        & (z_rect >= float(min_depth_m))
        & (z_rect <= float(max_depth_m))
    )
    total_valid_stereo = int(np.count_nonzero(depth_ok))
    if total_valid_stereo == 0:
        raise RuntimeError(
            f"有效深度范围 [{min_depth_m:.2f}, {max_depth_m:.2f}] m 内无任何双目 3D 点"
        )

    pts_rect = np.column_stack([x_rect[depth_ok], y_rect[depth_ok], z_rect[depth_ok]])

    # 2. 左乘 rgb_from_rectified_left 转至单目 RGB 光学系
    t_rgb_rect = calibration.rgb_from_rectified_left
    pts_rgb = pts_rect @ t_rgb_rect[:3, :3].T + t_rgb_rect[:3, 3]
    front_ok = np.isfinite(pts_rgb).all(axis=1) & (pts_rgb[:, 2] > 0.0)
    pts_rgb = pts_rgb[front_ok]
    if pts_rgb.shape[0] == 0:
        raise RuntimeError("变换到单目 RGB 光学系后所有点 Z_rgb <= 0")

    # 3. 带畸变投影到 1280×720 单目像素平面
    rvec_zero = np.zeros(3, dtype=np.float64)
    tvec_zero = np.zeros(3, dtype=np.float64)
    uv_proj, _ = cv2.projectPoints(
        pts_rgb.reshape(-1, 1, 3),
        rvec_zero,
        tvec_zero,
        calibration.rgb.camera_matrix,
        calibration.rgb.distortion_coefficients,
    )
    uv_proj = uv_proj.reshape(-1, 2)

    ui = np.rint(uv_proj[:, 0]).astype(np.int32)
    vi = np.rint(uv_proj[:, 1]).astype(np.int32)
    in_bounds = (
        np.isfinite(uv_proj).all(axis=1)
        & (ui >= 0)
        & (ui < rgb_w)
        & (vi >= 0)
        & (vi < rgb_h)
    )
    pts_in = pts_rgb[in_bounds]
    uv_in = uv_proj[in_bounds]
    ui_in = ui[in_bounds]
    vi_in = vi[in_bounds]
    total_in_rgb = int(pts_in.shape[0])
    if total_in_rgb == 0:
        raise RuntimeError("没有任何双目 3D 点投影落入单目 RGB 图像视野内")

    # 3.5 局部 3×3 Z-buffer 遮挡剔除：
    # 独立双目与单目 RGB 存在约 3cm 基线视差，双目可见的远景背景点在单目视角下会穿刺落入前景盒 mask 内；
    # 剔除显著深于同 3×3 单目像素邻域最近前景点（> z_min_3x3 + z_occlusion_tolerance_m）的被遮挡点。
    if z_occlusion_tolerance_m > 0.0:
        sentinel = np.float32(1e6)
        z_buf = np.full((rgb_h, rgb_w), sentinel, dtype=np.float32)
        np.minimum.at(z_buf, (vi_in, ui_in), pts_in[:, 2].astype(np.float32))
        z_min_3x3 = cv2.erode(z_buf, np.ones((3, 3), dtype=np.uint8), iterations=1)
        visible = pts_in[:, 2] <= (
            z_min_3x3[vi_in, ui_in].astype(np.float64) + float(z_occlusion_tolerance_m)
        )
        if np.any(visible):
            pts_in = pts_in[visible]
            uv_in = uv_in[visible]
            ui_in = ui_in[visible]
            vi_in = vi_in[visible]

    # 4. 轻腐蚀 target_mask_orig（若腐蚀为空或筛不出点云则回退原 mask）
    raw_mask = np.where(target_mask_orig > 0, 255, 0).astype(np.uint8)
    raw_pixel_count = int(np.count_nonzero(raw_mask))
    if raw_pixel_count == 0:
        raise ValueError("target_mask_orig 为全零空 mask")

    used_eroded = False
    effective_mask = raw_mask
    erode_r = int(mask_erode_px)
    if erode_r > 0:
        ksize = 2 * erode_r + 1
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ksize, ksize))
        eroded = cv2.erode(raw_mask, kernel, iterations=1)
        if np.count_nonzero(eroded) > 0:
            inside_eroded = eroded[vi_in, ui_in] > 0
            if np.count_nonzero(inside_eroded) > 0:
                effective_mask = eroded
                used_eroded = True
            else:
                logger.warning(
                    "腐蚀后 mask（erode=%d px）内无投影 3D 点，自动回退使用原 mask。", erode_r
                )
        else:
            logger.warning(
                "腐蚀后 mask（erode=%d px）为空，自动回退使用原 mask。", erode_r
            )

    inside = effective_mask[vi_in, ui_in] > 0
    points_cam = pts_in[inside]
    pixels_uv = uv_in[inside]
    if points_cam.shape[0] == 0:
        raise RuntimeError("target_mask_orig 区域内没有落入任何有效 3D 点云")

    return AlignedFrontCloud(
        points_cam=points_cam,
        pixels_uv=pixels_uv,
        eroded_mask=effective_mask,
        used_eroded_mask=used_eroded,
        total_valid_stereo_points=total_valid_stereo,
        total_projected_in_rgb=total_in_rgb,
        mask_pixel_count=int(np.count_nonzero(effective_mask)),
    )
