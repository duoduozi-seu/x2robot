"""基于 base_link +Z 竖直先验的 4-DoF 货架位姿矫正模块（独立可插拔）。

核心假设：
- 货架坐标系 shelf_base 的 +Z 轴与机器人 base_link 的 +Z 轴严格平行且同向。
- 若贴 AprilTag 的板子相对货架正面有固定倾角，该倾角由 coffee_shelf_layout.yaml 中的
  tag_in_shelf_base.rpy_deg 描述，本模块仅约束 shelf_base 相对 base_link 竖直。

参数化与求解（4-DoF 约束 PnP）：
- 未知量为 (yaw, tx, ty, tz)：
    R_cam_shelf(yaw) = R_cam_base @ Rz(yaw)
    t_cam_shelf      = [tx, ty, tz]^T
- 先用去畸变归一化射线对多个 yaw 候选做线性最小二乘求平移初值（消除单 Tag IPPE 翻面歧义），
  再用 Levenberg-Marquardt 最小化全部 AprilTag 角点的精确像素重投影误差。
"""

from __future__ import annotations

import logging
import math
from typing import Callable, Optional, Sequence, Tuple

import cv2
import numpy as np
from scipy.optimize import least_squares

logger = logging.getLogger(__name__)

# 供 ShelfLocator 调用的统一矫正器签名：
# (t_cam_shelf_init, all_obj_shelf, all_img_px, camera_matrix, dist_coeffs) -> t_cam_shelf
ShelfPoseRefiner = Callable[
    [np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray], np.ndarray
]

_ZEROS_3 = np.zeros(3, dtype=np.float64)


def _rz(yaw_rad: float) -> np.ndarray:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    return np.array(
        [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )


def _solve_translation_linear(
    pts_rot_cam: np.ndarray, uv_norm: np.ndarray
) -> Optional[np.ndarray]:
    """固定旋转后，由去畸变归一化像点线性最小二乘求解平移 t_cam_shelf。"""
    n = len(pts_rot_cam)
    a = np.zeros((2 * n, 3), dtype=np.float64)
    b = np.zeros(2 * n, dtype=np.float64)
    u = uv_norm[:, 0]
    v = uv_norm[:, 1]
    a[0::2, 0] = 1.0
    a[0::2, 2] = -u
    b[0::2] = u * pts_rot_cam[:, 2] - pts_rot_cam[:, 0]
    a[1::2, 1] = 1.0
    a[1::2, 2] = -v
    b[1::2] = v * pts_rot_cam[:, 2] - pts_rot_cam[:, 1]

    t_sol, _, rank, _ = np.linalg.lstsq(a, b, rcond=None)
    if rank < 3 or not np.all(np.isfinite(t_sol)):
        return None
    if np.any(pts_rot_cam[:, 2] + t_sol[2] <= 1e-3):
        return None
    return t_sol


def _reprojection_residuals(
    params: np.ndarray,
    obj_pts: np.ndarray,
    img_pts: np.ndarray,
    r_cam_base: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
) -> np.ndarray:
    r_cs = r_cam_base @ _rz(float(params[0]))
    pts_cam = obj_pts @ r_cs.T + params[1:4]
    z_min = float(np.min(pts_cam[:, 2]))
    if z_min <= 1e-3:
        return np.full(2 * len(obj_pts), 1e4 * (1.0 - z_min), dtype=np.float64)
    proj, _ = cv2.projectPoints(
        pts_cam.reshape(-1, 1, 3),
        _ZEROS_3,
        _ZEROS_3,
        camera_matrix,
        dist_coeffs,
    )
    return (proj.reshape(-1, 2) - img_pts).ravel()


def _angle_diff_rad(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def refine_shelf_pose_vertical_4dof(
    t_cam_shelf_init: np.ndarray,
    obj_pts_shelf: np.ndarray,
    img_pts_px: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    t_base_cam: np.ndarray,
) -> np.ndarray:
    """在 shelf_base +Z // base_link +Z 约束下执行 4-DoF 联合重投影优化。"""
    t_init = np.asarray(t_cam_shelf_init, dtype=np.float64).reshape(4, 4)
    obj = np.asarray(obj_pts_shelf, dtype=np.float64).reshape(-1, 3)
    img = np.asarray(img_pts_px, dtype=np.float64).reshape(-1, 2)
    k_mat = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
    dist = (
        np.zeros(5, dtype=np.float64)
        if dist_coeffs is None or np.size(dist_coeffs) == 0
        else np.asarray(dist_coeffs, dtype=np.float64).ravel()
    )
    t_bc = np.asarray(t_base_cam, dtype=np.float64).reshape(4, 4)

    if len(obj) < 2 or len(obj) != len(img):
        return t_init.copy()

    r_base_cam = t_bc[:3, :3]
    r_cam_base = r_base_cam.T
    uv_norm = cv2.undistortPoints(
        img.reshape(-1, 1, 2), k_mat, dist
    ).reshape(-1, 2)

    # 由 6-DoF 初值提取最近的纯 Z 轴 yaw，再叠加 12 方向粗搜以规避单 Tag IPPE 翻面
    r_bs_init = r_base_cam @ t_init[:3, :3]
    yaw_init = math.atan2(
        float(r_bs_init[1, 0] - r_bs_init[0, 1]),
        float(r_bs_init[0, 0] + r_bs_init[1, 1]),
    )
    yaw_candidates: Sequence[float] = [yaw_init] + list(
        np.linspace(-math.pi, math.pi, 12, endpoint=False)
    )

    scored_seeds: list[Tuple[float, np.ndarray]] = []
    for yaw in yaw_candidates:
        pts_rot = obj @ (r_cam_base @ _rz(yaw)).T
        t_lin = _solve_translation_linear(pts_rot, uv_norm)
        if t_lin is None:
            continue
        x0 = np.array([yaw, t_lin[0], t_lin[1], t_lin[2]], dtype=np.float64)
        res = _reprojection_residuals(x0, obj, img, r_cam_base, k_mat, dist)
        cost = float(np.dot(res, res))
        if math.isfinite(cost):
            scored_seeds.append((cost, x0))

    if not scored_seeds:
        logger.warning("4-DoF 竖直约束 PnP 未找到有效初值，回退至原始 6-DoF 位姿。")
        return t_init.copy()

    scored_seeds.sort(key=lambda item: item[0])
    chosen_seeds: list[np.ndarray] = [scored_seeds[0][1]]
    for _, seed in scored_seeds[1:]:
        if _angle_diff_rad(float(seed[0]), float(chosen_seeds[0][0])) > math.radians(20.0):
            chosen_seeds.append(seed)
            break

    best_cost = float("inf")
    best_x: Optional[np.ndarray] = None
    for seed in chosen_seeds:
        sol = least_squares(
            _reprojection_residuals,
            seed,
            args=(obj, img, r_cam_base, k_mat, dist),
            method="lm",
            xtol=1e-10,
            ftol=1e-10,
            gtol=1e-10,
            max_nfev=100,
        )
        if not np.all(np.isfinite(sol.x)):
            continue
        pts_cam = obj @ (r_cam_base @ _rz(float(sol.x[0]))).T + sol.x[1:4]
        if np.any(pts_cam[:, 2] <= 1e-3):
            continue
        cost = float(np.dot(sol.fun, sol.fun))
        if cost < best_cost:
            best_cost = cost
            best_x = sol.x

    if best_x is None:
        logger.warning("4-DoF 竖直约束 PnP 优化未收敛，回退至原始 6-DoF 位姿。")
        return t_init.copy()

    t_out = np.eye(4, dtype=np.float64)
    t_out[:3, :3] = r_cam_base @ _rz(float(best_x[0]))
    t_out[:3, 3] = best_x[1:4]
    return t_out


def make_vertical_4dof_refiner(
    t_base_cam: Optional[np.ndarray],
    enabled: bool = True,
) -> Optional[ShelfPoseRefiner]:
    """创建可传给 ShelfLocator 的 4-DoF 竖直约束矫正器；关闭或无 TF 时返回 None。"""
    if not enabled or t_base_cam is None:
        return None
    t_bc = np.asarray(t_base_cam, dtype=np.float64).reshape(4, 4).copy()
    return lambda t_init, obj, img, k, d: refine_shelf_pose_vertical_4dof(
        t_init, obj, img, k, d, t_bc
    )
