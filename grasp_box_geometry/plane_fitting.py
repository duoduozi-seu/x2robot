"""纯 NumPy + SciPy 目标正面平面拟合与中心小方块求正面中点模块。

流程：
1. 深度 MAD 去离群；
2. 向量化 RANSAC 平面拟合 + 内点 SVD 最小二乘精修；
3. 法线朝向约束：强制单位法线 normal_cam 指向盒内（dot(normal_cam, centroid_cam) > 0）；
4. 以 target_mask_orig 质心为中心、取占外接框宽高 center_patch_ratio（默认 20%）的小方块
   （点数不足时自适应放宽并告警），将方块内有效内点垂直投影到拟合平面后取各轴中位数得 center_cam。
"""

from __future__ import annotations

from dataclasses import dataclass, field
import logging
from typing import List, Tuple

import numpy as np

logger = logging.getLogger(__name__)


class PlaneFittingError(RuntimeError):
    """正面平面拟合失败或质量指标未达标。"""

    def __init__(self, message: str, result: "PlaneFitResult | None" = None):
        super().__init__(message)
        self.result = result


@dataclass
class PlaneFitResult:
    """正面平面拟合与中心小方块估计结果（表达于单目 RGB 光学坐标系）。"""

    center_cam: np.ndarray            # (3,) float64 正面中心 3D 坐标
    normal_cam: np.ndarray            # (3,) float64 单位法线（指向盒内，远离相机）
    plane_d: float                    # 平面方程 normal_cam · p + plane_d = 0
    inlier_mask: np.ndarray           # (N,) bool，与输入 points_cam 对齐
    inlier_points_cam: np.ndarray     # (K, 3) float64
    outlier_points_cam: np.ndarray    # (N-K, 3) float64
    inlier_pixels_uv: np.ndarray      # (K, 2) float64
    inlier_count: int
    total_points: int
    inlier_ratio: float
    rms_residual_m: float
    mask_centroid_uv: Tuple[float, float]
    mask_bbox_xyxy: Tuple[float, float, float, float]
    center_patch_xyxy: Tuple[float, float, float, float]
    effective_patch_ratio: float
    patch_point_count: int
    patch_expanded: bool
    quality_ok: bool
    warnings: List[str] = field(default_factory=list)


def _svd_fit_plane(points: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """用 SVD 对点集做正交最小二乘平面拟合，返回 (unit_normal, centroid)。"""
    centroid = np.mean(points, axis=0)
    centered = points - centroid
    _, _, vt = np.linalg.svd(centered, full_matrices=False)
    normal = vt[-1]
    norm = float(np.linalg.norm(normal))
    if norm < 1e-12:
        raise PlaneFittingError("点云退化，无法通过 SVD 求解有效平面法线")
    return normal / norm, centroid


def _ransac_fit_plane(
    points: np.ndarray,
    distance_threshold_m: float,
    max_iterations: int,
    seed: int = 42,
) -> Tuple[np.ndarray, float]:
    """纯 NumPy 向量化分批 RANSAC 平面拟合，返回最优候选 (unit_normal, d)。"""
    n = int(points.shape[0])
    if n < 3:
        raise PlaneFittingError(f"有效点数不足以拟合平面：n={n}")

    rng = np.random.default_rng(int(seed))
    k = max(1, int(max_iterations))
    idx = rng.integers(0, n, size=(k, 3))

    p0 = points[idx[:, 0]]
    p1 = points[idx[:, 1]]
    p2 = points[idx[:, 2]]
    normals = np.cross(p1 - p0, p2 - p0)
    norms = np.linalg.norm(normals, axis=1)
    valid = norms > 1e-8
    if not np.any(valid):
        # 极端退化情况直接回退整体 SVD
        n_svd, c_svd = _svd_fit_plane(points)
        return n_svd, -float(np.dot(n_svd, c_svd))

    normals = normals[valid] / norms[valid, None]
    offsets = -np.einsum("ij,ij->i", normals, p0[valid])

    best_count = -1
    best_rms = float("inf")
    best_normal = normals[0]
    best_d = float(offsets[0])

    # 分批评估避免大点云产生超大临时矩阵
    batch_size = 128
    thresh = float(distance_threshold_m)
    m = normals.shape[0]
    for start in range(0, m, batch_size):
        end = min(m, start + batch_size)
        bn = normals[start:end]  # (B, 3)
        bd = offsets[start:end]  # (B,)
        dist = np.abs(points @ bn.T + bd[None, :])  # (N, B)
        inliers = dist <= thresh
        counts = np.sum(inliers, axis=0)
        max_c = int(np.max(counts))
        if max_c < best_count:
            continue
        # 在同批次内选内点数最多且 RMS 最小的候选平面
        cand_indices = np.flatnonzero(counts == max_c)
        for ci in cand_indices:
            inlier_dists = dist[inliers[:, ci], ci]
            rms = float(np.sqrt(np.mean(inlier_dists ** 2))) if inlier_dists.size > 0 else float("inf")
            if max_c > best_count or (max_c == best_count and rms < best_rms):
                best_count = max_c
                best_rms = rms
                best_normal = bn[ci]
                best_d = float(bd[ci])

    return best_normal, best_d


def fit_front_plane(
    points_cam: np.ndarray,
    pixels_uv: np.ndarray,
    target_mask_orig: np.ndarray,
    *,
    depth_mad_k: float = 3.5,
    ransac_distance_threshold_m: float = 0.003,
    ransac_max_iterations: int = 600,
    min_inliers: int = 100,
    min_inlier_ratio: float = 0.35,
    center_patch_ratio: float = 0.20,
    center_patch_min_points: int = 15,
    ransac_seed: int = 42,
    raise_on_low_quality: bool = True,
) -> PlaneFitResult:
    """拟合咖啡盒正面平面并基于 20% 中心小方块计算正面中点 center_cam。"""
    pts = np.asarray(points_cam, dtype=np.float64)
    uv = np.asarray(pixels_uv, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f"points_cam 必须为 (N, 3)，收到 {pts.shape}")
    if uv.ndim != 2 or uv.shape[1] != 2 or uv.shape[0] != pts.shape[0]:
        raise ValueError(f"pixels_uv 必须为 (N, 2) 且与 points_cam 行数一致，收到 {uv.shape}")

    total_n = int(pts.shape[0])
    if total_n < 3:
        raise PlaneFittingError(f"正面点云数量过少（N={total_n} < 3），无法拟合平面")

    warnings_list: List[str] = []

    # 1. 深度 MAD 去离群（仅用于稳定 RANSAC 采样池，最终内点在全量 points_cam 上评估）
    z = pts[:, 2]
    z_med = float(np.median(z))
    mad = float(np.median(np.abs(z - z_med)))
    sigma_mad = 1.4826 * mad
    mad_half_width = max(
        float(depth_mad_k) * sigma_mad,
        3.0 * float(ransac_distance_threshold_m),
    )
    mad_keep = np.abs(z - z_med) <= mad_half_width
    if int(np.count_nonzero(mad_keep)) >= 3:
        ransac_pool = pts[mad_keep]
    else:
        ransac_pool = pts
        warnings_list.append("深度 MAD 过滤后点数过少，已回退全量点云参与 RANSAC")

    # 2. 向量化 RANSAC + 内点 SVD 最小二乘精修
    n_init, d_init = _ransac_fit_plane(
        ransac_pool,
        distance_threshold_m=float(ransac_distance_threshold_m),
        max_iterations=int(ransac_max_iterations),
        seed=int(ransac_seed),
    )
    init_inliers = np.abs(pts @ n_init + d_init) <= float(ransac_distance_threshold_m)
    if int(np.count_nonzero(init_inliers)) >= 3:
        normal_cam, centroid_svd = _svd_fit_plane(pts[init_inliers])
        plane_d = -float(np.dot(normal_cam, centroid_svd))
        # 按精修平面重算最终内点并再做一次 SVD 闭式精修
        final_inlier_mask = np.abs(pts @ normal_cam + plane_d) <= float(ransac_distance_threshold_m)
        if int(np.count_nonzero(final_inlier_mask)) >= 3:
            normal_cam, centroid_svd = _svd_fit_plane(pts[final_inlier_mask])
            plane_d = -float(np.dot(normal_cam, centroid_svd))
            final_inlier_mask = np.abs(pts @ normal_cam + plane_d) <= float(
                ransac_distance_threshold_m
            )
    else:
        normal_cam = n_init
        plane_d = d_init
        final_inlier_mask = init_inliers

    inlier_count = int(np.count_nonzero(final_inlier_mask))
    if inlier_count < 3:
        raise PlaneFittingError(
            f"RANSAC 平面拟合有效内点数不足：{inlier_count} / {total_n}"
        )

    inlier_pts = pts[final_inlier_mask]
    outlier_pts = pts[~final_inlier_mask]
    inlier_uv = uv[final_inlier_mask]

    # 3. 法线朝向约束：强制指向盒内（远离相机原点，dot(normal_cam, centroid_cam) > 0）
    centroid_cam = np.mean(inlier_pts, axis=0)
    if float(np.dot(normal_cam, centroid_cam)) < 0.0:
        normal_cam = -normal_cam
        plane_d = -plane_d
    # 保证严格单位化并与质心一致
    normal_cam = normal_cam / float(np.linalg.norm(normal_cam))
    plane_d = -float(np.dot(normal_cam, centroid_cam))

    residuals = inlier_pts @ normal_cam + plane_d
    rms_residual_m = float(np.sqrt(np.mean(residuals ** 2)))
    inlier_ratio = float(inlier_count) / float(total_n)

    # 4. 中心小方块（默认占目标外接框宽高 20%）→ 垂直投影到拟合平面 → 各轴中位数
    mask_ys, mask_xs = np.nonzero(target_mask_orig > 0)
    if mask_xs.size == 0:
        raise ValueError("target_mask_orig 为全零空 mask，无法计算质心与外接框")

    cx = float(np.mean(mask_xs))
    cy = float(np.mean(mask_ys))
    # 透视去偏：对倾斜正面（例如头部俯拍竖直咖啡盒），近端边缘像素面积按 1/Z³ 放大，
    # 利用平面逆深度仿射关系 1/Z(u,v) = a*u + b*v + c 与精确投影面积权重 Z⁴ 还原真实 3D 几何中心像素。
    if inlier_count >= 6 and np.all(inlier_pts[:, 2] > 1e-3):
        A_invz = np.column_stack(
            [inlier_uv[:, 0], inlier_uv[:, 1], np.ones(inlier_count, dtype=np.float64)]
        )
        inv_z_in = 1.0 / inlier_pts[:, 2]
        coef, _, rank, _ = np.linalg.lstsq(A_invz, inv_z_in, rcond=None)
        if rank == 3 and np.isfinite(coef).all():
            inv_z_mask = coef[0] * mask_xs + coef[1] * mask_ys + coef[2]
            lo_inv = 0.2 * float(np.min(inv_z_in))
            hi_inv = 5.0 * float(np.max(inv_z_in))
            if np.all(np.isfinite(inv_z_mask)) and np.all((inv_z_mask > lo_inv) & (inv_z_mask < hi_inv)):
                w4 = (1.0 / inv_z_mask) ** 4
                w_sum = float(np.sum(w4))
                if np.isfinite(w_sum) and w_sum > 0.0:
                    cx = float(np.sum(mask_xs * w4) / w_sum)
                    cy = float(np.sum(mask_ys * w4) / w_sum)

    x_min = float(np.min(mask_xs))
    x_max = float(np.max(mask_xs))
    y_min = float(np.min(mask_ys))
    y_max = float(np.max(mask_ys))
    bbox_w = max(1.0, x_max - x_min + 1.0)
    bbox_h = max(1.0, y_max - y_min + 1.0)

    base_ratio = float(center_patch_ratio)
    ratio_schedule = [
        base_ratio,
        min(1.0, base_ratio * 1.5),
        min(1.0, base_ratio * 2.0),
        min(1.0, base_ratio * 3.0),
        1.0,
    ]
    target_min_pts = min(int(center_patch_min_points), inlier_count)

    selected_patch_pts = inlier_pts
    effective_ratio = base_ratio
    patch_xyxy = (x_min, y_min, x_max, y_max)
    patch_expanded = False

    for idx_r, r in enumerate(ratio_schedule):
        half_w = 0.5 * r * bbox_w
        half_h = 0.5 * r * bbox_h
        px1, px2 = cx - half_w, cx + half_w
        py1, py2 = cy - half_h, cy + half_h
        in_patch = (
            (inlier_uv[:, 0] >= px1)
            & (inlier_uv[:, 0] <= px2)
            & (inlier_uv[:, 1] >= py1)
            & (inlier_uv[:, 1] <= py2)
        )
        n_patch = int(np.count_nonzero(in_patch))
        if n_patch >= target_min_pts or (idx_r == len(ratio_schedule) - 1 and n_patch > 0):
            selected_patch_pts = inlier_pts[in_patch]
            effective_ratio = r
            patch_xyxy = (px1, py1, px2, py2)
            patch_expanded = idx_r > 0
            break
    else:
        effective_ratio = 1.0
        patch_expanded = True
        selected_patch_pts = inlier_pts

    if patch_expanded:
        msg = (
            f"中心小方块（初始比例 {base_ratio:.0%}）内有效内点不足 {target_min_pts} 个，"
            f"已自适应放宽至 {effective_ratio:.0%}（命中 {selected_patch_pts.shape[0]} 点）。"
        )
        warnings_list.append(msg)
        logger.warning(msg)

    # 垂直投影至拟合平面后取各轴中位数，并保证严格落在拟合平面上
    signed_dist = selected_patch_pts @ normal_cam + plane_d
    projected_patch_pts = selected_patch_pts - signed_dist[:, None] * normal_cam[None, :]
    median_pt = np.median(projected_patch_pts, axis=0)
    center_cam = median_pt - (float(np.dot(median_pt, normal_cam)) + plane_d) * normal_cam

    quality_ok = (inlier_count >= int(min_inliers)) and (inlier_ratio >= float(min_inlier_ratio))
    result = PlaneFitResult(
        center_cam=center_cam,
        normal_cam=normal_cam,
        plane_d=plane_d,
        inlier_mask=final_inlier_mask,
        inlier_points_cam=inlier_pts,
        outlier_points_cam=outlier_pts,
        inlier_pixels_uv=inlier_uv,
        inlier_count=inlier_count,
        total_points=total_n,
        inlier_ratio=inlier_ratio,
        rms_residual_m=rms_residual_m,
        mask_centroid_uv=(cx, cy),
        mask_bbox_xyxy=(x_min, y_min, x_max, y_max),
        center_patch_xyxy=patch_xyxy,
        effective_patch_ratio=effective_ratio,
        patch_point_count=int(selected_patch_pts.shape[0]),
        patch_expanded=patch_expanded,
        quality_ok=quality_ok,
        warnings=warnings_list,
    )

    if not quality_ok and raise_on_low_quality:
        raise PlaneFittingError(
            f"正面平面拟合质量未达标：inliers={inlier_count} (要求>={min_inliers}), "
            f"inlier_ratio={inlier_ratio:.3f} (要求>={min_inlier_ratio:.2f}), "
            f"rms={rms_residual_m * 1000:.2f} mm",
            result=result,
        )

    return result
