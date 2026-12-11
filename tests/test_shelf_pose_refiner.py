"""4-DoF 竖直约束货架位姿矫正器单测（grasp_box_vision/shelf_pose_refiner.py）。"""

from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from grasp_box_vision.camera_capture import load_head_camera_calibration
from grasp_box_vision.shelf_locator import ShelfLocator, _xyz_rpy_deg_to_matrix
from grasp_box_vision.shelf_pose_refiner import (
    make_vertical_4dof_refiner,
    refine_shelf_pose_vertical_4dof,
)

PROJECT_ROOT = Path(__file__).resolve().parent.parent
CALIB_PATH = PROJECT_ROOT / "config" / "head_camera_calibration.yaml"
SHELF_PATH = PROJECT_ROOT / "config" / "coffee_shelf_layout.yaml"


def _ex001_t_base_cam() -> np.ndarray:
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = Rotation.from_quat([-0.6252, 0.6253, -0.3303, 0.3302]).as_matrix()
    t[:3, 3] = [0.1637, 0.0, 1.6513]
    return t


def _invert_se3(mat: np.ndarray) -> np.ndarray:
    inv = np.eye(4, dtype=np.float64)
    rt = mat[:3, :3].T
    inv[:3, :3] = rt
    inv[:3, 3] = -(rt @ mat[:3, 3])
    return inv


def _build_upright_t_base_shelf(yaw_deg: float, xyz: list[float]) -> np.ndarray:
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = Rotation.from_euler("z", math.radians(yaw_deg)).as_matrix()
    t[:3, 3] = xyz
    return t


def _project_points(
    pts_shelf: np.ndarray,
    t_cam_shelf: np.ndarray,
    k_mat: np.ndarray,
    dist: np.ndarray,
) -> np.ndarray:
    pts_cam = pts_shelf @ t_cam_shelf[:3, :3].T + t_cam_shelf[:3, 3]
    assert np.all(pts_cam[:, 2] > 0.1)
    uv, _ = cv2.projectPoints(
        pts_cam.reshape(-1, 1, 3),
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        k_mat,
        dist,
    )
    return uv.reshape(-1, 2)


def _tag_corners_in_shelf(xyz_m: list[float], rpy_deg: list[float], size_m: float = 0.05) -> np.ndarray:
    h = size_m / 2.0
    local = np.array(
        [[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]],
        dtype=np.float64,
    )
    t_st = _xyz_rpy_deg_to_matrix(xyz_m, rpy_deg)
    return local @ t_st[:3, :3].T + t_st[:3, 3]


@pytest.mark.parametrize(
    "tag_specs",
    [
        # 1. 单枚竖直正贴 Tag（Tag #4）
        [([0.364, 0.0, -0.1515], [90.0, 0.0, 0.0])],
        # 2. 共线双 Tag（Tag #4 顺时针 0° + Tag #8 顺时针 90°）
        [
            ([0.364, 0.0, -0.1515], [90.0, 0.0, 0.0]),
            ([-0.198, 0.0, -0.1515], [90.0, 90.0, 0.0]),
        ],
        # 3. 情况 A：贴码板子相对货架正面有固定 15° 仰角，货架本体 Z 仍竖直
        [
            ([0.30, 0.0, -0.15], [105.0, 0.0, 0.0]),
            ([-0.20, 0.0, -0.15], [105.0, 90.0, 0.0]),
        ],
    ],
)
def test_vertical_4dof_exact_recovery_and_flip_escape(tag_specs):
    """验证无噪声下精确还原位姿，且初值严重翻面时仍能收敛至全局最优。"""
    cal = load_head_camera_calibration(CALIB_PATH)
    k_mat = cal.rgb.camera_matrix
    dist = cal.rgb.distortion_coefficients

    t_base_cam = _ex001_t_base_cam()
    t_base_shelf_gt = _build_upright_t_base_shelf(yaw_deg=-82.0, xyz=[1.05, 0.05, 1.15])
    t_cam_shelf_gt = _invert_se3(t_base_cam) @ t_base_shelf_gt

    obj_pts = np.vstack([_tag_corners_in_shelf(xyz, rpy) for xyz, rpy in tag_specs])
    img_pts = _project_points(obj_pts, t_cam_shelf_gt, k_mat, dist)

    # 故意构造严重错误的 6-DoF 初值（模拟单 Tag IPPE 翻面 + 剧烈俯仰偏差）
    t_bad_init = t_cam_shelf_gt.copy()
    t_bad_init[:3, :3] = (
        Rotation.from_euler("xyz", [45.0, -50.0, 145.0], degrees=True).as_matrix()
        @ t_cam_shelf_gt[:3, :3]
    )
    t_bad_init[:3, 3] += np.array([0.15, -0.10, 0.25])

    t_est = refine_shelf_pose_vertical_4dof(
        t_bad_init, obj_pts, img_pts, k_mat, dist, t_base_cam
    )

    t_base_shelf_est = t_base_cam @ t_est
    # Z 轴严格平行 base_link +Z
    np.testing.assert_allclose(t_base_shelf_est[:3, 2], [0.0, 0.0, 1.0], atol=1e-12)
    # 旋转与平移精确恢复
    rot_err_deg = math.degrees(
        Rotation.from_matrix(t_est[:3, :3].T @ t_cam_shelf_gt[:3, :3]).magnitude()
    )
    trans_err_m = float(np.linalg.norm(t_est[:3, 3] - t_cam_shelf_gt[:3, 3]))
    assert rot_err_deg < 1e-4
    assert trans_err_m < 1e-5


def test_vertical_4dof_improves_collinear_two_tag_noise_robustness():
    """共线双 Tag 存在 0.6 px 角点噪声时，4-DoF 约束应消除俯仰漂移并显著优于 6-DoF。"""
    cal = load_head_camera_calibration(CALIB_PATH)
    k_mat = cal.rgb.camera_matrix
    dist = cal.rgb.distortion_coefficients

    t_base_cam = _ex001_t_base_cam()
    t_base_shelf_gt = _build_upright_t_base_shelf(yaw_deg=-94.0, xyz=[1.00, -0.02, 1.12])
    t_cam_shelf_gt = _invert_se3(t_base_cam) @ t_base_shelf_gt

    locator = ShelfLocator(SHELF_PATH)
    obj_pts = np.vstack(
        [
            _tag_corners_in_shelf(
                it["tag_in_shelf_base"]["xyz_m"],
                it["tag_in_shelf_base"]["rpy_deg"],
                it["size_m"],
            )
            for it in locator.layout["apriltags"]["items"]
        ]
    )
    img_gt = _project_points(obj_pts, t_cam_shelf_gt, k_mat, dist)

    rng = np.random.default_rng(123)
    errs_6dof = []
    errs_4dof = []
    for _ in range(25):
        img_noisy = img_gt + rng.normal(0.0, 0.6, size=img_gt.shape)
        ok, rvec, tvec = cv2.solvePnP(
            obj_pts,
            img_noisy.reshape(-1, 1, 2),
            k_mat,
            dist,
            rvec=cv2.Rodrigues(t_cam_shelf_gt[:3, :3])[0],
            tvec=t_cam_shelf_gt[:3, 3].reshape(3, 1),
            useExtrinsicGuess=True,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        assert ok
        t_6dof = np.eye(4, dtype=np.float64)
        t_6dof[:3, :3] = cv2.Rodrigues(rvec)[0]
        t_6dof[:3, 3] = tvec.ravel()

        t_4dof = refine_shelf_pose_vertical_4dof(
            t_6dof, obj_pts, img_noisy, k_mat, dist, t_base_cam
        )
        np.testing.assert_allclose((t_base_cam @ t_4dof)[:3, 2], [0.0, 0.0, 1.0], atol=1e-12)

        uv_gt, _ = locator.project_lane_corners("L3_C1", t_cam_shelf_gt, k_mat, dist)
        uv_6, _ = locator.project_lane_corners("L3_C1", t_6dof, k_mat, dist)
        uv_4, _ = locator.project_lane_corners("L3_C1", t_4dof, k_mat, dist)
        errs_6dof.append(float(np.max(np.linalg.norm(uv_6 - uv_gt, axis=1))))
        errs_4dof.append(float(np.max(np.linalg.norm(uv_4 - uv_gt, axis=1))))

    assert np.median(errs_4dof) < np.median(errs_6dof) * 0.5


def test_make_vertical_4dof_refiner_toggle():
    """验证工厂开关：disabled 或缺少 t_base_cam 时返回 None，开启时可正常调用。"""
    t_base_cam = _ex001_t_base_cam()
    assert make_vertical_4dof_refiner(t_base_cam, enabled=False) is None
    assert make_vertical_4dof_refiner(None, enabled=True) is None
    refiner = make_vertical_4dof_refiner(t_base_cam, enabled=True)
    assert callable(refiner)
