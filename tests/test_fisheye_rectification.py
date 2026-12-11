"""验收测试 1：鱼眼双目极线校正与货架默认宽高比加载验证。"""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

from grasp_box_vision.camera_capture import (
    FisheyeStereoRectifier,
    load_head_camera_calibration,
)
from grasp_box_vision.shelf_locator import (
    get_default_lane_aspect_ratio,
    load_shelf_layout,
    resolve_shelf_lanes,
)

PROJECT_ROOT = Path(__file__).resolve().parent.parent
CALIB_PATH = PROJECT_ROOT / "config" / "head_camera_calibration.yaml"
SHELF_PATH = PROJECT_ROOT / "config" / "coffee_shelf_layout.yaml"


def test_fisheye_rectification_maps_and_epipolar_consistency():
    """加载真实 head_camera_calibration.yaml，验证鱼眼 1280×960 remap 表与极线几何一致性。"""
    cal = load_head_camera_calibration(CALIB_PATH)
    assert cal.left.distortion_model == "equidistant"
    assert cal.right.distortion_model == "equidistant"
    assert cal.left.image_size == (1280, 960)
    assert cal.right.image_size == (1280, 960)
    assert cal.rgb.image_size == (1280, 720)
    assert cal.rectification.image_size == (1280, 960)

    rectifier = FisheyeStereoRectifier(cal)
    assert rectifier.map1_left.shape == (960, 1280, 2)
    assert rectifier.map1_left.dtype == np.int16
    assert rectifier.map2_left.shape == (960, 1280)
    assert rectifier.map2_left.dtype == np.uint16
    assert rectifier.map1_right.shape == (960, 1280, 2)
    assert rectifier.map2_right.shape == (960, 1280)

    # 验证切分与 remap 输出维度
    sbs = np.zeros((960, 2560, 3), dtype=np.uint8)
    sbs[:, :1280, 1] = 180
    sbs[:, 1280:, 2] = 200
    left_rect, right_rect = rectifier.rectify_side_by_side(sbs)
    assert left_rect.shape == (960, 1280, 3)
    assert right_rect.shape == (960, 1280, 3)

    # 几何自检：将左目 3D 点分别投影到鱼眼左右目，再经 (R, P) 极线去畸变，
    # 校验垂直行差 |v_L - v_R| < 0.05 px 且 Q 矩阵反投影还原 3D 点误差 < 1e-4 m
    pts_left = np.array(
        [
            [0.0, 0.0, 0.80],
            [0.12, -0.05, 1.05],
            [-0.10, 0.08, 0.65],
        ],
        dtype=np.float64,
    )
    t_rl = cal.right_from_left
    pts_right = pts_left @ t_rl[:3, :3].T + t_rl[:3, 3]

    px_l, _ = cv2.fisheye.projectPoints(
        pts_left.reshape(-1, 1, 3),
        np.zeros(3),
        np.zeros(3),
        cal.left.camera_matrix,
        cal.left.distortion_coefficients,
    )
    px_r, _ = cv2.fisheye.projectPoints(
        pts_right.reshape(-1, 1, 3),
        np.zeros(3),
        np.zeros(3),
        cal.right.camera_matrix,
        cal.right.distortion_coefficients,
    )

    rect_l = cv2.fisheye.undistortPoints(
        px_l,
        cal.left.camera_matrix,
        cal.left.distortion_coefficients,
        R=cal.rectification.R_left,
        P=cal.rectification.P_left,
    ).reshape(-1, 2)
    rect_r = cv2.fisheye.undistortPoints(
        px_r,
        cal.right.camera_matrix,
        cal.right.distortion_coefficients,
        R=cal.rectification.R_right,
        P=cal.rectification.P_right,
    ).reshape(-1, 2)

    # 极线垂直对齐精度
    vertical_diff = np.abs(rect_l[:, 1] - rect_r[:, 1])
    assert float(np.max(vertical_diff)) < 0.05

    # 视差经 Q 矩阵还原至 rectified_left 3D 点，应严格等于 R_left @ pts_left
    disp = rect_l[:, 0] - rect_r[:, 0]
    assert np.all(disp > 0.0)
    Q = cal.rectification.Q
    pts_rect_gt = pts_left @ cal.rectification.R_left.T
    for (u, v), d, p_gt in zip(rect_l, disp, pts_rect_gt):
        hom = Q @ np.array([u, v, d, 1.0], dtype=np.float64)
        p_rec = hom[:3] / hom[3]
        assert float(np.linalg.norm(p_rec - p_gt)) < 1e-4


def test_shelf_layout_default_aspect_ratio_and_lanes():
    """验证直接读取已有 coffee_shelf_layout.yaml 的默认宽高比与 32 通道解析。"""
    ratio = get_default_lane_aspect_ratio(SHELF_PATH)
    assert abs(ratio - (0.105 / 0.280)) < 1e-9

    layout = load_shelf_layout(SHELF_PATH)
    lanes = resolve_shelf_lanes(layout)
    assert len(lanes) == 32
    assert "L1_C1" in lanes and "L4_C8" in lanes


def test_shelf_layout_custom_grid_and_v2_only(tmp_path):
    """验证任意层×列网格在工具与 ShelfLocator 间一致，且拒绝已移除的 v1.0 原点约定。"""
    import copy
    import sys

    import pytest
    import yaml

    sys.path.insert(0, str(PROJECT_ROOT / "tools"))
    import shelf_layout_tool as tool
    from grasp_box_vision.shelf_locator import ShelfLocator

    base = load_shelf_layout(SHELF_PATH)
    custom = copy.deepcopy(base)
    custom["shelf"]["num_layers"] = 3
    custom["shelf"]["num_lanes_per_layer"] = 5
    custom["shelf"]["lane_layout"]["layer_overrides"] = {"L4": {"dz": 0.01}}
    custom["shelf"]["lane_layout"]["lane_overrides"] = {"L4_C8": {"dx": 0.01}, "L2_C3": {"dx": 0.005}}
    normalized, _ = tool.normalize_and_resolve(custom)

    assert normalized["schema_version"] == "2.0"
    assert normalized["shelf"]["lane_layout"]["origin"] == "front_bottom_left"
    assert len(normalized["resolved"]["lanes"]) == 15
    assert "L4" not in normalized["shelf"]["lane_layout"]["layer_overrides"]
    assert list(normalized["shelf"]["lane_layout"]["lane_overrides"]) == ["L2_C3"]

    yaml_path = tmp_path / "custom_shelf.yaml"
    yaml_path.write_text(tool.dump_layout_yaml(normalized), encoding="utf-8")
    locator = ShelfLocator(yaml_path)
    assert len(locator.lanes) == 15
    corners, ratio = locator.lane_front_corners_in_shelf("L3_C5")
    origin_xyz = np.asarray(locator.lanes["L3_C5"]["pose_in_shelf_base"]["xyz_m"])
    w = locator.lanes["L3_C5"]["geometry_m"]["width_x"]
    h = locator.lanes["L3_C5"]["geometry_m"]["height_z"]
    assert abs(ratio - w / h) < 1e-9
    # v2.0 front_bottom_left: BL == origin, TR == origin + [w, 0, h]
    assert np.allclose(corners[3], origin_xyz)
    assert np.allclose(corners[1], origin_xyz + np.array([w, 0.0, h]))
    with pytest.raises(KeyError, match="L1_C1 .. L3_C5"):
        locator.lane_front_corners_in_shelf("L4_C1")

    legacy = copy.deepcopy(base)
    legacy["shelf"]["lane_layout"]["origin"] = "front_bottom_center"
    with pytest.raises(ValueError, match="front_bottom_left"):
        resolve_shelf_lanes(legacy)
    with pytest.raises(ValueError, match="front_bottom_left"):
        tool.normalize_and_resolve(legacy)
