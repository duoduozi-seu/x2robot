"""验收测试 2：通道透视变换 H(orig→warp) 与 Ada5000 侧 H⁻¹ 还原闭环精度单测。"""

from __future__ import annotations

import numpy as np
import pytest

from grasp_box_vision.lane_warper import (
    compute_warp_size,
    map_warp_bbox_to_orig,
    map_warp_points_to_orig,
    parse_aspect_ratio,
    warp_lane,
)


def test_parse_aspect_ratio_and_warp_size():
    assert parse_aspect_ratio("", 0.375) == pytest.approx(0.375)
    assert parse_aspect_ratio("0.4", 0.375) == pytest.approx(0.4)
    assert parse_aspect_ratio("105:280", 0.375) == pytest.approx(0.375)
    assert parse_aspect_ratio("3/8", 0.5) == pytest.approx(0.375)

    with pytest.raises(ValueError):
        parse_aspect_ratio("-0.5", 0.375)
    with pytest.raises(ValueError):
        parse_aspect_ratio("100:0", 0.375)

    assert compute_warp_size(0.375, warp_max_side_px=640) == (240, 640)
    assert compute_warp_size(1.6, warp_max_side_px=640) == (640, 400)


def test_homography_forward_inverse_closed_loop_accuracy():
    """验证 lane_warper 的 H 与 H⁻¹ 单框还原误差严格 < 1e-4 px。"""
    orig_rgb = np.zeros((720, 1280, 3), dtype=np.uint8)
    # 模拟真实斜视角货架通道的 4 个顺时针角点 (TL, TR, BR, BL)
    src_corners = np.array(
        [
            [510.25, 118.50],
            [682.75, 134.00],
            [660.40, 598.20],
            [478.60, 572.80],
        ],
        dtype=np.float32,
    )
    aspect_ratio = 0.105 / 0.280  # 0.375 -> (240, 640)
    res = warp_lane(
        orig_rgb,
        src_corners_orig=src_corners,
        aspect_ratio=aspect_ratio,
        warp_max_side_px=640,
    )

    assert res.warp_size == (240, 640)
    assert res.lane_warp_rgb.shape == (640, 240, 3)
    assert res.homography_H.shape == (3, 3)

    # 1. 验证原图 4 角点经 H 映射后精确落于目标正视图 4 角，再经 H⁻¹ 还原误差 < 1e-4 px
    recovered_corners = map_warp_points_to_orig(res.dst_corners_warp, res.homography_H)
    corner_err = np.linalg.norm(recovered_corners - src_corners.astype(np.float64), axis=1)
    assert float(np.max(corner_err)) < 1e-4

    # 2. 模拟 Ada5000 侧从 lane_warp_rgb 选出一个咖啡盒 bbox，经 H⁻¹ 还原为原图四边形，
    #    再用 H 正向映射回 lane_warp_rgb，校验单框四角闭环误差 < 1e-4 px
    bbox_warp = [18.5, 42.0, 96.25, 224.75]
    quad_orig, bbox_orig, center_orig = map_warp_bbox_to_orig(bbox_warp, res.homography_H)

    assert quad_orig.shape == (4, 2)
    assert bbox_orig[0] < center_orig[0] < bbox_orig[2]
    assert bbox_orig[1] < center_orig[1] < bbox_orig[3]

    hom_orig = np.concatenate([quad_orig, np.ones((4, 1))], axis=1)
    back_warp_h = hom_orig @ res.homography_H.T
    back_warp = back_warp_h[:, :2] / back_warp_h[:, 2:3]

    expected_warp_quad = np.array(
        [
            [bbox_warp[0], bbox_warp[1]],
            [bbox_warp[2], bbox_warp[1]],
            [bbox_warp[2], bbox_warp[3]],
            [bbox_warp[0], bbox_warp[3]],
        ],
        dtype=np.float64,
    )
    box_err = np.linalg.norm(back_warp - expected_warp_quad, axis=1)
    assert float(np.max(box_err)) < 1e-4
