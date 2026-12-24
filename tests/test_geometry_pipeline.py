"""验收测试 4（核心）：合成 3D 端到端几何精度、6DoF 路点、可视化落盘、执行器与离线 CLI 验证。

使用真实 config/head_camera_calibration.yaml 中的 Q、rgb_from_rectified_left 与 cameras.rgb，
构造已知 3D 正面中心与倾角法线的虚拟咖啡盒正面，生成合成 float16 视差图（含离群噪点）与
单目 RGB mask，完整运行：
    rgbd_align -> plane_fitting -> pose_builder -> visualizer -> executor_adapter
严格断言：
- 中心 3D 误差 < 1 mm
- 法线角误差 < 0.5°
- 抓取路点、偏置叠加与自动选臂精确无误
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Tuple

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from grasp_box_bringup.executor_adapter import (
    ArmExecutorBase,
    DryRunExecutor,
    pick_sequence,
)
from grasp_box_bringup.pipeline_api import SurfaceObservation
from grasp_box_bringup.run_grasp import load_pipeline_config, main as cli_main
from seu_task_manager.task_fsm import TaskStateMachine
from grasp_box_geometry.plane_fitting import fit_front_plane
from grasp_box_geometry.pose_builder import build_grasp_plan
from grasp_box_geometry.rgbd_align import align_disparity_to_rgb_mask
from grasp_box_geometry.visualizer import (
    render_2d_overlay,
    save_debug_bundle,
    show_3d_scene,
)
from grasp_box_vision.camera_capture import (
    CaptureBundle,
    HeadCameraCalibration,
    load_head_camera_calibration,
)
from grasp_box_vision.shelf_locator import transform_to_matrix

PROJECT_ROOT = Path(__file__).resolve().parent.parent
CALIB_PATH = PROJECT_ROOT / "config" / "head_camera_calibration.yaml"


def _invert_se3(mat: np.ndarray) -> np.ndarray:
    inv = np.eye(4, dtype=np.float64)
    rt = mat[:3, :3].T
    inv[:3, :3] = rt
    inv[:3, 3] = -(rt @ mat[:3, 3])
    return inv


def _synthesize_coffee_box_scene(
    cal: HeadCameraCalibration,
    center_gt_cam: np.ndarray,
    normal_gt_cam: np.ndarray,
    *,
    box_w_m: float = 0.085,
    box_h_m: float = 0.120,
    outlier_fraction: float = 0.06,
    seed: int = 7,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """在真实标定参数下合成咖啡盒正面 960×1280 float16 视差图与 720×1280 单目 mask。"""
    n_cam = normal_gt_cam / np.linalg.norm(normal_gt_cam)
    assert float(np.dot(n_cam, center_gt_cam)) > 0.0

    # 构造咖啡盒正面局部切向基 (u_axis 近似向右, v_axis 近似向下)
    ref_down = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    u_axis = np.cross(ref_down, n_cam)
    u_axis /= np.linalg.norm(u_axis)
    v_axis = np.cross(n_cam, u_axis)
    v_axis /= np.linalg.norm(v_axis)

    hw, hh = box_w_m / 2.0, box_h_m / 2.0
    corners_cam = np.array(
        [
            center_gt_cam - hw * u_axis - hh * v_axis,
            center_gt_cam + hw * u_axis - hh * v_axis,
            center_gt_cam + hw * u_axis + hh * v_axis,
            center_gt_cam - hw * u_axis + hh * v_axis,
        ],
        dtype=np.float64,
    )

    # 1. 投影到单目 RGB 像素平面生成 target_mask_orig (720×1280)
    rgb_w, rgb_h = cal.rgb.image_size
    uv_corners, _ = cv2.projectPoints(
        corners_cam.reshape(-1, 1, 3),
        np.zeros(3),
        np.zeros(3),
        cal.rgb.camera_matrix,
        cal.rgb.distortion_coefficients,
    )
    poly = np.rint(uv_corners.reshape(4, 2)).astype(np.int32)
    mask_rgb = np.zeros((rgb_h, rgb_w), dtype=np.uint8)
    cv2.fillConvexPoly(mask_rgb, poly, 255)
    assert np.count_nonzero(mask_rgb) > 500

    # 2. 将正面平面变换到 rectified_left 坐标系，求逐像素射线与平面交点 → 精确视差图
    t_rect_from_rgb = _invert_se3(cal.rgb_from_rectified_left)
    p0_rect = t_rect_from_rgb[:3, :3] @ center_gt_cam + t_rect_from_rgb[:3, 3]
    n_rect = t_rect_from_rgb[:3, :3] @ n_cam
    n_rect /= np.linalg.norm(n_rect)

    rect_w, rect_h = cal.rectification.image_size
    Q = cal.rectification.Q
    cx = -Q[0, 3]
    cy = -Q[1, 3]
    f = Q[2, 3]
    q32 = Q[3, 2]
    q33 = Q[3, 3]

    uu, vv = np.meshgrid(
        np.arange(rect_w, dtype=np.float64), np.arange(rect_h, dtype=np.float64)
    )
    rx = (uu - cx) / f
    ry = (vv - cy) / f
    denom = n_rect[0] * rx + n_rect[1] * ry + n_rect[2]
    numer = float(np.dot(n_rect, p0_rect))

    z_rect = np.where(np.abs(denom) > 1e-6, numer / denom, -1.0)
    valid = (z_rect > 0.25) & (z_rect < 2.2)
    disp_f64 = np.zeros((rect_h, rect_w), dtype=np.float64)
    disp_f64[valid] = (f / z_rect[valid] - q33) / q32

    # 模拟真实 FoundationStereo：float16 量化 + 6% 离群跳变（如背景货架或边缘飞点）
    disp_f16 = disp_f64.astype(np.float16)
    rng = np.random.default_rng(seed)
    outlier_mask = valid & (rng.random((rect_h, rect_w)) < outlier_fraction)
    # 离群点制造 15 cm 以上的深度误差，验证 MAD + RANSAC 抗离群能力
    disp_f16[outlier_mask] = np.clip(
        disp_f16[outlier_mask].astype(np.float32) * 0.72, 1.0, 400.0
    ).astype(np.float16)

    orig_rgb = np.full((rgb_h, rgb_w, 3), 65, dtype=np.uint8)
    cv2.fillConvexPoly(orig_rgb, poly, (110, 150, 185))
    return orig_rgb, mask_rgb, disp_f16


def test_synthetic_3d_geometry_precision_and_pose_builder():
    """核心精度验收：中心误差 < 1 mm、法线误差 < 0.5°、6DoF 偏置与 抓取路点精确无误。"""
    cal = load_head_camera_calibration(CALIB_PATH)

    # 已知真值：距离约 0.86 m，偏右偏上，且盒面带明显倾角（yaw=-14°, pitch=+9°）
    center_gt_cam = np.array([0.075, -0.035, 0.860], dtype=np.float64)
    rot_tilt = Rotation.from_euler("yx", [-14.0, 9.0], degrees=True).as_matrix()
    normal_gt_cam = rot_tilt @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
    normal_gt_cam /= np.linalg.norm(normal_gt_cam)

    orig_rgb, mask_rgb, disp_f16 = _synthesize_coffee_box_scene(
        cal, center_gt_cam, normal_gt_cam, outlier_fraction=0.06
    )

    # 1. 本地 3D 对齐
    aligned = align_disparity_to_rgb_mask(
        disparity=disp_f16,
        target_mask_orig=mask_rgb,
        calibration=cal,
        min_depth_m=0.20,
        max_depth_m=2.50,
        mask_erode_px=3,
    )
    assert aligned.used_eroded_mask is True
    assert aligned.points_cam.shape[0] > 1000
    assert aligned.pixels_uv.shape == (aligned.points_cam.shape[0], 2)

    # 2. RANSAC + SVD 平面拟合 + 20% 中心小方块求正面中点
    plane = fit_front_plane(
        points_cam=aligned.points_cam,
        pixels_uv=aligned.pixels_uv,
        target_mask_orig=mask_rgb,
        ransac_distance_threshold_m=0.003,
        ransac_max_iterations=600,
        min_inliers=100,
        min_inlier_ratio=0.35,
        center_patch_ratio=0.20,
    )
    assert plane.quality_ok is True
    assert plane.inlier_ratio > 0.85
    assert plane.rms_residual_m < 0.001
    assert float(np.dot(plane.normal_cam, plane.center_cam)) > 0.0

    center_err_m = float(np.linalg.norm(plane.center_cam - center_gt_cam))
    normal_cos = float(np.clip(np.dot(plane.normal_cam, normal_gt_cam), -1.0, 1.0))
    normal_err_deg = math.degrees(math.acos(normal_cos))

    assert center_err_m < 0.001, f"正面中心误差超标：{center_err_m * 1000:.3f} mm (>= 1.0 mm)"
    assert normal_err_deg < 0.5, f"法线角度误差超标：{normal_err_deg:.3f}° (>= 0.5°)"

    # 3. 经真实风格的 T_base_cam 合成 base_link 6DoF 与 抓取路点（含非零偏置）
    t_base_cam = transform_to_matrix(
        translation_xyz=[0.1637, 0.0, 1.6513],
        quat_xyzw=[-0.6252, 0.6253, -0.3303, 0.3302],
    )
    z_off = 0.014
    n_push = 0.022
    path = dict(pre_retreat=0.12, press_down=0.03, lift_up=0.015, retreat=0.15)

    plan = build_grasp_plan(
        center_cam=plane.center_cam,
        normal_cam=plane.normal_cam,
        T_base_cam=t_base_cam,
        z_offset_m=z_off,
        normal_push_offset_m=n_push,
        arm_selection="auto",
    )

    # 校验 base_link 变换精度
    p_front_gt_base = t_base_cam[:3, :3] @ center_gt_cam + t_base_cam[:3, 3]
    n_in_gt_base = t_base_cam[:3, :3] @ normal_gt_cam
    n_in_gt_base /= np.linalg.norm(n_in_gt_base)
    assert float(np.linalg.norm(plan.p_front_base - p_front_gt_base)) < 0.001
    assert math.degrees(math.acos(float(np.clip(np.dot(plan.n_in_base, n_in_gt_base), -1.0, 1.0)))) < 0.5

    # 校验唯一右手 TCP 坐标系：TCP +X 沿法线入盒，TCP +Y 水平，TCP +Z 朝上
    R = plan.rotation_base
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-9)
    assert abs(float(np.linalg.det(R)) - 1.0) < 1e-9
    assert np.allclose(R[:, 0], plan.n_in_base, atol=1e-9)
    assert abs(float(R[2, 1])) < 1e-9  # y_axis 与 [0, 0, 1] 正交
    assert float(R[2, 2]) > 0.0        # z_axis 朝上

    # 校验偏置叠加与 抓取路点精确关系
    x_axis = R[:, 0]
    expected_grasp = plan.p_front_base + np.array([0.0, 0.0, z_off]) + n_push * x_axis
    assert np.allclose(plan.grasp_pose.position, expected_grasp, atol=1e-9)
    actions = pick_sequence(plan, path)
    targets = {name: pose for mode, name, pose in actions if mode != "Gripper"}
    assert np.allclose(targets["insert"].position - targets["pre"].position, path["pre_retreat"] * x_axis)
    assert np.allclose(targets["press"].position - targets["insert"].position, -path["press_down"] * R[:, 2])
    assert np.allclose(targets["lift"].position - targets["press"].position, path["lift_up"] * R[:, 2])
    assert np.allclose(targets["retreat"].position - targets["lift"].position, -path["retreat"] * x_axis)
    for name, wp in targets.items():
        assert np.allclose(wp.quat_xyzw, plan.grasp_pose.quat_xyzw, atol=1e-9), name

    # 校验自动选臂规则：y >= 0 -> left, y < 0 -> right
    expected_arm = "left" if plan.grasp_pose.y >= 0.0 else "right"
    assert plan.arm == expected_arm

    # 对称测试另一侧（左侧目标 y > 0 -> left）
    center_left_cam = np.array([-0.15, -0.02, 0.85], dtype=np.float64)
    plan_left = build_grasp_plan(
        center_left_cam, np.array([0.0, 0.0, 1.0]), t_base_cam, arm_selection="auto"
    )
    assert plan_left.grasp_pose.y > 0.0 and plan_left.arm == "left"
    plan_forced_right = build_grasp_plan(
        center_left_cam, np.array([0.0, 0.0, 1.0]), t_base_cam, arm_selection="right"
    )
    assert plan_forced_right.arm == "right"


def test_visualizer_executor_and_offline_cli_e2e(tmp_path: Path, pipeline_config_path, monkeypatch):
    """验证 2D 叠加图、3D 无头落盘、执行器真机确认门禁与 run_grasp.py --offline-dir 全链路回归。"""
    cal = load_head_camera_calibration(CALIB_PATH)
    center_gt_cam = np.array([-0.06, -0.02, 0.82], dtype=np.float64)
    normal_gt_cam = np.array([0.08, -0.05, 0.995], dtype=np.float64)
    normal_gt_cam /= np.linalg.norm(normal_gt_cam)
    orig_rgb, mask_rgb, disp_f16 = _synthesize_coffee_box_scene(cal, center_gt_cam, normal_gt_cam)
    t_base_cam = transform_to_matrix(
        translation_xyz=[0.1637, 0.0, 1.6513],
        quat_xyzw=[-0.6252, 0.6253, -0.3303, 0.3302],
    )

    # 1. 验证 2D + 3D 可视化落盘
    aligned = align_disparity_to_rgb_mask(disp_f16, mask_rgb, cal)
    plane = fit_front_plane(aligned.points_cam, aligned.pixels_uv, mask_rgb)
    plan = build_grasp_plan(plane.center_cam, plane.normal_cam, t_base_cam)
    actions = pick_sequence(plan, load_pipeline_config(pipeline_config_path)["grasp"]["path"])

    overlay = render_2d_overlay(
        orig_rgb, mask_rgb, plane, plan, t_base_cam, cal, request_id="ut_vis"
    )
    assert overlay.shape == orig_rgb.shape
    snap_3d = tmp_path / "scene_3d.png"
    show_3d_scene(plane, plan, t_base_cam, actions=actions, show=False, save_path=snap_3d, request_id="ut_vis")
    assert snap_3d.exists() and snap_3d.stat().st_size > 1000

    dump_dir = save_debug_bundle(
        tmp_path / "dumps",
        "ut_vis",
        orig_rgb=orig_rgb,
        target_mask_orig=mask_rgb,
        disparity=disp_f16,
        overlay_2d=overlay,
        plane_fit=plane,
        grasp_plan=plan,
        actions=actions,
        T_base_cam=t_base_cam,
    )
    for fname in (
        "orig_rgb.png",
        "target_mask_orig.png",
        "disparity_f16.npy",
        "disparity_vis.png",
        "overlay_2d.png",
        "scene_3d.png",
        "result_summary.json",
    ):
        assert (dump_dir / fname).exists(), f"缺少落盘文件 {fname}"

    # 2. 验证状态机 + 执行器抽象基类：DryRunExecutor 完整跑通抓取路径 + 模拟真机执行器按 q 取消不发任何指令
    base_cfg = load_pipeline_config(pipeline_config_path)
    base_cfg["visualization"]["save_debug"] = False
    obs_stub = SurfaceObservation(
        request_id="ut_fsm_gate",
        has_target=True,
        bundle=CaptureBundle(orig_rgb, orig_rgb, orig_rgb, 0.0),
        t_base_cam=t_base_cam,
        calibration=cal,
        plane_fit=plane,
        target_mask_orig=mask_rgb,
        disparity=disp_f16,
    )
    monkeypatch.setattr("seu_task_manager.task_fsm.perceive_box_surface", lambda *a, **kw: obs_stub)

    dry = DryRunExecutor()
    dry_res = TaskStateMachine(base_cfg, executor=dry, dry_run=True, no_gui_vis=True).run()
    assert dry_res["ok"] is True
    assert [name for mode, name, _ in dry.actions if mode != "Gripper"] == [
        "pre", "insert", "press", "lift", "retreat",
    ]

    class _MockRealExecutor(ArmExecutorBase):
        moved = False

        def plan(self, arm, actions):
            return actions

        def execute(self, result):
            self.moved = True

        def shutdown(self):
            pass

    real_abort = _MockRealExecutor()
    abort_res = TaskStateMachine(
        base_cfg, executor=real_abort, no_gui_vis=True, no_confirm=False, input_fn=lambda _: "q"
    ).run()
    assert abort_res["ok"] is False
    assert real_abort.moved is False

    real_go = _MockRealExecutor()
    monkeypatch.setattr("seu_task_manager.task_fsm.place", lambda *args: None)
    go_res = TaskStateMachine(
        base_cfg, executor=real_go, no_gui_vis=True, no_confirm=False, input_fn=lambda _: ""
    ).run()
    assert go_res["ok"] is True and go_res["executed"] is True
    assert real_go.moved is True
    monkeypatch.undo()

    # 3. 验证 run_grasp.py CLI --offline-dir 全链路回归（直接复用刚刚落盘的 dump_dir！）
    cfg_copy = tmp_path / "pipeline.yaml"
    cfg_text = (PROJECT_ROOT / "config" / "grasp_pipeline.yaml").read_text(encoding="utf-8")
    cfg_text = cfg_text.replace('debug_dir: "debug_dumps"', f'debug_dir: "{tmp_path / "cli_dumps"}"')
    cfg_copy.write_text(cfg_text, encoding="utf-8")

    rc = cli_main(
        [
            "--config",
            str(cfg_copy),
            "--offline-dir",
            str(dump_dir),
            "--dry-run",
            "--no-gui-vis",
            "--no-confirm",
        ]
    )
    assert rc == 0
    replay_summary = tmp_path / "cli_dumps" / "replay_ut_vis" / "result_summary.json"
    assert replay_summary.exists()
    summary_json = json.loads(replay_summary.read_text(encoding="utf-8"))
    assert summary_json["plane_fit"]["quality_ok"] is True
    assert list(summary_json["grasp_plan"]["waypoints"]) == [
        "pre", "insert", "press", "lift", "retreat",
    ]
