"""单元测试 4（关键）：使用真实 head_camera_calibration.yaml 合成虚拟咖啡盒正面验证端到端 3D 几何精度。

覆盖验收指标：
- 真实标定 Q、rgb_from_rectified_left、cameras.rgb（含 8 参 rational_polynomial 畸变）
- 已知 3D 中心与倾角法线的虚拟咖啡盒正面 → 合成 float16 视差图（经 LZ4 编解码）+ 单目 mask
- 完整跑通 rgbd_align → plane_fitting → pose_builder：
  1. 3D 中心位置误差 < 1 mm
  2. 法线角误差 < 0.5°
  3. 6DoF TCP 姿态右手正交（+X 入盒、+Z 朝上）
  4. z_offset_m / normal_push_offset_m 与 抓取路点、自动左右选臂精确无误
- 同时验证 2D 重投影叠加图、3D 无头渲染落盘、DryRunExecutor/确认门控、以及 run_grasp --offline-dir 回归。
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from grasp_box_bringup.executor_adapter import (
    ArmExecutorBase,
    DryRunExecutor,
    offset,
    pick_sequence,
)
from grasp_box_bringup import pipeline_api, run_grasp
from grasp_box_bringup.run_grasp import build_arg_parser
from seu_task_manager.run_task import run_task_from_args
from seu_task_manager.task_fsm import TaskStateMachine
from grasp_box_geometry.plane_fitting import fit_front_plane
from grasp_box_geometry.pose_builder import build_grasp_plan
from grasp_box_geometry.rgbd_align import align_disparity_to_rgb_mask
from grasp_box_geometry.visualizer import (
    render_2d_overlay,
    save_debug_bundle,
    show_3d_scene,
)
from grasp_box_remote.codec import decode_disparity_lz4_b64, encode_disparity_lz4_b64
from grasp_box_remote.client import DisparityResponse, PairInferenceResult, TargetMaskResponse
from grasp_box_vision.camera_capture import (
    CaptureBundle,
    HeadCameraCalibration,
    load_head_camera_calibration,
)


def _invert_se3(mat: np.ndarray) -> np.ndarray:
    inv = np.eye(4, dtype=np.float64)
    rt = mat[:3, :3].T
    inv[:3, :3] = rt
    inv[:3, 3] = -(rt @ mat[:3, 3])
    return inv


def _synthesize_coffee_box_scene(
    cal: HeadCameraCalibration,
    *,
    p_front_base: np.ndarray,
    n_in_base: np.ndarray,
    T_base_cam: np.ndarray,
    box_width_m: float = 0.080,
    box_height_m: float = 0.120,
    add_outliers: bool = True,
):
    """基于真实标定正向光线求交生成合成视差图（float16）与单目 RGB 目标 mask。"""
    n_in_base = n_in_base / np.linalg.norm(n_in_base)
    world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    t_horiz = np.cross(world_up, n_in_base)
    t_horiz /= np.linalg.norm(t_horiz)
    t_vert = np.cross(n_in_base, t_horiz)
    t_vert /= np.linalg.norm(t_vert)

    # 构造咖啡盒正面 4 个 3D 角点（base_link → rgb_cam → rectified_left）
    hw, hh = box_width_m / 2.0, box_height_m / 2.0
    corners_base = np.array(
        [
            p_front_base + hw * t_horiz + hh * t_vert,
            p_front_base - hw * t_horiz + hh * t_vert,
            p_front_base - hw * t_horiz - hh * t_vert,
            p_front_base + hw * t_horiz - hh * t_vert,
        ],
        dtype=np.float64,
    )

    T_cam_base = _invert_se3(T_base_cam)
    T_rect_rgb = _invert_se3(cal.rgb_from_rectified_left)
    T_rect_base = T_rect_rgb @ T_cam_base

    corners_cam = corners_base @ T_cam_base[:3, :3].T + T_cam_base[:3, 3]
    p_front_cam = T_cam_base[:3, :3] @ p_front_base + T_cam_base[:3, 3]
    n_in_cam = T_cam_base[:3, :3] @ n_in_base

    # 1. 投影到 1280×720 单目 RGB 渲染目标 mask
    rgb_w, rgb_h = cal.rgb.image_size
    uv_corners, _ = cv2.projectPoints(
        corners_cam.reshape(-1, 1, 3),
        np.zeros(3),
        np.zeros(3),
        cal.rgb.camera_matrix,
        cal.rgb.distortion_coefficients,
    )
    uv_corners = uv_corners.reshape(4, 2)
    mask_rgb = np.zeros((rgb_h, rgb_w), dtype=np.uint8)
    cv2.fillConvexPoly(mask_rgb, np.rint(uv_corners).astype(np.int32), 255)

    # 2. 在 rectified_left 相机下用精确光线-平面求交生成 1280×960 视差图
    rect_w, rect_h = cal.rectification.image_size
    P_left = cal.rectification.P_left
    Q = cal.rectification.Q
    fx = float(P_left[0, 0])
    fy = float(P_left[1, 1])
    cx = float(P_left[0, 2])
    cy = float(P_left[1, 2])
    q32 = float(Q[3, 2])  # +1 / baseline_m

    p_front_rect = T_rect_base[:3, :3] @ p_front_base + T_rect_base[:3, 3]
    n_in_rect = T_rect_base[:3, :3] @ n_in_base
    t_horiz_rect = T_rect_base[:3, :3] @ t_horiz
    t_vert_rect = T_rect_base[:3, :3] @ t_vert

    # 背景货架设在 1.8m 处，盒子正面位于真实平面上
    bg_disp = (fx / q32) / 1.80
    disparity = np.full((rect_h, rect_w), bg_disp, dtype=np.float64)

    # 仅在盒子正面投影包围盒内求解光线交点（极快且全分辨率精确）
    corners_rect = corners_base @ T_rect_base[:3, :3].T + T_rect_base[:3, 3]
    u_c = fx * (corners_rect[:, 0] / corners_rect[:, 2]) + cx
    v_c = fy * (corners_rect[:, 1] / corners_rect[:, 2]) + cy
    u_lo = max(0, int(math.floor(np.min(u_c))) - 6)
    u_hi = min(rect_w - 1, int(math.ceil(np.max(u_c))) + 6)
    v_lo = max(0, int(math.floor(np.min(v_c))) - 6)
    v_hi = min(rect_h - 1, int(math.ceil(np.max(v_c))) + 6)

    uu, vv = np.meshgrid(
        np.arange(u_lo, u_hi + 1, dtype=np.float64),
        np.arange(v_lo, v_hi + 1, dtype=np.float64),
    )
    # 单位射线方向 d_ray = [(u-cx)/fx, (v-cy)/fy, 1]
    rx = (uu - cx) / fx
    ry = (vv - cy) / fy
    rz = np.ones_like(rx)
    denom = rx * n_in_rect[0] + ry * n_in_rect[1] + rz * n_in_rect[2]
    numer = float(np.dot(p_front_rect, n_in_rect))
    z_hit = numer / denom  # 因为 rz == 1，交点 = z_hit * [rx, ry, 1]

    px = z_hit * rx
    py = z_hit * ry
    pz = z_hit
    rel_x = px - p_front_rect[0]
    rel_y = py - p_front_rect[1]
    rel_z = pz - p_front_rect[2]

    local_u = rel_x * t_horiz_rect[0] + rel_y * t_horiz_rect[1] + rel_z * t_horiz_rect[2]
    local_v = rel_x * t_vert_rect[0] + rel_y * t_vert_rect[1] + rel_z * t_vert_rect[2]
    on_face = (np.abs(local_u) <= hw) & (np.abs(local_v) <= hh) & (z_hit > 0.2)

    # 按 Q 公式：Z = fx / (d * Q[3,2]) => d = fx / (Z * Q[3,2])
    disp_face = fx / (z_hit * q32)
    patch = disparity[v_lo : v_hi + 1, u_lo : u_hi + 1]
    patch[on_face] = disp_face[on_face]

    if add_outliers:
        # 注入 5% 强离群深度噪点，验证 MAD + RANSAC 鲁棒性
        rng = np.random.default_rng(2026)
        ys, xs = np.nonzero(on_face)
        n_out = max(1, int(0.05 * ys.size))
        pick = rng.choice(ys.size, size=n_out, replace=False)
        patch[ys[pick], xs[pick]] = (fx / q32) / 1.45  # 偏离约 0.5m 的背景穿透噪点

    # 真实经过 float16 + LZ4 编解码链路（包含 FP16 量化效应）
    b64_disp, shape = encode_disparity_lz4_b64(disparity, dtype="float16")
    disp_f16 = decode_disparity_lz4_b64(b64_disp, shape, disparity_dtype="float16")

    orig_rgb = np.full((rgb_h, rgb_w, 3), 40, dtype=np.uint8)
    orig_rgb[mask_rgb > 0] = (90, 140, 180)
    return orig_rgb, mask_rgb, disp_f16, p_front_cam, n_in_cam, uv_corners


def _ex001_T_base_cam() -> np.ndarray:
    """使用实测 EX001 头部相机到 base_link 的外参位姿（前倾俯视货架）。"""
    mat = np.eye(4, dtype=np.float64)
    # 绕相机自身稍微俯视货架的真实外参
    mat[:3, :3] = Rotation.from_quat(
        [-0.6251785, 0.6252930, -0.3303032, 0.3302428]
    ).as_matrix()
    mat[:3, 3] = np.array([0.16374, 0.0, 1.65128], dtype=np.float64)
    return mat


def test_synthetic_3d_geometry_end_to_end_accuracy(calibration_path, tmp_path):
    """关键验收：合成倾斜咖啡盒经真实标定跑通全 3D 链路，中心误差 < 1mm、法线角误差 < 0.5°。"""
    cal = load_head_camera_calibration(calibration_path)
    T_base_cam = _ex001_T_base_cam()

    # 在相机正前方 ~0.85m 处构造倾斜咖啡盒正面（偏航 +12°、俯仰 -8°，y > 0 应选左臂）
    p_front_true_base = np.array([0.85, 0.14, 1.15], dtype=np.float64)
    yaw_rad = math.radians(12.0)
    pitch_rad = math.radians(-8.0)
    n_in_true_base = np.array(
        [
            math.cos(pitch_rad) * math.cos(yaw_rad),
            math.cos(pitch_rad) * math.sin(yaw_rad),
            math.sin(pitch_rad),
        ],
        dtype=np.float64,
    )
    n_in_true_base /= np.linalg.norm(n_in_true_base)

    orig_rgb, mask_rgb, disp_f16, p_front_true_cam, n_in_true_cam, uv_corners = (
        _synthesize_coffee_box_scene(
            cal,
            p_front_base=p_front_true_base,
            n_in_base=n_in_true_base,
            T_base_cam=T_base_cam,
        )
    )

    # 1. rgbd_align
    aligned = align_disparity_to_rgb_mask(
        disparity=disp_f16,
        target_mask_orig=mask_rgb,
        calibration=cal,
        min_depth_m=0.20,
        max_depth_m=2.50,
        mask_erode_px=3,
    )
    assert aligned.used_eroded_mask is True
    assert aligned.points_cam.shape[0] > 500

    # 2. plane_fitting
    fit = fit_front_plane(
        points_cam=aligned.points_cam,
        pixels_uv=aligned.pixels_uv,
        target_mask_orig=mask_rgb,
        ransac_distance_threshold_m=0.003,
        ransac_max_iterations=600,
        min_inliers=100,
        min_inlier_ratio=0.35,
        center_patch_ratio=0.20,
    )
    assert fit.quality_ok is True
    assert fit.inlier_ratio > 0.85
    assert fit.rms_residual_m < 0.001
    # 法线指向盒内（远离相机）
    assert float(np.dot(fit.normal_cam, fit.center_cam)) > 0.0

    # 3. pose_builder（叠加非零偏置，精确验证 offset 与 抓取路点）
    z_off = 0.012
    n_push = 0.018
    path = dict(pre_retreat=0.12, press_down=0.03, lift_up=0.015, retreat=0.15)

    plan = build_grasp_plan(
        center_cam=fit.center_cam,
        normal_cam=fit.normal_cam,
        T_base_cam=T_base_cam,
        z_offset_m=z_off,
        normal_push_offset_m=n_push,
        arm_selection="auto",
    )

    # 核心精度断言：中心误差 < 1 mm，法线角误差 < 0.5°
    center_err_mm = float(np.linalg.norm(plan.p_front_base - p_front_true_base)) * 1000.0
    cos_ang = float(np.clip(np.dot(plan.n_in_base, n_in_true_base), -1.0, 1.0))
    normal_err_deg = math.degrees(math.acos(cos_ang))

    assert center_err_mm < 1.0, f"中心误差超标：{center_err_mm:.3f} mm"
    assert normal_err_deg < 0.5, f"法线角误差超标：{normal_err_deg:.3f} deg"

    # 校验 6DoF 右手正交性（TCP +X 入盒、+Y 水平、+Z 朝上）
    R = plan.rotation_base
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-9)
    assert abs(np.linalg.det(R) - 1.0) < 1e-9
    assert np.allclose(R[:, 0], plan.n_in_base, atol=1e-9)
    assert abs(R[2, 1]) < 1e-9  # y_axis 严格水平
    assert R[2, 2] > 0.9        # z_axis 朝上

    # 校验偏置叠加与 抓取路点解析关系
    x_axis = plan.n_in_base
    expected_grasp = plan.p_front_base + np.array([0.0, 0.0, z_off]) + n_push * x_axis
    assert np.allclose(plan.grasp_pose.position, expected_grasp, atol=1e-9)
    actions = pick_sequence(plan, path)
    targets = {name: pose.position for mode, name, pose in actions if mode != "Gripper"}
    expected_press = expected_grasp - path["press_down"] * R[:, 2]
    expected_lift = expected_press + path["lift_up"] * R[:, 2]
    assert np.allclose(targets["pre"], expected_grasp - path["pre_retreat"] * x_axis)
    assert np.allclose(targets["insert"], expected_grasp)
    assert np.allclose(targets["press"], expected_press)
    assert np.allclose(targets["lift"], expected_lift)
    assert np.allclose(targets["retreat"], expected_lift - path["retreat"] * x_axis)
    assert plan.arm == "left"

    # 测试右臂自动选择（y < 0 → right）与强制指定覆盖
    plan_right = build_grasp_plan(
        center_cam=np.array([0.20, 0.0, 0.80]),
        normal_cam=n_in_true_cam,
        T_base_cam=T_base_cam,
        arm_selection="auto",
    )
    assert plan_right.grasp_pose.y < 0.0
    assert plan_right.arm == "right"

    # 4. 验证 2D 重投影叠加、3D 无头截图与 debug_dumps 落盘
    overlay = render_2d_overlay(
        orig_rgb,
        mask_rgb,
        fit,
        plan,
        T_base_cam,
        cal,
        request_id="ut_geom_001",
        target_slot_id=7,
        target_quad_orig=uv_corners.tolist(),
    )
    assert overlay.shape == orig_rgb.shape
    out_dir = save_debug_bundle(
        tmp_path / "debug_dumps",
        "ut_geom_001",
        orig_rgb=orig_rgb,
        target_mask_orig=mask_rgb,
        disparity=disp_f16,
        overlay_2d=overlay,
        plane_fit=fit,
        grasp_plan=plan,
        actions=actions,
        T_base_cam=T_base_cam,
        save_3d_snapshot=True,
    )
    assert (out_dir / "overlay_2d.png").exists()
    assert (out_dir / "scene_3d.png").exists()
    assert (out_dir / "disparity_f16.npy").exists()
    assert (out_dir / "result_summary.json").exists()

    # 单独验证无头 show_3d_scene 导出图片
    extra_3d = tmp_path / "extra_3d.png"
    show_3d_scene(fit, plan, T_base_cam, actions=actions, show=False, save_path=extra_3d, request_id="ut_geom_001")
    assert extra_3d.exists()


class _FakeHardwareExecutor(ArmExecutorBase):
    """用于验证真机执行器模式下动臂前终端确认门控。"""

    is_dry_run = False

    def __init__(self):
        self.events = []

    def plan(self, arm, actions):
        self.events.append(("plan", arm))
        return actions

    def execute(self, result):
        self.events.append(("execute", result))

    def shutdown(self) -> None:
        self.events.append(("shutdown",))


def test_tcp_and_base_offsets_on_tilted_box():
    path = dict(pre_retreat=0.12, press_down=0.03, lift_up=0.03, retreat=0.05)
    plan = build_grasp_plan(
        np.array([0.6, 0.1, 1.0]), np.array([0.8, 0.0, -0.6]), np.eye(4),
        z_offset_m=0.05, normal_push_offset_m=0.08,
    )
    actions = pick_sequence(plan, path)
    pre, insert, press, lift, retreat = [goal for mode, _, goal in actions if mode != "Gripper"]
    # 用独立给定的倾斜坐标轴区分基座高度偏置和 TCP 局部平移。
    x = np.array([0.8, 0.0, -0.6])
    z = np.array([0.6, 0.0, 0.8])
    assert insert.position == pytest.approx(plan.p_front_base + [0, 0, 0.05] + 0.08 * x)
    assert pre.position == pytest.approx(insert.position - 0.12 * x)
    assert press.position == pytest.approx(insert.position - 0.03 * z)
    assert lift.position == pytest.approx(insert.position)
    assert retreat.position == pytest.approx(lift.position - 0.05 * x)
    base = offset(insert, z=-0.03, frame="base_link")
    assert base.position == pytest.approx(insert.position - [0, 0, 0.03])
    assert base.quat_xyzw == pytest.approx(insert.quat_xyzw)
    with pytest.raises(ValueError, match="坐标系"):
        offset(insert, x=0.1, frame="typo")
    with pytest.raises(ValueError, match="press_down"):
        pick_sequence(plan, {**path, "press_down": float("nan")})


def test_executor_adapter_and_offline_cli_regression(calibration_path, pipeline_config_path, tmp_path, monkeypatch):
    """验证 DryRunExecutor、规划后取消门控，以及 run_grasp --offline-dir 全链路回归。"""
    cal = load_head_camera_calibration(calibration_path)
    T_base_cam = _ex001_T_base_cam()
    orig_rgb, mask_rgb, disp_f16, _, _, _ = _synthesize_coffee_box_scene(
        cal,
        p_front_base=np.array([0.82, 0.12, 1.18]),
        n_in_base=np.array([0.98, 0.18, -0.08]),
        T_base_cam=T_base_cam,
    )

    # 准备离线目录
    offline_dir = tmp_path / "offline_case"
    offline_dir.mkdir()
    cv2.imwrite(str(offline_dir / "orig_rgb.png"), orig_rgb)
    cv2.imwrite(str(offline_dir / "target_mask_orig.png"), mask_rgb)
    np.save(offline_dir / "disparity_f16.npy", disp_f16)
    (offline_dir / "T_base_cam.json").write_text(
        json.dumps({"T_base_cam": T_base_cam.tolist()}), encoding="utf-8"
    )

    # 通过临时配置把 debug_dir 指向 tmp_path，避免污染仓库目录
    import yaml

    cfg_data = yaml.safe_load(Path(pipeline_config_path).read_text(encoding="utf-8"))
    cfg_data["visualization"]["debug_dir"] = str(tmp_path / "cli_debug")
    cfg_data["grasp"]["path"]["lift_up"] = 0.012
    tmp_cfg = tmp_path / "pipeline.yaml"
    tmp_cfg.write_text(yaml.safe_dump(cfg_data, allow_unicode=True), encoding="utf-8")

    parser = build_arg_parser()
    args = parser.parse_args(
        [
            "--config",
            str(tmp_cfg),
            "--offline-dir",
            str(offline_dir),
            "--dry-run",
            "--no-gui-vis",
            "--request-id",
            "ut_cli_offline",
        ]
    )
    dry_exec = DryRunExecutor()
    out = run_task_from_args(cfg_data, args, executor=dry_exec)
    assert out["ok"] is True
    assert not out["planned"] and not out["executed"]
    assert out["grasp_plan"].arm == "left"
    assert out["actions"] is dry_exec.actions
    assert [(mode, name) for mode, name, _ in dry_exec.actions] == [
        ("Gripper", "open"), ("MoveJ", "pre"), ("MoveL", "insert"), ("MoveL", "press"),
        ("Gripper", "close"), ("MoveL", "lift"), ("MoveL", "retreat"),
    ]
    assert (tmp_path / "cli_debug" / "ut_cli_offline" / "overlay_2d.png").exists()
    assert (tmp_path / "cli_debug" / "ut_cli_offline" / "scene_3d.png").exists()
    summary_path = tmp_path / "cli_debug" / "ut_cli_offline" / "result_summary.json"
    saved = json.loads(summary_path.read_text())["grasp_plan"]
    assert [a["name"] for a in saved["actions"]] == [name for _, name, _ in dry_exec.actions]
    lift = np.array(saved["waypoints"]["lift"]["xyz_m"])
    press = np.array(saved["waypoints"]["press"]["xyz_m"])
    assert lift - press == pytest.approx(0.012 * out["grasp_plan"].rotation_base[:, 2])

    # 即使跳过确认，--dry-run 也应完成模拟流程，传入的硬件执行器应收到零次调用。
    args.no_confirm = True
    hardware = _FakeHardwareExecutor()
    # 在编排函数里替换路径，落盘和干跑均应直接使用新列表。
    custom = [("MoveJ", "only_target", out["grasp_plan"].front_pose)]
    changed = Mock(return_value=custom)
    monkeypatch.setattr(pipeline_api, "pick_sequence", changed)
    replay = run_task_from_args(cfg_data, args, executor=hardware)
    assert replay["ok"] and not replay["executed"]
    assert hardware.events == []
    changed.assert_called_once()
    assert replay["actions"] is custom
    assert list(json.loads(summary_path.read_text())["grasp_plan"]["waypoints"]) == ["only_target"]
    monkeypatch.undo()

    # 测试真机执行器模式下：输入 'q' 取消不触发任何动臂动作
    obs_stub = pipeline_api.SurfaceObservation(
        request_id="ut_cancel_gate",
        has_target=True,
        bundle=CaptureBundle(orig_rgb, orig_rgb, orig_rgb, 0.0),
        t_base_cam=T_base_cam,
        calibration=cal,
        plane_fit=out["plane_fit"],
        target_mask_orig=mask_rgb,
        disparity=disp_f16,
    )
    monkeypatch.setattr("seu_task_manager.task_fsm.perceive_box_surface", lambda *a, **kw: obs_stub)
    cfg_no_save = json.loads(json.dumps(cfg_data))
    cfg_no_save["visualization"]["save_debug"] = False
    hw_cancel = _FakeHardwareExecutor()
    cancel_res = TaskStateMachine(
        cfg_no_save,
        executor=hw_cancel,
        no_gui_vis=True,
        no_confirm=False,
        input_fn=lambda _: "q",
    ).run()
    assert cancel_res["ok"] is False
    assert cancel_res["planned"] is True
    assert cancel_res["executed"] is False
    assert hw_cancel.events == [("plan", "left"), ("shutdown",)]


def test_online_plan_only_from_cli(pipeline_config_path, calibration_path, monkeypatch):
    cfg = run_grasp.load_pipeline_config(pipeline_config_path)
    cfg["visualization"]["save_debug"] = False
    tf = _ex001_T_base_cam()
    rgb, mask, disp, *_ = _synthesize_coffee_box_scene(
        load_head_camera_calibration(calibration_path),
        p_front_base=np.array([0.82, 0.12, 1.18]), n_in_base=np.array([1., 0., 0.]),
        T_base_cam=tf,
    )
    bundle = CaptureBundle(rgb, rgb, rgb, 0.)
    monkeypatch.setattr(pipeline_api, "acquire_images_and_tf", lambda *a, **kw: (bundle, tf))
    warp = SimpleNamespace(lane_warp_rgb=rgb, homography_H=np.eye(3))
    monkeypatch.setattr(pipeline_api, "acquire_lane_warp_maybe_offline", lambda *a, **kw: warp)
    pair = PairInferenceResult(
        "test", "sequential", TargetMaskResponse(True, "test", True, target_mask_orig=mask),
        DisparityResponse(True, "test", disp, list(disp.shape)), False,
    )
    client = Mock()
    client.infer_pair.return_value = pair
    import seu_moveit_bringup as control

    class PlanningOnly:
        def __init__(self, **kwargs):
            self.orders = []
            self.closed = False

        def gripper_max_rad(self, arm):
            assert arm == "right"
            return 4.5

        def plan_sequence(self, arm, sequence, **kwargs):
            self.orders.append((arm, sequence, kwargs.get("attempts")))
            return SimpleNamespace(steps=[], gripper_max_rad=4.5)

        def close(self):
            self.closed = True

    planner = PlanningOnly()
    monkeypatch.setattr(control, "ArmControl", lambda **kw: planner)
    args = build_arg_parser().parse_args(
        ["--plan-only", "--executor", "moveit", "--arm", "right", "--no-gui-vis", "--no-confirm"]
    )
    pair.mask_result.has_target = False
    assert run_task_from_args(cfg, args, remote_client=client)["has_target"] is False
    assert not planner.orders
    planner.closed = False
    pair.mask_result.has_target = True
    out = run_task_from_args(cfg, args, remote_client=client)
    assert out["ok"] and out["planned"] and not out["executed"]
    assert planner.closed
    [(side, actions, attempts)] = planner.orders
    assert side == "right"
    assert attempts == cfg["executor"]["plan_attempts_per_arm"]
    plan = out["grasp_plan"]
    assert [type(a) for a in actions] == [
        control.Gripper, control.MoveJ, control.MoveL, control.MoveL, control.Gripper, control.MoveL, control.MoveL,
    ]
    assert [a.position * 4.5 for a in actions if isinstance(a, control.Gripper)] == pytest.approx([
        plan.gripper_open_rad, plan.gripper_close_rad,
    ])
    for action, (_, name, target) in zip(actions, out["actions"], strict=True):
        assert action.name == name
        if isinstance(action, control.Gripper):
            continue
        assert action.check_tcp is (name not in {"press", "lift"})
        p, q = action.target.pose.position, action.target.pose.orientation
        assert action.target.header.frame_id == "base_link"
        assert [p.x, p.y, p.z] == pytest.approx(target.position)
        assert [q.x, q.y, q.z, q.w] == pytest.approx(target.quat_xyzw)


def test_offline_rejects_moveit_execution_before_collecting_images(pipeline_config_path, tmp_path):
    cfg = run_grasp.load_pipeline_config(pipeline_config_path)
    args = build_arg_parser().parse_args(["--offline-dir", str(tmp_path), "--executor", "moveit"])
    with pytest.raises(ValueError, match="--offline-dir"):
        run_task_from_args(cfg, args)


def test_plan_only_cli_returns_success_without_execution(monkeypatch):
    monkeypatch.setattr(run_grasp, "run_task_from_args",
                        lambda cfg, args: dict(ok=True, planned=True, executed=False))
    assert run_grasp.main(["--plan-only"]) == 0


def test_final_plan_failure_skips_confirmation_and_cleans_up(pipeline_config_path, calibration_path, monkeypatch):
    cfg = run_grasp.load_pipeline_config(pipeline_config_path)
    cfg["visualization"]["save_debug"] = False
    cal = load_head_camera_calibration(calibration_path)
    tf = _ex001_T_base_cam()
    rgb, mask, disp, *_ = _synthesize_coffee_box_scene(
        cal, p_front_base=np.array([0.82, 0.12, 1.18]), n_in_base=np.array([1., 0., 0.]), T_base_cam=tf
    )
    aligned = align_disparity_to_rgb_mask(disp, mask, cal)
    fit = fit_front_plane(aligned.points_cam, aligned.pixels_uv, mask)
    obs = pipeline_api.SurfaceObservation(
        request_id="ut_fail_cleanup",
        has_target=True,
        bundle=CaptureBundle(rgb, rgb, rgb, 0.0),
        t_base_cam=tf,
        calibration=cal,
        plane_fit=fit,
        target_mask_orig=mask,
        disparity=disp,
    )
    monkeypatch.setattr("seu_task_manager.task_fsm.perceive_box_surface", lambda *a, **kw: obs)

    class FailedPlan(_FakeHardwareExecutor):
        def plan(self, arm, actions):
            self.events.append(("plan_fail", arm))
            raise RuntimeError("retreat 规划失败")

    executor = FailedPlan()
    res = TaskStateMachine(
        cfg,
        executor=executor,
        no_switch_arm=True,
        no_gui_vis=True,
        input_fn=lambda _: pytest.fail("不应进入确认"),
    ).run()
    assert res["ok"] is False
    assert res["planned"] is False
    assert res["executed"] is False
    assert executor.events == [("plan_fail", "left"), ("shutdown",)]
