"""grasp_box_executor 核心数学变换与配置加载单元测试。"""

import math
import numpy as np

from grasp_box_executor.config import TcpOffsetConfig, WorkspaceBounds, load_executor_config
from grasp_box_executor.tcp_kinematics import (
    Pose3D,
    TcpKinematics,
    base_to_neutral_pose,
    cosine_ease,
    interpolate_se3,
)


def test_flange_tcp_round_trip():
    """验证法兰 <-> TCP 双向换算可逆，且准确叠加原厂偏置 [0.215, 0, -0.01]。"""
    kin = TcpKinematics(TcpOffsetConfig(x=0.215, y=0.0, z=-0.01))
    flange = Pose3D.from_xyz_rpy(0.30, 0.27, 1.32, 0.1, -0.2, 0.35)
    tcp = kin.flange_to_tcp(flange)
    flange_back = kin.tcp_to_flange(tcp)

    assert flange.position_distance(flange_back) < 1e-9
    assert flange.rotation_distance(flange_back) < 1e-9

    # 零姿态时 TCP 应严格等于法兰坐标加上 [0.215, 0, -0.01]
    flange_zero = Pose3D.from_xyz_rpy(0.30, 0.27, 1.32, 0.0, 0.0, 0.0)
    tcp_zero = kin.flange_to_tcp(flange_zero)
    assert np.allclose([tcp_zero.x, tcp_zero.y, tcp_zero.z], [0.515, 0.27, 1.31], atol=1e-9)


def test_rotate_about_tcp_keeps_fingertip_fixed():
    """验证绕指尖 TCP 原地旋转 Yaw 30° 时，指尖位置不变而法兰绕指尖摆动。"""
    kin = TcpKinematics(TcpOffsetConfig(x=0.215, y=0.0, z=-0.01))
    flange_init = Pose3D.from_xyz_rpy(0.30, 0.27, 1.32, 0.0, 0.0, 0.0)
    tcp_init = kin.flange_to_tcp(flange_init)

    # 在 tcp 局部系下纯旋转 Yaw +30°
    tcp_rot = kin.apply_delta_tcp(tcp_init, dxyz=(0.0, 0.0, 0.0), drpy=(0.0, 0.0, math.radians(30.0)))
    assert tcp_init.position_distance(tcp_rot) < 1e-9
    assert abs(tcp_init.rotation_distance(tcp_rot) - math.radians(30.0)) < 1e-9

    # 反算出的新法兰位置必须发生相应平移，才能保证指尖 TCP 原地不动
    flange_new = kin.tcp_to_flange(tcp_rot)
    assert flange_new.position_distance(flange_init) > 0.10
    # 用新法兰再正算回 TCP，指尖位置仍与初始指尖重合
    tcp_verify = kin.flange_to_tcp(flange_new)
    assert tcp_verify.position_distance(tcp_init) < 1e-9


def test_apply_delta_base_rotation_centered_at_tcp():
    """验证 base_link 参考系下旋转同样以当前 TCP 为中心，不会绕底盘原点甩臂。"""
    tcp = Pose3D.from_xyz_rpy(0.55, 0.25, 1.20, 0.0, 0.0, 0.0)
    moved = TcpKinematics.apply_delta_base(tcp, dxyz=(0.02, -0.01, 0.03), drpy=(0.0, 0.0, math.radians(20.0)))
    assert np.allclose([moved.x, moved.y, moved.z], [0.57, 0.24, 1.23], atol=1e-9)
    assert abs(tcp.rotation_distance(moved) - math.radians(20.0)) < 1e-9


def test_interpolate_se3_and_cosine_ease():
    """验证 SE(3) 插值端值、中点及余弦缓入缓出曲线。"""
    p0 = Pose3D.from_xyz_rpy(0.3, 0.2, 1.0, 0.0, 0.0, 0.0)
    p1 = Pose3D.from_xyz_rpy(0.5, 0.4, 1.2, 0.0, 0.0, math.radians(60.0))
    mid = interpolate_se3(p0, p1, 0.5)
    assert np.allclose([mid.x, mid.y, mid.z], [0.4, 0.3, 1.1], atol=1e-9)
    assert abs(p0.rotation_distance(mid) - math.radians(30.0)) < 1e-9
    assert abs(cosine_ease(0, 100) - 0.0) < 1e-9
    assert abs(cosine_ease(50, 100) - 0.5) < 1e-9
    assert abs(cosine_ease(100, 100) - 1.0) < 1e-9


def test_workspace_bounds_and_config_loading():
    """验证软围栏校验及 YAML 配置 + 原厂 gripper_tcp.yaml 读取。"""
    cfg = load_executor_config()
    assert cfg.base_frame_id == "base_link"
    assert abs(cfg.tcp_offset.x - 0.215) < 1e-6
    assert abs(cfg.tcp_offset.z - (-0.01)) < 1e-6
    assert cfg.moveit_joint_stream.max_velocity_scaling > 0.0

    b = WorkspaceBounds(0.05, 0.90, -0.25, 0.85, 0.15, 1.90)
    assert b.contains(0.50, 0.25, 1.30)[0] is True
    assert b.contains(1.20, 0.25, 1.30)[0] is False


def test_base_to_neutral_pose_zero_jump_and_exact_delta():
    """验证 base_link -> {left,right}_arm_neutral 换算零跳变且 +1cm 严格等于 +0.01m。

    使用本机 EX001 实测双话题位姿（left 与 right 均已验证与 base_link 存在
    (0.3105, ±0.2660, 1.3205) m 平移偏置），确保不会再次出现 +1.32m 阶跃飞车。
    """
    # 1. 本机实测左臂位姿（来自 /whole_body/left_arm/end_pose 与 /left_arm/end_pose）
    live_base_l = Pose3D(0.42851, 0.43154, 1.75116, 0.00852, -0.10216, 0.19639, 0.97515)
    live_neutral_l = Pose3D(0.11801, 0.16554, 0.43067, 0.00852, -0.10216, 0.19639, 0.97515)

    # 零增量目标：换算后必须严格与实测 neutral 重合（零跳变）
    same_l = base_to_neutral_pose(live_base_l, live_base_l, live_neutral_l)
    assert same_l.position_distance(live_neutral_l) < 1e-9
    assert same_l.rotation_distance(live_neutral_l) < 1e-9

    # 在 base_link 下按一次 R（+Z 上升 1.0 cm = 0.01 m）
    target_base_up = TcpKinematics.apply_delta_base(live_base_l, dxyz=(0.0, 0.0, 0.01))
    target_neutral_up = base_to_neutral_pose(target_base_up, live_base_l, live_neutral_l)
    delta_xyz = np.array([
        target_neutral_up.x - live_neutral_l.x,
        target_neutral_up.y - live_neutral_l.y,
        target_neutral_up.z - live_neutral_l.z,
    ])
    assert np.allclose(delta_xyz, [0.0, 0.0, 0.01], atol=1e-6)
    assert abs(target_neutral_up.position_distance(live_neutral_l) - 0.01) < 1e-6
    assert target_neutral_up.rotation_distance(live_neutral_l) < 1e-6

    # 2. 本机实测右臂位姿 + 非零姿态验证
    live_base_r = Pose3D(0.23206, -0.18174, 1.30227, 0.30511, 0.06698, 0.05272, 0.94850)
    live_neutral_r = Pose3D(-0.07844, 0.08426, -0.01823, 0.30511, 0.06698, 0.05272, 0.94850)
    target_base_r = TcpKinematics.apply_delta_base(live_base_r, dxyz=(0.01, -0.02, -0.01))
    target_neutral_r = base_to_neutral_pose(target_base_r, live_base_r, live_neutral_r)
    assert np.allclose(
        [
            target_neutral_r.x - live_neutral_r.x,
            target_neutral_r.y - live_neutral_r.y,
            target_neutral_r.z - live_neutral_r.z,
        ],
        [0.01, -0.02, -0.01],
        atol=1e-6,
    )

    # 3. 通用刚体旋转偏置情形（即便 neutral 系相对 base_link 存在旋转，仍保证零跳变且刚体距离守恒）
    t_b_n = Pose3D.from_xyz_rpy(0.31, 0.26, 1.32, 0.1, -0.2, 0.5).to_matrix()
    live_n_gen = Pose3D.from_xyz_rpy(0.10, -0.05, 0.20, 0.2, 0.3, -0.4)
    live_b_gen = Pose3D.from_matrix(t_b_n @ live_n_gen.to_matrix())
    target_b_gen = TcpKinematics.apply_delta_base(
        live_b_gen, dxyz=(0.01, 0.0, 0.02), drpy=(0.0, 0.0, math.radians(5.0))
    )
    target_n_gen = base_to_neutral_pose(target_b_gen, live_b_gen, live_n_gen)
    assert abs(target_n_gen.position_distance(live_n_gen) - math.hypot(0.01, 0.02)) < 1e-9
    assert abs(target_n_gen.rotation_distance(live_n_gen) - math.radians(5.0)) < 1e-9
