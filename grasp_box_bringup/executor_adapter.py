"""抓取任务动作编排与会话级执行器适配器。TCP 规划、状态传递和轨迹执行由公共 ArmControl 负责。"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import replace
import time
from typing import Iterable, Mapping

import numpy as np

from grasp_box_geometry.pose_builder import GraspPlan, Pose6D


def offset(pose: Pose6D, *, x=0.0, y=0.0, z=0.0, frame="tcp") -> Pose6D:
    """相对输入位姿平移（米），保留朝向。默认沿该位姿的 TCP 轴平移。"""
    delta = np.array([x, y, z], dtype=float)
    if not np.isfinite(delta).all():
        raise ValueError("位姿平移量必须是有限数")
    if frame == "tcp":
        delta = pose.to_matrix()[:3, :3] @ delta
    elif frame != "base_link":
        raise ValueError(f"未知偏移坐标系 {frame!r}，请选择 tcp 或 base_link")
    px, py, pz = pose.position + delta
    return replace(pose, x=float(px), y=float(py), z=float(pz))


def pick_sequence(plan: GraspPlan, path: Mapping[str, float]) -> list[tuple[str, str, Pose6D | float]]:
    """在这里定义路点和动作顺序。path 直接来自 YAML 的 grasp.path，距离单位为米。"""
    for key, value in path.items():
        if type(value) not in (int, float) or not np.isfinite(value) or value < 0:
            raise ValueError(f"grasp.path.{key} 必须是非负有限距离（米）")

    # 伸入点已包含 base_link 高度偏置和入盒法线偏置。后续平移按抓姿自身的轴计算。
    insert = plan.grasp_pose
    pre = offset(insert, x=-path["pre_retreat"])
    press = offset(insert, z=-path["press_down"])
    lift = offset(press, z=path["lift_up"])
    retreat = offset(lift, x=-path["retreat"])

    # 每行依次为动作类型、阶段名、TCP 目标或夹爪角度。
    return [
        ("Gripper", "close",    plan.gripper_close_rad),
        ("MoveJ",   "pre",     pre),
        ("MoveL",   "insert",  insert),
        ("MoveL",   "press",   press),
        ("MoveL",   "lift",    lift),
        ("MoveL",   "retreat", retreat),
    ]


def format_grasp_plan_summary(plan, actions):
    lines = [
        f"抓取动作（base_link 下的 TCP） | 执行臂 {plan.arm.upper()}",
        f"  正面中点 {plan.p_front_base.round(4)}，入盒法线 {plan.n_in_base.round(4)}",
        f"  z_offset={plan.z_offset_m:+.4f} m, normal_push={plan.normal_push_offset_m:+.4f} m",
    ]
    for mode, name, goal in actions:
        if isinstance(goal, Pose6D):
            r, p, y = goal.to_rpy_deg()
            detail = (
                f"xyz=({goal.x:+.4f}, {goal.y:+.4f}, {goal.z:+.4f}) m "
                f"rpy=({r:+.1f}, {p:+.1f}, {y:+.1f}) deg"
            )
        else:
            detail = f"{goal:.3f} rad"
        lines.append(f"  {mode:7s} {name:12s} {detail}")
    return "\n".join(lines)


class ArmExecutorBase(ABC):
    is_dry_run = False

    def open(self):
        """初始化会话级规划/执行资源（可重入）。"""
        return self

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.shutdown()
        return False

    @abstractmethod
    def plan(self, arm, actions):
        """完整预规划，禁止发出运动或夹爪指令。"""

    @abstractmethod
    def execute(self, result):
        """只执行已经规划好的结果。"""

    def backup_chassis(self, distance_m: float = 0.2, speed_mps: float = 0.1):
        """开环匀速直线后退底盘（干跑默认空实现）。"""

    def go_home(self, arm):
        """将指定机械臂回到 ik_homing 姿态（干跑默认空实现）。"""

    @abstractmethod
    def shutdown(self):
        """释放本次会话使用的资源。"""


class DryRunExecutor(ArmExecutorBase):
    """支持无 ROS 环境下回放几何和编排。"""

    is_dry_run = True

    def __init__(self):
        self.actions = []

    def plan(self, arm, actions):
        self.actions = actions
        return actions

    def execute(self, result):
        pass

    def shutdown(self):
        pass


def tcp_target(pose: Pose6D):
    from geometry_msgs.msg import PoseStamped

    target = PoseStamped()
    target.header.frame_id = "base_link"
    p, q = target.pose.position, target.pose.orientation
    p.x, p.y, p.z = pose.x, pose.y, pose.z
    q.x, q.y, q.z, q.w = pose.qx, pose.qy, pose.qz, pose.qw
    return target


class MoveItPickExecutor(ArmExecutorBase):
    """会话级 MoveIt 规划与 SDK 执行适配器。

    在进入状态机 `with executor:` 时只创建一次 `rclpy.Context` 与 `ArmControl`，
    供首选臂规划、换手重规划以及最终轨迹下发全程复用，退出时统一 `shutdown()`。
    """

    def __init__(
        self,
        server: str,
        extra_site_packages: str | None,
        position_tolerance_m: float,
        orientation_tolerance_deg: float,
        attempts_per_arm: int = 3,
        skip_tcp_check_stages: Iterable[str] = (),
    ):
        if type(attempts_per_arm) is not int or attempts_per_arm < 1:
            raise ValueError("attempts_per_arm 必须为正整数")
        if isinstance(skip_tcp_check_stages, str):
            raise ValueError("skip_tcp_check_stages 必须是阶段名列表，不能是单个字符串")
        self.server = server
        self.extra_site_packages = extra_site_packages
        self.position_tolerance_m = position_tolerance_m
        self.orientation_tolerance_deg = orientation_tolerance_deg
        self.attempts_per_arm = attempts_per_arm
        self.skip_tcp_check_stages = frozenset(skip_tcp_check_stages)
        self.control = None
        self.context = None

    def open(self):
        if self.control is not None:
            return self
        import rclpy
        from rclpy.context import Context
        from seu_moveit_bringup import ArmControl

        ctx = Context()
        rclpy.init(args=[], context=ctx)
        try:
            self.control = ArmControl(context=ctx, sdk_server=self.server)
        except Exception:
            ctx.try_shutdown()
            raise
        self.context = ctx
        return self

    def plan(self, arm, actions):
        from seu_moveit_bringup import Gripper, MoveJ, MoveL

        if self.control is None:
            self.open()
        # The grasp recipe stores motor radians. Only the ArmControl API uses 0..1.
        max_rad = (
            self.control.gripper_max_rad(arm)
            if any(mode == "Gripper" for mode, _, _ in actions)
            else None
        )
        motions = {"MoveJ": MoveJ, "MoveL": MoveL}
        sequence = [
            Gripper(goal / max_rad, name)
            if mode == "Gripper"
            else motions[mode](
                tcp_target(goal),
                name,
                check_tcp=name not in self.skip_tcp_check_stages,
            )
            for mode, name, goal in actions
        ]
        result = self.control.plan_sequence(
            arm,
            sequence,
            attempts=self.attempts_per_arm,
            position_tolerance_m=self.position_tolerance_m,
            orientation_tolerance_deg=self.orientation_tolerance_deg,
        )
        if max_rad is not None and result.gripper_max_rad != max_rad:
            raise RuntimeError("夹爪量程已变化，请重新规划")
        for step in result.steps:
            if isinstance(step, Gripper):
                continue
            points = step.trajectory.joint_trajectory.points
            stamp = points[-1].time_from_start
            print(
                f"[PLAN] {arm} {step.motion.name} 通过，{len(points)} 点，"
                f"{stamp.sec + stamp.nanosec * 1e-9:.3f} s"
            )
        return result

    def execute(self, result):
        if self.control is None:
            raise RuntimeError("执行前必须先初始化并完成 MoveIt 预规划")
        from grasp_box_vision.camera_capture import import_x2robot

        import_x2robot(self.extra_site_packages)
        self.control.execute_sequence(result)

    def backup_chassis(self, distance_m: float = 0.2, speed_mps: float = 0.1):
        if distance_m <= 0 or speed_mps <= 0:
            raise ValueError("distance_m 与 speed_mps 必须为正数")
        if self.control is None:
            self.open()
        from grasp_box_vision.camera_capture import import_x2robot

        import_x2robot(self.extra_site_packages)
        sdk_backend = self.control._sdk
        sdk_backend.prepare()
        robot, sdk = sdk_backend._robot, sdk_backend._types

        reply = robot.chassis.set_control_mode(
            sdk.ChassisControlModeParam(mode=sdk.ChassisControlMode.VELOCITY),
            timeout=3.0,
        )
        if not reply.is_success:
            raise RuntimeError(f"切换底盘速度模式失败：{reply.error_message}")

        dt = 0.05  # 20 Hz（SDK 要求 >10 Hz 才响应）
        steps = max(1, int(round(distance_m / speed_mps / dt)))
        vel = sdk.ChassisVelocity(vel_x=-speed_mps, vel_y=0.0, vel_yaw=0.0)
        zero = sdk.ChassisVelocity(vel_x=0.0, vel_y=0.0, vel_yaw=0.0)
        try:
            for _ in range(steps):
                vel_reply = robot.chassis.set_velocity(vel, timeout=1.0)
                if not vel_reply.is_success:
                    raise RuntimeError(f"底盘后退速度下发失败：{vel_reply.error_message}")
                time.sleep(dt)
        finally:
            for _ in range(5):
                robot.chassis.set_velocity(zero, timeout=1.0)
                time.sleep(dt)

    def go_home(self, arm):
        if self.control is None:
            self.open()
        from grasp_box_vision.camera_capture import import_x2robot

        import_x2robot(self.extra_site_packages)
        self.control.move_home(f"{arm}_arm")

    def shutdown(self):
        try:
            if self.control is not None:
                self.control.close()
                self.control = None
        finally:
            if self.context is not None:
                self.context.try_shutdown()
                self.context = None
