"""抓取任务只编排动作。TCP 规划、状态传递和轨迹执行由公共 ArmControl 负责。"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import replace
from typing import Callable, Mapping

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
        ("Gripper", "open",    plan.gripper_open_rad),
        ("MoveJ",   "pre",     pre),
        ("MoveL",   "insert",  insert),
        ("MoveL",   "press",   press),
        ("Gripper", "close",   plan.gripper_close_rad),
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
            detail = (f"xyz=({goal.x:+.4f}, {goal.y:+.4f}, {goal.z:+.4f}) m "
                      f"rpy=({r:+.1f}, {p:+.1f}, {y:+.1f}) deg")
        else:
            detail = f"{goal:.3f} rad"
        lines.append(f"  {mode:7s} {name:12s} {detail}")
    return "\n".join(lines)


class ArmExecutorBase(ABC):
    is_dry_run = False

    @abstractmethod
    def plan(self, arm, actions):
        """完整预规划，禁止发出运动或夹爪指令。"""

    @abstractmethod
    def execute(self, result):
        """只执行已经规划好的结果。"""

    @abstractmethod
    def shutdown(self):
        """释放本次规划使用的资源。"""


class DryRunExecutor(ArmExecutorBase):
    """支持无 ROS 环境下回放几何和编排。"""

    is_dry_run = True

    def __init__(self):
        self.actions = []

    def plan(self, arm, actions):
        self.actions = actions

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
    def __init__(self, server, extra_site_packages, position_tolerance_m, orientation_tolerance_deg):
        self.server = server
        self.extra_site_packages = extra_site_packages
        self.position_tolerance_m = position_tolerance_m
        self.orientation_tolerance_deg = orientation_tolerance_deg
        self.control = None
        self.context = None

    def plan(self, arm, actions):
        import rclpy
        from rclpy.context import Context
        from seu_moveit_bringup import ArmControl, Gripper, MoveJ, MoveL

        self.context = Context()
        rclpy.init(args=[], context=self.context)
        self.control = ArmControl(context=self.context, sdk_server=self.server)
        # The grasp recipe stores motor radians. Only the ArmControl API uses 0..1.
        max_rad = self.control.gripper_max_rad(arm) if any(mode == "Gripper" for mode, _, _ in actions) else None
        motions = {"MoveJ": MoveJ, "MoveL": MoveL}
        sequence = [
            Gripper(goal / max_rad, name) if mode == "Gripper" else motions[mode](tcp_target(goal), name)
            for mode, name, goal in actions
        ]
        result = self.control.plan_sequence(
            arm, sequence, attempts=2,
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
            print(f"[PLAN] {step.motion.name} 通过，{len(points)} 点，"
                  f"{stamp.sec + stamp.nanosec * 1e-9:.3f} s")
        return result

    def execute(self, result):
        from grasp_box_vision.camera_capture import import_x2robot

        import_x2robot(self.extra_site_packages)
        self.control.execute_sequence(result)

    def shutdown(self):
        try:
            if self.control is not None:
                self.control.close()
                self.control = None
        finally:
            if self.context is not None:
                self.context.try_shutdown()
                self.context = None


def execute_pick_sequence(
    executor: ArmExecutorBase,
    plan: GraspPlan,
    actions: list[tuple[str, str, Pose6D | float]],
    *,
    plan_only: bool = False,
    confirm_before_move: bool = True,
    input_fn: Callable[[str], str] | None = None,
) -> bool:
    """整组通过后才允许确认和执行。仅规划成功也返回 True。"""
    print(format_grasp_plan_summary(plan, actions))
    try:
        result = executor.plan(plan.arm, actions)
        if executor.is_dry_run or plan_only:
            return True
        if confirm_before_move:
            try:
                answer = (input_fn or input)("全部规划通过。请核对环境和路径，按 Enter 执行，其他输入取消。")
            except (EOFError, KeyboardInterrupt):
                return False
            if answer.strip():
                return False
        executor.execute(result)
        return True
    finally:
        executor.shutdown()
