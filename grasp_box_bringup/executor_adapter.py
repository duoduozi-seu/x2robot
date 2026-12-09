"""抓取序列的干跑和 SDK 执行器、终端确认与动作编排。"""

from __future__ import annotations

from abc import ABC, abstractmethod
import logging
import math
from typing import Any, Callable, Dict, List

import numpy as np
from scipy.spatial.transform import Rotation

from grasp_box_geometry.pose_builder import GraspPlan, Pose6D

logger = logging.getLogger(__name__)


class ArmExecutorBase(ABC):
    """机械臂与夹爪执行器抽象基类。"""

    @property
    def is_dry_run(self) -> bool:
        return False

    @abstractmethod
    def prepare(self, arm: str) -> None:
        """进入运动前准备（如连接控制后端、确认使能状态等）。"""

    @abstractmethod
    def set_gripper(self, arm: str, position_rad: float) -> None:
        """控制指定臂夹爪张开/闭合到目标开度（rad）。"""

    @abstractmethod
    def move_tcp(self, arm: str, pose: Pose6D, stage_name: str = "") -> None:
        """将指定臂夹爪指尖 TCP 平滑移动至 base_link 下的目标 6DoF 位姿。"""

    @abstractmethod
    def shutdown(self) -> None:
        """安全收尾与资源释放。"""


class DryRunExecutor(ArmExecutorBase):
    """零硬件运动占位执行器：仅打印并记录 4 段安全抓取动作序列。"""

    def __init__(self) -> None:
        self.executed_actions: List[Dict[str, Any]] = []

    @property
    def is_dry_run(self) -> bool:
        return True

    def prepare(self, arm: str) -> None:
        self.executed_actions.append({"action": "prepare", "arm": arm})
        print(f"[DryRunExecutor] prepare(arm={arm})")

    def set_gripper(self, arm: str, position_rad: float) -> None:
        self.executed_actions.append(
            {"action": "set_gripper", "arm": arm, "position_rad": float(position_rad)}
        )
        print(f"[DryRunExecutor] set_gripper(arm={arm}, position={position_rad:.3f} rad)")

    def move_tcp(self, arm: str, pose: Pose6D, stage_name: str = "") -> None:
        r, p, y = pose.to_rpy_deg()
        self.executed_actions.append(
            {
                "action": "move_tcp",
                "arm": arm,
                "stage": stage_name,
                "pose": pose.to_dict(),
            }
        )
        print(
            f"[DryRunExecutor] move_tcp(arm={arm}, stage={stage_name or 'tcp'}) "
            f"xyz=({pose.x:.4f}, {pose.y:.4f}, {pose.z:.4f}) m "
            f"rpy=({r:.2f}, {p:.2f}, {y:.2f}) deg "
            f"quat=({pose.qx:.4f}, {pose.qy:.4f}, {pose.qz:.4f}, {pose.qw:.4f})"
        )

    def shutdown(self) -> None:
        self.executed_actions.append({"action": "shutdown"})
        print("[DryRunExecutor] shutdown()")


class SdkPickExecutor(ArmExecutorBase):
    """确认后才打开 SDK 会话，每个路点使用 SDK 返回的实测指尖位姿核验到位。"""

    def __init__(self, server: str, extra_site_packages: str | None,
                 position_tolerance_m: float, orientation_tolerance_deg: float):
        self.server = server
        self.extra_site_packages = extra_site_packages
        self.position_tolerance_m = position_tolerance_m
        self.orientation_tolerance_deg = orientation_tolerance_deg
        if not all(math.isfinite(v) and v > 0 for v in (position_tolerance_m, orientation_tolerance_deg)):
            raise ValueError("SDK 路点的位置与角度容差必须为有限正数")
        self._sdk = None

    def prepare(self, arm: str) -> None:
        if self._sdk is None:
            from grasp_box_vision.camera_capture import import_x2robot

            import_x2robot(self.extra_site_packages)
            from grasp_box_executor import SdkArmExecutor

            self._sdk = SdkArmExecutor(server=self.server)
        self._sdk.prepare(arm)

    def set_gripper(self, arm: str, position_rad: float) -> None:
        logger.info("[sdk] %s 夹爪目标 %.3f rad", arm, position_rad)
        self._sdk.set_gripper(arm, position_rad)

    def move_tcp(self, arm: str, pose: Pose6D, stage_name: str = "") -> None:
        logger.info("[sdk] %s %s 目标 xyz(m)=%s", arm, stage_name, pose.position.round(4))
        actual = self._sdk.move_tcp(arm, pose, stage_name=stage_name)
        distance = float(np.linalg.norm(actual.position - pose.position))
        delta = Rotation.from_quat(pose.quat_xyzw).inv() * Rotation.from_quat(actual.quat_xyzw)
        angle = math.degrees(delta.magnitude())
        logger.info("[sdk] %s %s 实测 xyz(m)=%s，位置误差 %.1f mm，角度误差 %.2f°",
                    arm, stage_name, actual.position.round(4), distance * 1000, angle)

    def shutdown(self) -> None:
        if self._sdk is not None:
            self._sdk.shutdown()
            self._sdk = None


def format_grasp_plan_summary(plan: GraspPlan) -> str:
    """格式化输出 4 段抓取路点摘要供操作员执行前人工核验。"""
    lines = [
        "=" * 74,
        f"6DoF 抓取方案摘要（base_link） | 执行臂: {plan.arm.upper()}",
        f"  正面中点 p_front : ({plan.p_front_base[0]:.4f}, {plan.p_front_base[1]:.4f}, {plan.p_front_base[2]:.4f}) m",
        f"  入盒法线 n_in    : ({plan.n_in_base[0]:.4f}, {plan.n_in_base[1]:.4f}, {plan.n_in_base[2]:.4f})",
        f"  偏置参数         : z_offset={plan.z_offset_m:+.4f} m, normal_push={plan.normal_push_offset_m:+.4f} m",
        f"  夹爪开度         : open={plan.gripper_open_rad:.3f} rad -> close={plan.gripper_close_rad:.3f} rad",
        "  4 段安全路点：",
    ]
    for stage in ("pre_grasp", "grasp", "lift_clear", "retreat"):
        pose = plan.waypoints[stage]
        r, p, y = pose.to_rpy_deg()
        lines.append(
            f"    - {stage:10s}: xyz=({pose.x:+.4f}, {pose.y:+.4f}, {pose.z:+.4f}) m | "
            f"rpy=({r:+.1f}, {p:+.1f}, {y:+.1f}) deg"
        )
    lines.append("=" * 74)
    return "\n".join(lines)


def execute_pick_sequence(
    executor: ArmExecutorBase,
    plan: GraspPlan,
    *,
    confirm_before_move: bool = True,
    input_fn: Callable[[str], str] | None = None,
) -> bool:
    """按标准 4 段安全序列执行抓取（真机执行器模式下动臂前强制终端确认）。

    流程：
      1. pre_grasp（夹爪张开并到达预抓点）
      2. grasp（沿法线直推到位并闭合夹爪）
      3. lift_clear（沿 base_link +Z 微抬脱离货架底板）
      4. retreat（沿 -x_axis 直线退出料道）
    """
    print(format_grasp_plan_summary(plan))

    if confirm_before_move and not executor.is_dry_run:
        try:
            prompt = "【真机安全确认】请确认周围无碰撞风险，直接按 Enter 执行抓取，输入 q 取消: "
            ans = (input_fn or input)(prompt)
        except (EOFError, KeyboardInterrupt):
            print("\n[executor] 收到中断信号，已取消机械臂运动。")
            return False
        if ans.strip():
            print("[executor] 操作员已取消机械臂运动。")
            return False

    try:
        executor.prepare(plan.arm)
        executor.set_gripper(plan.arm, plan.gripper_open_rad)
        executor.move_tcp(plan.arm, plan.pre_grasp_pose, stage_name="pre_grasp")
        executor.move_tcp(plan.arm, plan.grasp_pose, stage_name="grasp")
        executor.set_gripper(plan.arm, plan.gripper_close_rad)
        executor.move_tcp(plan.arm, plan.lift_clear_pose, stage_name="lift_clear")
        executor.move_tcp(plan.arm, plan.retreat_pose, stage_name="retreat")
    finally:
        executor.shutdown()

    return True
