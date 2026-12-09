"""执行层实时安全看门狗模块（SafetyWatchdog）。

提供 4 重独立安全护栏：
1. TCP 三维工作空间软围栏校验（防止误操作撞底盘/超伸）；
2. 6 关节软件限位校验（对齐本机 EX001 6DOF HY_1.0 真实限位）；
3. 实时关节跟踪误差监测（早于底层 safety_controller 的 0.5 rad 硬保护熔断）；
4. 接入原厂 Turing 夹爪视觉碰撞检测（/arm/collision_status）及外部即时停机信号（Space / Ctrl+C）。
"""

from __future__ import annotations

import threading
from typing import Optional, Sequence, Tuple

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_msgs.msg import Bool, Float64

from grasp_box_executor.config import ExecutorConfig
from grasp_box_executor.tcp_kinematics import Pose3D


class SafetyWatchdog:
    """末端运动执行安全监控器。"""

    def __init__(self, node: Node, config: ExecutorConfig, cb_group: Optional[ReentrantCallbackGroup] = None):
        self._node = node
        self._config = config
        self._cb_group = cb_group or ReentrantCallbackGroup()
        self._lock = threading.Lock()

        # 外部软急停/冻结事件：置位后所有执行循环在下一拍（<=20ms）立刻中止
        self._stop_event = threading.Event()

        # 夹爪碰撞检测状态（来自 ex001_turing-gripper_collision_detection-1）
        self._collision_detected: bool = False
        self._collision_distance: Optional[float] = None

        if config.safety.enable_collision_watchdog:
            self._coll_sub = node.create_subscription(
                Bool,
                config.safety.collision_status_topic,
                self._on_collision_status,
                5,
                callback_group=self._cb_group,
            )
            self._dist_sub = node.create_subscription(
                Float64,
                config.safety.collision_distance_topic,
                self._on_collision_distance,
                5,
                callback_group=self._cb_group,
            )

    def _on_collision_status(self, msg: Bool) -> None:
        with self._lock:
            self._collision_detected = bool(msg.data)

    def _on_collision_distance(self, msg: Float64) -> None:
        with self._lock:
            self._collision_distance = float(msg.data)

    def request_stop(self) -> None:
        """触发即时停机/冻结信号（例如用户按下 Space 或 Ctrl+C）。"""
        self._stop_event.set()

    def clear_stop(self) -> None:
        """在新一段运动开始前复位停机信号。"""
        self._stop_event.clear()

    @property
    def stop_requested(self) -> bool:
        return self._stop_event.is_set()

    @property
    def collision_status(self) -> Tuple[bool, Optional[float]]:
        with self._lock:
            return self._collision_detected, self._collision_distance

    def check_tcp_bounds(self, arm: str, tcp_pose_base: Pose3D) -> Tuple[bool, str]:
        """校验目标 TCP 位姿是否位于该侧机械臂的软围栏内。"""
        bounds = self._config.workspace_bounds.get(arm)
        if bounds is None:
            return False, f"未知机械臂名称: {arm}"
        return bounds.contains(tcp_pose_base.x, tcp_pose_base.y, tcp_pose_base.z)

    def check_joint_limits(self, q: Sequence[float]) -> Tuple[bool, str]:
        """校验 6 个关节目标角是否均在软件安全限位内。"""
        if len(q) != 6:
            return False, f"关节目标维度错误: 期望 6，实际 {len(q)}"
        for i, (val, lo, hi) in enumerate(zip(q, self._config.joint_lower, self._config.joint_upper)):
            if not (lo <= val <= hi):
                return False, f"joint{i + 1}={val:.4f} rad 超出安全限位 [{lo:.3f}, {hi:.3f}]"
        return True, ""

    def check_runtime_tick(
        self,
        q_cmd: Optional[Sequence[float]] = None,
        q_actual: Optional[Sequence[float]] = None,
    ) -> Tuple[bool, str]:
        """在流式下发的每一拍执行的实时安全检查。"""
        if self._stop_event.is_set():
            return False, "收到手动停止/冻结信号"

        if self._config.safety.enable_collision_watchdog:
            with self._lock:
                coll = self._collision_detected
                dist = self._collision_distance
            if coll:
                return False, f"触发夹爪碰撞告警 (/arm/collision_status=True, dist={dist})"

        if q_cmd is not None and q_actual is not None and len(q_cmd) == len(q_actual):
            max_err = max(abs(c - a) for c, a in zip(q_cmd, q_actual))
            if max_err > self._config.safety.max_tracking_error_rad:
                return (
                    False,
                    f"关节跟踪误差超限: max_err={max_err:.4f} rad > "
                    f"{self._config.safety.max_tracking_error_rad:.3f} rad",
                )

        return True, ""
