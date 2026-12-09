"""末端机械臂执行后端抽象与三种具体实现（策略模式）。

三种后端共享同一套 RobotModeGuard、TcpKinematics 与 SafetyWatchdog：
1. DryRunBackend（dry_run）：
   纯离线演练/可视化后端，不切模式、不下发任何硬件控制指令，可选在线调用 MoveIt 验算可达性；
2. CartesianRealtimeBackend（cartesian_realtime，原厂 SDK Mode 0）：
   基于 dual_arm_cartesian_controller，按 50 Hz SLERP + 余弦平滑小步插值下发
   /{left,right}_arm_cartesian_controller/pose_cmd（单步 <0.01m 远低于 jump_detection），
   键盘遥操手感最丝滑，同时也是二期近距视觉伺服的底层后端；
3. MoveItJointStreamBackend（moveit_joint_stream，原厂 SDK Mode 1，抓取计划主路径）：
   调用 ex001-moveit_servo-1 的 /compute_cartesian_path（带 PlanningScene 碰撞检测）生成
   无碰关节轨迹，再按 50 Hz 样条/线性重采样流式下发到 /{left,right}_arm_joint_controller/commands。
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
import math
import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple

from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetCartesianPath
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory

from grasp_box_executor.config import ArmTopicsConfig, ExecutorConfig
from grasp_box_executor.mode_guard import (
    RobotModeGuard,
    SDK_MODE_END_POSE,
    SDK_MODE_JOINT,
)
from grasp_box_executor.safety_watchdog import SafetyWatchdog
from grasp_box_executor.tcp_kinematics import (
    Pose3D,
    TcpKinematics,
    base_to_neutral_pose,
    cosine_ease,
    interpolate_se3,
)


@dataclass
class MotionResult:
    """一次运动或执行器动作的统一返回结果。"""

    success: bool
    message: str
    fraction: float = 1.0
    elapsed_sec: float = 0.0
    final_flange_pose: Optional[Pose3D] = None
    final_tcp_pose: Optional[Pose3D] = None


class RobotStateCache:
    """订阅并线程安全缓存双臂关节角、base_link 下法兰位姿、夹爪与升降高度。"""

    def __init__(self, node: Node, config: ExecutorConfig, cb_group: Optional[ReentrantCallbackGroup] = None):
        self._node = node
        self._config = config
        self._cb_group = cb_group or ReentrantCallbackGroup()
        self._lock = threading.Lock()

        self._arm_joints: Dict[str, List[float]] = {}
        self._arm_flange_poses: Dict[str, Pose3D] = {}
        self._arm_neutral_poses: Dict[str, Pose3D] = {}
        self._gripper_pos: Dict[str, float] = {}
        self._lift_pos: Optional[float] = None

        # 实时状态话题兼容 BEST_EFFORT 与 RELIABLE（本机控制器默认高频发布）
        qos_sensor = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._subs = []
        for arm_name, arm_cfg in config.arms.items():
            self._subs.append(
                node.create_subscription(
                    JointState,
                    arm_cfg.joint_states_topic,
                    self._make_arm_js_cb(arm_name, arm_cfg.joint_names),
                    qos_sensor,
                    callback_group=self._cb_group,
                )
            )
            self._subs.append(
                node.create_subscription(
                    PoseStamped,
                    arm_cfg.end_pose_topic,
                    self._make_end_pose_cb(arm_name),
                    qos_sensor,
                    callback_group=self._cb_group,
                )
            )
            self._subs.append(
                node.create_subscription(
                    PoseStamped,
                    arm_cfg.neutral_end_pose_topic,
                    self._make_neutral_pose_cb(arm_name),
                    qos_sensor,
                    callback_group=self._cb_group,
                )
            )
            self._subs.append(
                node.create_subscription(
                    JointState,
                    arm_cfg.gripper_states_topic,
                    self._make_gripper_cb(arm_name, arm_cfg.gripper_joint_name),
                    qos_sensor,
                    callback_group=self._cb_group,
                )
            )

        self._subs.append(
            node.create_subscription(
                JointState,
                config.lift.states_topic,
                self._on_lift_state,
                qos_sensor,
                callback_group=self._cb_group,
            )
        )

    def _make_arm_js_cb(self, arm_name: str, joint_names: Tuple[str, ...]):
        def _cb(msg: JointState) -> None:
            name_to_pos = dict(zip(msg.name, msg.position))
            if all(j in name_to_pos for j in joint_names):
                ordered = [float(name_to_pos[j]) for j in joint_names]
                with self._lock:
                    self._arm_joints[arm_name] = ordered

        return _cb

    def _make_end_pose_cb(self, arm_name: str):
        def _cb(msg: PoseStamped) -> None:
            pose = Pose3D.from_ros_pose(msg.pose)
            with self._lock:
                self._arm_flange_poses[arm_name] = pose

        return _cb

    def _make_neutral_pose_cb(self, arm_name: str):
        def _cb(msg: PoseStamped) -> None:
            pose = Pose3D.from_ros_pose(msg.pose)
            with self._lock:
                self._arm_neutral_poses[arm_name] = pose

        return _cb

    def _make_gripper_cb(self, arm_name: str, joint_name: str):
        def _cb(msg: JointState) -> None:
            if not msg.position:
                return
            pos = float(msg.position[0])
            if joint_name in msg.name:
                pos = float(msg.position[msg.name.index(joint_name)])
            with self._lock:
                self._gripper_pos[arm_name] = pos

        return _cb

    def _on_lift_state(self, msg: JointState) -> None:
        if not msg.position:
            return
        pos = float(msg.position[0])
        if self._config.lift.joint_name in msg.name:
            pos = float(msg.position[msg.name.index(self._config.lift.joint_name)])
        with self._lock:
            self._lift_pos = pos

    def get_arm_joints(self, arm: str) -> Optional[List[float]]:
        with self._lock:
            q = self._arm_joints.get(arm)
            return list(q) if q is not None else None

    def get_arm_flange_pose(self, arm: str) -> Optional[Pose3D]:
        with self._lock:
            return self._arm_flange_poses.get(arm)

    def get_arm_neutral_pose(self, arm: str) -> Optional[Pose3D]:
        """获取 /{left,right}_arm/end_pose（{left,right}_arm_neutral 坐标系下的法兰位姿）。"""
        with self._lock:
            return self._arm_neutral_poses.get(arm)

    def get_gripper_pos(self, arm: str) -> Optional[float]:
        with self._lock:
            return self._gripper_pos.get(arm)

    def get_lift_pos(self) -> Optional[float]:
        with self._lock:
            return self._lift_pos

    def wait_for_arm_data(self, arm: str, timeout_sec: float = 2.0) -> bool:
        """等待指定机械臂的关节、base_link 末端位姿与 neutral 末端位姿全部就绪。"""
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if (
                self.get_arm_joints(arm) is not None
                and self.get_arm_flange_pose(arm) is not None
                and self.get_arm_neutral_pose(arm) is not None
            ):
                return True
            time.sleep(0.05)
        return False


class MotionBackend(ABC):
    """机械臂末端运动执行后端抽象基类。"""

    name: str = "base"

    def __init__(
        self,
        node: Node,
        config: ExecutorConfig,
        kinematics: TcpKinematics,
        state_cache: RobotStateCache,
        mode_guard: RobotModeGuard,
        watchdog: SafetyWatchdog,
    ):
        self._node = node
        self._config = config
        self._kinematics = kinematics
        self._state = state_cache
        self._guard = mode_guard
        self._watchdog = watchdog

    @abstractmethod
    def prepare(self, recover_faults: bool = False) -> Tuple[bool, str]:
        """后端初始化（检查/恢复硬件状态并切换对应原厂控制模式）。"""

    @abstractmethod
    def get_current_flange_pose(self, arm: str) -> Optional[Pose3D]:
        """获取指定机械臂当前在 base_link 下的法兰（link6）位姿。"""

    @abstractmethod
    def move_to_flange_pose(
        self, arm: str, target_flange_pose: Pose3D, duration_sec: Optional[float] = None
    ) -> MotionResult:
        """驱动指定机械臂末端法兰平滑运动至目标位姿（base_link）。"""

    def execute_joint_trajectory(self, arm: str, trajectory: JointTrajectory) -> MotionResult:
        """直接流式执行由 MoveIt 规划好的关节轨迹（供后续 grasp_box_planner 调用）。"""
        return MotionResult(False, f"当前后端 {self.name} 不支持直接执行关节轨迹")

    def set_gripper(self, arm: str, target_rad: float) -> MotionResult:
        """控制指定侧夹爪开合至目标关节角（rad）。"""
        return MotionResult(False, f"当前后端 {self.name} 未实现夹爪控制")

    def set_lift(self, target_m: float) -> MotionResult:
        """控制升降腰移动至目标绝对高度（m）。"""
        return MotionResult(False, f"当前后端 {self.name} 未实现升降腰控制")

    def stop(self) -> None:
        """立即中止当前运动并尽量将指令冻结在当前位置。"""
        self._watchdog.request_stop()

    def shutdown(self, exit_sdk_mode: bool = False) -> Tuple[bool, str]:
        """清理退出，按需关闭 TASK_TYPE_SDK 回到 IDLE。"""
        self.stop()
        if exit_sdk_mode:
            return self._guard.stop_sdk_mode()
        return True, "已停止执行器"


class _CommonActuatorMixin:
    """为真机后端（Mode 0 / Mode 1）提供共用的夹爪与升降腰发布能力。"""

    def _init_aux_publishers(self, node: Node, config: ExecutorConfig) -> None:
        self._gripper_pubs = {
            arm_name: node.create_publisher(Float64MultiArray, arm_cfg.gripper_cmd_topic, 10)
            for arm_name, arm_cfg in config.arms.items()
        }
        self._lift_pub = node.create_publisher(Float64MultiArray, config.lift.cmd_topic, 10)

    def _send_gripper_cmd(self, arm: str, target_rad: float, config: ExecutorConfig) -> MotionResult:
        if arm not in self._gripper_pubs:
            return MotionResult(False, f"未知机械臂: {arm}")
        clamped = max(config.gripper_lower, min(config.gripper_upper, float(target_rad)))
        msg = Float64MultiArray()
        msg.data = [clamped]
        self._gripper_pubs[arm].publish(msg)
        return MotionResult(True, f"{arm} 夹爪指令已下发: {clamped:.3f} rad")

    def _send_lift_cmd(self, target_m: float, config: ExecutorConfig) -> MotionResult:
        clamped = max(config.lift.min_m, min(config.lift.max_m, float(target_m)))
        msg = Float64MultiArray()
        msg.data = [clamped]
        self._lift_pub.publish(msg)
        return MotionResult(True, f"升降腰目标高度已下发: {clamped:.3f} m")


def _call_cartesian_path_service(
    node: Node,
    client,
    config: ExecutorConfig,
    arm_cfg: ArmTopicsConfig,
    q_current: Sequence[float],
    target_flange_pose: Pose3D,
) -> Tuple[bool, str, Optional[JointTrajectory], float]:
    """调用 MoveIt /compute_cartesian_path 计算从当前状态到目标法兰位姿的直线关节轨迹。"""
    mcfg = config.moveit_joint_stream
    if not client.wait_for_service(timeout_sec=3.0):
        return False, "MoveIt 服务 /compute_cartesian_path 不可用（请检查 ex001-moveit_servo-1）", None, 0.0

    # 将起始关节角钳位在软件限位内，避免实机编码器微小越界导致 MoveIt 直接报 START_STATE_INVALID
    q_clamped = [
        max(lo, min(hi, float(q)))
        for q, lo, hi in zip(q_current, config.joint_lower, config.joint_upper)
    ]

    req = GetCartesianPath.Request()
    req.header.frame_id = config.base_frame_id
    req.header.stamp = node.get_clock().now().to_msg()
    req.group_name = arm_cfg.moveit_group
    req.link_name = arm_cfg.flange_link
    req.start_state.is_diff = True
    req.start_state.joint_state.header.stamp = req.header.stamp
    req.start_state.joint_state.name = list(arm_cfg.joint_names)
    req.start_state.joint_state.position = q_clamped
    req.waypoints = [target_flange_pose.to_ros_pose()]
    req.max_step = mcfg.max_step_m
    req.jump_threshold = mcfg.jump_threshold
    req.avoid_collisions = mcfg.avoid_collisions
    req.max_velocity_scaling_factor = mcfg.max_velocity_scaling
    req.max_acceleration_scaling_factor = mcfg.max_acceleration_scaling
    req.cartesian_speed_limited_link = arm_cfg.flange_link
    req.max_cartesian_speed = mcfg.max_cartesian_speed_mps

    event = threading.Event()
    holder = {}

    def _done(fut):
        holder["future"] = fut
        event.set()

    fut = client.call_async(req)
    fut.add_done_callback(_done)
    if not event.wait(timeout=config.safety.service_timeout_sec):
        return False, "调用 /compute_cartesian_path 超时", None, 0.0

    resp = holder["future"].result()
    fraction = float(resp.fraction)
    if resp.error_code.val != 1:
        return (
            False,
            f"MoveIt 笛卡尔规划失败: error_code={resp.error_code.val} ({resp.error_code.message}), fraction={fraction:.3f}",
            None,
            fraction,
        )
    if fraction < mcfg.min_fraction:
        return (
            False,
            f"笛卡尔路径完成度不足: fraction={fraction:.3f} < {mcfg.min_fraction:.2f}（可能触发碰撞或超出工作空间）",
            None,
            fraction,
        )
    traj = resp.solution.joint_trajectory
    if not traj.points:
        return False, "MoveIt 返回空轨迹", None, fraction

    return True, f"MoveIt 笛卡尔规划成功 (points={len(traj.points)}, fraction={fraction:.3f})", traj, fraction


class DryRunBackend(MotionBackend):
    """离线演练/调试后端：不切换机器人模式，不向硬件发任何控制指令。

    支持：
    - 若机器人在线则自动以真实法兰位姿作为仿真起点，否则使用标准站立位姿；
    - 可选 check_moveit=True，在离线模式下顺带在线验算 MoveIt /compute_cartesian_path 可达性。
    """

    name = "dry_run"

    def __init__(
        self,
        node: Node,
        config: ExecutorConfig,
        kinematics: TcpKinematics,
        state_cache: RobotStateCache,
        mode_guard: RobotModeGuard,
        watchdog: SafetyWatchdog,
        check_moveit: bool = False,
        cb_group: Optional[ReentrantCallbackGroup] = None,
    ):
        super().__init__(node, config, kinematics, state_cache, mode_guard, watchdog)
        self._check_moveit = check_moveit
        self._cb_group = cb_group or ReentrantCallbackGroup()
        self._virtual_flange: Dict[str, Pose3D] = {
            "left": Pose3D.from_xyz_rpy(0.31, 0.27, 1.32, 0.0, 0.0, 0.0),
            "right": Pose3D.from_xyz_rpy(0.31, -0.27, 1.32, 0.0, 0.0, 0.0),
        }
        self._virtual_gripper: Dict[str, float] = {"left": 0.5, "right": 0.5}
        self._virtual_lift: float = 0.78
        self._cart_cli = (
            node.create_client(GetCartesianPath, "/compute_cartesian_path", callback_group=self._cb_group)
            if check_moveit
            else None
        )

    def prepare(self, recover_faults: bool = False) -> Tuple[bool, str]:
        """读取在线状态初始化虚拟起点（只读，不发任何写指令）。"""
        synced = []
        for arm in self._config.arms:
            if self._state.wait_for_arm_data(arm, timeout_sec=0.8):
                live_pose = self._state.get_arm_flange_pose(arm)
                if live_pose is not None:
                    self._virtual_flange[arm] = live_pose
                    synced.append(arm)
            g = self._state.get_gripper_pos(arm)
            if g is not None:
                self._virtual_gripper[arm] = g
        lift = self._state.get_lift_pos()
        if lift is not None:
            self._virtual_lift = lift

        note = f"已从实机同步起点 {synced}" if synced else "实机状态未就绪，使用默认虚拟起点"
        if self._check_moveit:
            note += "（已开启 MoveIt 规划只读校验）"
        return True, f"[DRY-RUN] 离线演练就绪，{note}（不发送任何硬件指令）"

    def get_current_flange_pose(self, arm: str) -> Optional[Pose3D]:
        return self._virtual_flange.get(arm)

    def move_to_flange_pose(
        self, arm: str, target_flange_pose: Pose3D, duration_sec: Optional[float] = None
    ) -> MotionResult:
        t0 = time.monotonic()
        self._watchdog.clear_stop()
        cur_flange = self._virtual_flange.get(arm)
        dist_cm = (
            cur_flange.position_distance(target_flange_pose) * 100.0
            if cur_flange is not None
            else 0.0
        )
        ang_deg = (
            math.degrees(cur_flange.rotation_distance(target_flange_pose))
            if cur_flange is not None
            else 0.0
        )
        ccfg = self._config.cartesian_realtime
        est_dur = (
            max(
                ccfg.min_duration_sec,
                (dist_cm / 100.0) / max(1e-4, ccfg.linear_speed_mps),
                math.radians(ang_deg) / max(1e-4, ccfg.angular_speed_rps),
            )
            if duration_sec is None
            else float(duration_sec)
        )
        target_tcp = self._kinematics.flange_to_tcp(target_flange_pose)

        extra = ""
        fraction = 1.0
        if self._check_moveit and self._cart_cli is not None:
            q_now = self._state.get_arm_joints(arm)
            if q_now is not None:
                ok, msg, traj, fraction = _call_cartesian_path_service(
                    self._node, self._cart_cli, self._config, self._config.arms[arm], q_now, target_flange_pose
                )
                if not ok:
                    return MotionResult(
                        False, f"[DRY-RUN+MoveIt] {msg}", fraction=fraction, elapsed_sec=time.monotonic() - t0
                    )
                extra = f" | MoveIt 校验通过 ({len(traj.points)} 点, fraction={fraction:.2f})"
            else:
                extra = " | 跳过 MoveIt 校验（未收到实机关节角）"

        self._virtual_flange[arm] = target_flange_pose
        return MotionResult(
            success=True,
            message=(
                f"[DRY-RUN] 虚拟移动 {dist_cm:.2f}cm / {ang_deg:.1f}° "
                f"(设定速度 {ccfg.linear_speed_mps * 100:.1f}cm/s, 预计耗时 {est_dur:.2f}s){extra}"
            ),
            fraction=fraction,
            elapsed_sec=time.monotonic() - t0,
            final_flange_pose=target_flange_pose,
            final_tcp_pose=target_tcp,
        )

    def set_gripper(self, arm: str, target_rad: float) -> MotionResult:
        clamped = max(self._config.gripper_lower, min(self._config.gripper_upper, float(target_rad)))
        self._virtual_gripper[arm] = clamped
        return MotionResult(True, f"[DRY-RUN] {arm} 夹爪虚拟目标: {clamped:.3f} rad")

    def set_lift(self, target_m: float) -> MotionResult:
        clamped = max(self._config.lift.min_m, min(self._config.lift.max_m, float(target_m)))
        self._virtual_lift = clamped
        return MotionResult(True, f"[DRY-RUN] 升降腰虚拟高度: {clamped:.3f} m")


class CartesianRealtimeBackend(MotionBackend, _CommonActuatorMixin):
    """后端 A：基于原厂 SDK Mode 0（dual_arm_cartesian_controller）的实时笛卡尔执行器。

    实机核查确认的关键坐标约定：
    - dual_arm_cartesian_controller 在 on_activate 时以 neutral 零位作为基准（left_initial_pose_），
      /{left,right}_arm_cartesian_controller/pose_cmd 期望的是 **{left,right}_arm_neutral 坐标系**
      （与 /{left,right}_arm/end_pose 同系），而不是 base_link！
    - 本类先将上层统一的 base_link 目标经 base_to_neutral_pose() 严格换算到 neutral 坐标系，
      再执行首帧偏差 <3cm 硬熔断检查、双臂保持锁定与 50 Hz SLERP 余弦慢速插值（单步 <4mm）。
    """

    name = "cartesian_realtime"

    def __init__(
        self,
        node: Node,
        config: ExecutorConfig,
        kinematics: TcpKinematics,
        state_cache: RobotStateCache,
        mode_guard: RobotModeGuard,
        watchdog: SafetyWatchdog,
    ):
        super().__init__(node, config, kinematics, state_cache, mode_guard, watchdog)
        self._pose_pubs = {
            arm_name: node.create_publisher(PoseStamped, arm_cfg.pose_cmd_topic, 10)
            for arm_name, arm_cfg in config.arms.items()
        }
        self._init_aux_publishers(node, config)
        # 记录最近一次下发到 pose_cmd 的 neutral 系位姿（与 /{arm}_arm/end_pose 同系）
        self._last_cmd_neutral: Dict[str, Pose3D] = {}

    def prepare(self, recover_faults: bool = False) -> Tuple[bool, str]:
        health = self._guard.check_health(wait_telemetry_sec=1.5)
        if health.emergency_stop is True:
            return False, f"物理急停已触发，拒绝启动真机控制！({health.summary})"

        if recover_faults:
            ok, msg = self._guard.recover_arms_if_needed()
            if not ok:
                return False, msg
            g_ok, g_msg = self._guard.recover_grippers_if_needed()
            if not g_ok:
                self._node.get_logger().warning(f"夹爪自动恢复未完全成功（不影响手臂）: {g_msg}")
        elif not health.arms_enabled:
            return False, f"双臂存在未使能/FAULT 关节，请加 --recover 或先恢复故障 ({health.summary})"

        expected = {
            "dual_arm_cartesian_controller",
            "lift_absolute_movej_controller",
            "left_gripper_controller",
            "right_gripper_controller",
        }
        ok, msg = self._guard.ensure_sdk_mode(SDK_MODE_END_POSE, expected)
        if not ok:
            return False, msg

        # 等待双臂 base_link 与 neutral 双路反馈就绪，并立刻用当前实测 neutral 位姿锁定双臂，
        # 防止另一侧未操作的手臂在 dual_arm_cartesian_controller 激活后自动拉回零位！
        for arm in self._config.arms:
            if not self._state.wait_for_arm_data(arm, timeout_sec=2.5):
                return False, f"等待 {arm} 臂 /whole_body/{arm}_arm/end_pose 与 /{arm}_arm/end_pose 状态超时"
            live_neutral = self._state.get_arm_neutral_pose(arm)
            if live_neutral is not None:
                self._publish_neutral_pose(arm, live_neutral)

        return True, f"[Mode 0 实时笛卡尔 (neutral对齐)] {msg}"

    def get_current_flange_pose(self, arm: str) -> Optional[Pose3D]:
        return self._state.get_arm_flange_pose(arm)

    def _publish_neutral_pose(self, arm: str, neutral_pose: Pose3D) -> None:
        msg = PoseStamped()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = self._config.arms[arm].neutral_frame_id
        msg.pose = neutral_pose.to_ros_pose()
        self._pose_pubs[arm].publish(msg)
        self._last_cmd_neutral[arm] = neutral_pose

    def move_to_flange_pose(
        self, arm: str, target_flange_pose: Pose3D, duration_sec: Optional[float] = None
    ) -> MotionResult:
        t0 = time.monotonic()
        self._watchdog.clear_stop()

        live_base = self._state.get_arm_flange_pose(arm)
        live_neutral = self._state.get_arm_neutral_pose(arm)
        if live_base is None or live_neutral is None:
            return MotionResult(
                False,
                f"未获取到 {arm} 臂完整末端反馈 (/whole_body/{arm}_arm/end_pose 与 /{arm}_arm/end_pose)",
            )

        # 1. 将 base_link 下的目标法兰位姿严格换算到 {arm}_arm_neutral 坐标系
        target_neutral = base_to_neutral_pose(target_flange_pose, live_base, live_neutral)

        # 2. 若上次指令与实测 neutral 偏差 <1.5cm 则衔接上次指令，否则强制对齐实测 neutral 起点
        prev_cmd = self._last_cmd_neutral.get(arm)
        if (
            prev_cmd is not None
            and prev_cmd.position_distance(live_neutral) < 0.015
            and prev_cmd.rotation_distance(live_neutral) < 0.06
        ):
            start_neutral = prev_cmd
        else:
            start_neutral = live_neutral

        ccfg = self._config.cartesian_realtime

        # 3. 硬熔断安全校验（彻底杜绝任何坐标错系引起的阶跃飞车！）
        init_jump = start_neutral.position_distance(live_neutral)
        if init_jump > ccfg.max_initial_jump_m:
            return MotionResult(
                False,
                f"安全熔断：首帧指令与实测 neutral 位姿偏差过大 ({init_jump:.4f} m > {ccfg.max_initial_jump_m} m)",
            )

        dist_m = start_neutral.position_distance(target_neutral)
        ang_rad = start_neutral.rotation_distance(target_neutral)
        if dist_m > ccfg.max_command_delta_m:
            return MotionResult(
                False,
                f"安全熔断：单次直线位移过大 ({dist_m * 100:.1f} cm > 上限 {ccfg.max_command_delta_m * 100:.1f} cm)，请分步移动",
            )

        # 4. 顺便刷新另一侧空闲臂的当前位置保持指令，防止耦合 QP 漂移
        for other_arm in self._config.arms:
            if other_arm != arm:
                other_neutral = self._last_cmd_neutral.get(other_arm) or self._state.get_arm_neutral_pose(other_arm)
                if other_neutral is not None:
                    self._publish_neutral_pose(other_arm, other_neutral)

        # 5. 同时满足显式速度设置与单步上限（<4mm），计算插值步数与时长
        dt = 1.0 / ccfg.rate_hz
        if duration_sec is None:
            t_vel = max(
                dist_m / max(1e-4, ccfg.linear_speed_mps),
                ang_rad / max(1e-4, ccfg.angular_speed_rps),
            )
            t_dur = max(ccfg.min_duration_sec, t_vel)
        else:
            t_dur = max(ccfg.min_duration_sec, float(duration_sec))

        steps_by_time = int(math.ceil(t_dur * ccfg.rate_hz))
        steps_by_lin = int(math.ceil(dist_m / max(1e-5, ccfg.max_linear_step_m)))
        steps_by_ang = int(math.ceil(ang_rad / max(1e-5, ccfg.max_angular_step_rad)))
        total_steps = max(1, steps_by_time, steps_by_lin, steps_by_ang)

        prev_sent = start_neutral
        for step in range(1, total_steps + 1):
            ok, reason = self._watchdog.check_runtime_tick()
            if not ok:
                freeze_n = self._state.get_arm_neutral_pose(arm) or prev_sent
                self._publish_neutral_pose(arm, freeze_n)
                freeze_b = self._state.get_arm_flange_pose(arm) or live_base
                return MotionResult(
                    False,
                    f"实时笛卡尔运动已中止: {reason}",
                    fraction=step / float(total_steps),
                    elapsed_sec=time.monotonic() - t0,
                    final_flange_pose=freeze_b,
                    final_tcp_pose=self._kinematics.flange_to_tcp(freeze_b),
                )

            alpha = cosine_ease(step, total_steps)
            interp_n = interpolate_se3(start_neutral, target_neutral, alpha)
            # 逐拍校验单步绝对跳变，严防任何异常数值发出
            if interp_n.position_distance(prev_sent) > 0.02:
                freeze_n = self._state.get_arm_neutral_pose(arm) or prev_sent
                self._publish_neutral_pose(arm, freeze_n)
                return MotionResult(False, "安全熔断：单拍位置跳变超过 2 cm，已立即冻结")

            self._publish_neutral_pose(arm, interp_n)
            prev_sent = interp_n
            time.sleep(dt)

        # 末帧短暂保持，待控制器稳定
        hold_steps = max(1, int(ccfg.settle_hold_sec * ccfg.rate_hz))
        for _ in range(hold_steps):
            if self._watchdog.stop_requested:
                break
            self._publish_neutral_pose(arm, target_neutral)
            time.sleep(dt)

        final_flange = self._state.get_arm_flange_pose(arm) or target_flange_pose
        final_tcp = self._kinematics.flange_to_tcp(final_flange)
        pos_err_mm = final_flange.position_distance(target_flange_pose) * 1000.0
        return MotionResult(
            success=True,
            message=(
                f"[Mode 0] 移动 {dist_m * 100:.2f}cm / {math.degrees(ang_rad):.1f}° "
                f"({total_steps} 步, 耗时 {time.monotonic() - t0:.2f}s, 偏差 {pos_err_mm:.1f}mm)"
            ),
            fraction=1.0,
            elapsed_sec=time.monotonic() - t0,
            final_flange_pose=final_flange,
            final_tcp_pose=final_tcp,
        )

    def set_gripper(self, arm: str, target_rad: float) -> MotionResult:
        return self._send_gripper_cmd(arm, target_rad, self._config)

    def set_lift(self, target_m: float) -> MotionResult:
        return self._send_lift_cmd(target_m, self._config)


class MoveItJointStreamBackend(MotionBackend, _CommonActuatorMixin):
    """后端 B（抓取计划主路径）：MoveIt 笛卡尔/OMPL 规划 + SDK Mode 1 关节流式执行器。

    特点：
    - 调用 ex001-moveit_servo-1 的 /compute_cartesian_path（自带自碰撞 + PlanningScene 货架碰撞检测）；
    - 严格走原厂官方 SDK Mode 1（left/right_arm_joint_controller + lift + gripper）；
    - 按 50 Hz 对规划轨迹做时间参数化重采样并流式下发，每拍核验跟踪误差与碰撞看门狗；
    - 同时暴露 execute_joint_trajectory() 接口，后续 grasp_box_planner 可直接把 OMPL 轨迹交给本类执行。
    """

    name = "moveit_joint_stream"

    def __init__(
        self,
        node: Node,
        config: ExecutorConfig,
        kinematics: TcpKinematics,
        state_cache: RobotStateCache,
        mode_guard: RobotModeGuard,
        watchdog: SafetyWatchdog,
        cb_group: Optional[ReentrantCallbackGroup] = None,
    ):
        super().__init__(node, config, kinematics, state_cache, mode_guard, watchdog)
        self._cb_group = cb_group or ReentrantCallbackGroup()
        self._joint_pubs = {
            arm_name: node.create_publisher(Float64MultiArray, arm_cfg.joint_cmd_topic, 10)
            for arm_name, arm_cfg in config.arms.items()
        }
        self._cart_cli = node.create_client(
            GetCartesianPath, "/compute_cartesian_path", callback_group=self._cb_group
        )
        self._init_aux_publishers(node, config)

    def prepare(self, recover_faults: bool = False) -> Tuple[bool, str]:
        health = self._guard.check_health(wait_telemetry_sec=1.5)
        if health.emergency_stop is True:
            return False, f"物理急停已触发，拒绝启动真机控制！({health.summary})"

        if recover_faults:
            ok, msg = self._guard.recover_arms_if_needed()
            if not ok:
                return False, msg
            g_ok, g_msg = self._guard.recover_grippers_if_needed()
            if not g_ok:
                self._node.get_logger().warning(f"夹爪自动恢复未完全成功（不影响手臂）: {g_msg}")
        elif not health.arms_enabled:
            return False, f"双臂存在未使能/FAULT 关节，请加 --recover 或先恢复故障 ({health.summary})"

        expected = {
            "left_arm_joint_controller",
            "right_arm_joint_controller",
            "lift_absolute_movej_controller",
            "left_gripper_controller",
            "right_gripper_controller",
        }
        ok, msg = self._guard.ensure_sdk_mode(SDK_MODE_JOINT, expected)
        if not ok:
            return False, msg

        for arm in self._config.arms:
            if not self._state.wait_for_arm_data(arm, timeout_sec=2.0):
                return False, f"等待 {arm} 臂关节/末端状态超时"

        return True, f"[Mode 1 MoveIt+关节流式] {msg}"

    def get_current_flange_pose(self, arm: str) -> Optional[Pose3D]:
        return self._state.get_arm_flange_pose(arm)

    def _publish_joints(self, arm: str, q: Sequence[float]) -> None:
        msg = Float64MultiArray()
        msg.data = [float(v) for v in q]
        self._joint_pubs[arm].publish(msg)

    def execute_joint_trajectory(
        self, arm: str, trajectory: JointTrajectory, min_duration_sec: Optional[float] = None
    ) -> MotionResult:
        """将 MoveIt 规划出的 JointTrajectory 按固定周期平滑插值流式下发到关节阻抗控制器。"""
        t0 = time.monotonic()
        self._watchdog.clear_stop()

        arm_cfg = self._config.arms[arm]
        q_live = self._state.get_arm_joints(arm)
        if q_live is None:
            return MotionResult(False, f"未收到 {arm} 臂实时关节状态，拒绝执行轨迹")

        if not trajectory.points:
            return MotionResult(False, "待执行轨迹为空")

        # 1. 按 arm_cfg.joint_names 严格重排关节列顺序，避免 MoveIt 返回顺序与控制器顺序不一致
        try:
            idx_map = [trajectory.joint_names.index(j) for j in arm_cfg.joint_names]
        except ValueError as exc:
            return MotionResult(False, f"轨迹关节名不完整或与 {arm} 臂不匹配: {exc}")

        waypoints_q: List[List[float]] = []
        times_s: List[float] = []
        for pt in trajectory.points:
            q_pt = [float(pt.positions[i]) for i in idx_map]
            lim_ok, lim_msg = self._watchdog.check_joint_limits(q_pt)
            if not lim_ok:
                return MotionResult(False, f"规划轨迹越限被安全拦截: {lim_msg}")
            waypoints_q.append(q_pt)
            t_sec = float(pt.time_from_start.sec) + float(pt.time_from_start.nanosec) * 1e-9
            times_s.append(t_sec)

        # 2. 连续性校验：轨迹起点必须与当前真实关节角平滑衔接，禁止大幅跳变
        start_jump = max(abs(a - b) for a, b in zip(waypoints_q[0], q_live))
        if start_jump > 0.15:
            return MotionResult(
                False, f"轨迹起点与当前关节角跳变过大 ({start_jump:.3f} rad > 0.15 rad)，已安全拦截"
            )

        # 3. 检查并修正时间轴（若 MoveIt 未填充有效时间戳，则按安全最大步长自动生成递增时间轴）
        mcfg = self._config.moveit_joint_stream
        dt = 1.0 / mcfg.rate_hz
        if len(times_s) == 1 or times_s[-1] <= 1e-4:
            synth_t = [0.0]
            for i in range(1, len(waypoints_q)):
                max_dq = max(abs(a - b) for a, b in zip(waypoints_q[i], waypoints_q[i - 1]))
                seg_dt = max(dt, (max_dq / max(1e-4, mcfg.max_joint_step_rad)) * dt)
                synth_t.append(synth_t[-1] + seg_dt)
            times_s = synth_t

        total_duration = times_s[-1]
        if total_duration <= 1e-4:
            self._publish_joints(arm, waypoints_q[-1])
            return MotionResult(True, "[Mode 1] 目标与当前位置重合，无需移动")

        # 若用户显式限定了最低执行时长（由线速度/角速度下界换算），只做减速拉长、绝不加速
        if min_duration_sec is not None and total_duration < float(min_duration_sec):
            scale = float(min_duration_sec) / total_duration
            times_s = [t * scale for t in times_s]
            total_duration = times_s[-1]

        # 4. 50 Hz 逐拍重采样下发 + 实时跟踪误差与碰撞看门狗
        total_ticks = max(1, int(math.ceil(total_duration * mcfg.rate_hz)))
        prev_cmd = list(q_live)
        seg_idx = 0

        for tick in range(1, total_ticks + 1):
            t_query = min(total_duration, tick * dt)
            while seg_idx + 1 < len(times_s) - 1 and times_s[seg_idx + 1] < t_query:
                seg_idx += 1

            t_a, t_b = times_s[seg_idx], times_s[seg_idx + 1]
            if t_b > t_a + 1e-9:
                u = max(0.0, min(1.0, (t_query - t_a) / (t_b - t_a)))
            else:
                u = 1.0

            q_cmd = [
                waypoints_q[seg_idx][j] + u * (waypoints_q[seg_idx + 1][j] - waypoints_q[seg_idx][j])
                for j in range(6)
            ]

            # 单拍最大关节步进硬保护，防止异常稀疏点引发速度尖峰
            step_jump = max(abs(q_cmd[j] - prev_cmd[j]) for j in range(6))
            if step_jump > mcfg.max_joint_step_rad * 2.5:
                q_freeze = self._state.get_arm_joints(arm) or prev_cmd
                self._publish_joints(arm, q_freeze)
                return MotionResult(
                    False,
                    f"单拍关节步进异常 ({step_jump:.4f} rad)，已冻结在当前位姿",
                    fraction=tick / float(total_ticks),
                    elapsed_sec=time.monotonic() - t0,
                )

            q_now = self._state.get_arm_joints(arm)
            ok, reason = self._watchdog.check_runtime_tick(q_cmd=q_cmd, q_actual=q_now)
            if not ok:
                q_freeze = q_now or prev_cmd
                self._publish_joints(arm, q_freeze)
                return MotionResult(
                    False,
                    f"轨迹执行已被安全看门狗中止: {reason}",
                    fraction=tick / float(total_ticks),
                    elapsed_sec=time.monotonic() - t0,
                )

            self._publish_joints(arm, q_cmd)
            prev_cmd = q_cmd
            time.sleep(dt)

        # 5. 末帧短暂保持，等待 MIT 阻抗控制器收尾
        hold_ticks = max(1, int(mcfg.settle_hold_sec * mcfg.rate_hz))
        for _ in range(hold_ticks):
            if self._watchdog.stop_requested:
                break
            self._publish_joints(arm, waypoints_q[-1])
            time.sleep(dt)

        final_flange = self._state.get_arm_flange_pose(arm)
        final_tcp = self._kinematics.flange_to_tcp(final_flange) if final_flange else None
        return MotionResult(
            success=True,
            message=(
                f"[Mode 1] MoveIt 轨迹流式执行完成 "
                f"({len(waypoints_q)} 规划点, {total_ticks} 拍, 耗时 {time.monotonic() - t0:.2f}s)"
            ),
            fraction=1.0,
            elapsed_sec=time.monotonic() - t0,
            final_flange_pose=final_flange,
            final_tcp_pose=final_tcp,
        )

    def move_to_flange_pose(
        self, arm: str, target_flange_pose: Pose3D, duration_sec: Optional[float] = None
    ) -> MotionResult:
        t0 = time.monotonic()
        q_now = self._state.get_arm_joints(arm)
        if q_now is None:
            return MotionResult(False, f"未收到 {arm} 臂实时关节状态，无法规划")

        ok, msg, traj, fraction = _call_cartesian_path_service(
            self._node, self._cart_cli, self._config, self._config.arms[arm], q_now, target_flange_pose
        )
        if not ok or traj is None:
            return MotionResult(False, msg, fraction=fraction, elapsed_sec=time.monotonic() - t0)

        # 按当前设定的笛卡尔线速度/角速度换算最低安全执行时长，防止规划器忽略限速参数
        mcfg = self._config.moveit_joint_stream
        live_flange = self._state.get_arm_flange_pose(arm)
        min_dur = float(duration_sec) if duration_sec is not None else 0.0
        if live_flange is not None:
            dist_m = live_flange.position_distance(target_flange_pose)
            ang_rad = live_flange.rotation_distance(target_flange_pose)
            min_dur = max(
                min_dur,
                dist_m / max(1e-4, mcfg.max_cartesian_speed_mps),
                ang_rad / max(1e-4, mcfg.max_angular_speed_rps),
            )

        return self.execute_joint_trajectory(arm, traj, min_duration_sec=min_dur if min_dur > 0.0 else None)

    def set_gripper(self, arm: str, target_rad: float) -> MotionResult:
        return self._send_gripper_cmd(arm, target_rad, self._config)

    def set_lift(self, target_m: float) -> MotionResult:
        return self._send_lift_cmd(target_m, self._config)
