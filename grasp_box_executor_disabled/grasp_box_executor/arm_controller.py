"""EX001 末端 TCP 统一控制门面（EndEffectorController）。

本类是整个 grasp_box_executor 模块对上层（键盘调试工具、后续 grasp_box_orchestrator 等）
暴露的唯一主入口，负责：
1. 托管 ROS 2 节点与后台多线程执行器（MultiThreadedExecutor）；
2. 根据 backend 参数实例化对应后端（dry_run / cartesian_realtime / moveit_joint_stream）；
3. 统一完成 TCP 软围栏校验、TCP ↔ 法兰（link6）正逆换算与 RViz2 目标位姿可视化；
4. 屏蔽底层话题/服务差异，对外提供简洁、可复用的高层控制 API。
"""

from __future__ import annotations

import math
import threading
from typing import Dict, List, Optional, Tuple

from geometry_msgs.msg import Point
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import Marker, MarkerArray

from grasp_box_executor.backends import (
    CartesianRealtimeBackend,
    DryRunBackend,
    MotionBackend,
    MotionResult,
    MoveItJointStreamBackend,
    RobotStateCache,
)
from grasp_box_executor.config import ExecutorConfig, load_executor_config
from grasp_box_executor.mode_guard import HealthReport, RobotModeGuard
from grasp_box_executor.safety_watchdog import SafetyWatchdog
from grasp_box_executor.tcp_kinematics import Pose3D, TcpKinematics


VALID_BACKENDS = ("dry_run", "cartesian_realtime", "moveit_joint_stream")


class EndEffectorController:
    """统一的 EX001 末端 TCP 笛卡尔控制、夹爪与升降控制客户端。"""

    def __init__(
        self,
        backend: str = "dry_run",
        config_path: Optional[str] = None,
        node: Optional[Node] = None,
        check_moveit_in_dry_run: bool = False,
        node_name: str = "grasp_box_executor",
    ):
        if backend not in VALID_BACKENDS:
            raise ValueError(f"不支持的后端 '{backend}'，合法值: {VALID_BACKENDS}")

        self.backend_name = backend
        self.config: ExecutorConfig = load_executor_config(config_path)
        self.kinematics = TcpKinematics(self.config.tcp_offset)

        # 支持外部注入已有 ROS 2 Node，也可独立创建并启动后台 spin 线程
        self._owns_rclpy = False
        self._owns_node = False
        self._executor: Optional[MultiThreadedExecutor] = None
        self._spin_thread: Optional[threading.Thread] = None
        self._spin_stop_event = threading.Event()

        if node is not None:
            self.node = node
        else:
            if not rclpy.ok():
                rclpy.init()
                self._owns_rclpy = True
            self.node = rclpy.create_node(node_name)
            self._owns_node = True
            self._executor = MultiThreadedExecutor(num_threads=4)
            self._executor.add_node(self.node)
            self._spin_thread = threading.Thread(target=self._spin_loop, daemon=True)
            self._spin_thread.start()

        self._cb_group = ReentrantCallbackGroup()
        self.state_cache = RobotStateCache(self.node, self.config, cb_group=self._cb_group)
        self.mode_guard = RobotModeGuard(self.node, self.config, cb_group=self._cb_group)
        self.watchdog = SafetyWatchdog(self.node, self.config, cb_group=self._cb_group)

        self._marker_pub = self.node.create_publisher(
            MarkerArray, self.config.safety.debug_marker_topic, 10
        )
        # 缓存各臂锁定的目标 TCP 位姿，连续增量点动时在其上累加，避免阻抗重力下垂导致朝向漂移
        self._target_tcp: Dict[str, Pose3D] = {}

        # 根据策略名称创建具体执行后端
        if backend == "dry_run":
            self._backend: MotionBackend = DryRunBackend(
                self.node,
                self.config,
                self.kinematics,
                self.state_cache,
                self.mode_guard,
                self.watchdog,
                check_moveit=check_moveit_in_dry_run,
                cb_group=self._cb_group,
            )
        elif backend == "cartesian_realtime":
            self._backend = CartesianRealtimeBackend(
                self.node,
                self.config,
                self.kinematics,
                self.state_cache,
                self.mode_guard,
                self.watchdog,
            )
        else:
            self._backend = MoveItJointStreamBackend(
                self.node,
                self.config,
                self.kinematics,
                self.state_cache,
                self.mode_guard,
                self.watchdog,
                cb_group=self._cb_group,
            )

    # ------------------------------------------------------------------
    # 生命周期与状态查询
    # ------------------------------------------------------------------

    def check_health(self) -> HealthReport:
        """只读采集当前硬件与控制器健康快照。"""
        return self.mode_guard.check_health()

    def prepare(self, recover_faults: bool = False) -> Tuple[bool, str]:
        """准备控制器并切换至所选后端所需的运行模式。"""
        ok, msg = self._backend.prepare(recover_faults=recover_faults)
        if ok:
            # 准备就绪后立即在 RViz2 刷新当前双臂 TCP/法兰标记
            for arm in self.config.arms:
                flange = self.get_flange_pose(arm)
                if flange is not None:
                    self._publish_debug_markers(arm, flange, self.kinematics.flange_to_tcp(flange))
        return ok, msg

    def get_flange_pose(self, arm: str) -> Optional[Pose3D]:
        """获取指定机械臂当前在 base_link 下的法兰（link6）位姿。"""
        return self._backend.get_current_flange_pose(arm)

    def get_neutral_flange_pose(self, arm: str) -> Optional[Pose3D]:
        """获取指定机械臂当前在 {left,right}_arm_neutral 坐标系下的法兰位姿（诊断用）。"""
        return self.state_cache.get_arm_neutral_pose(arm)

    def set_speed(
        self,
        linear_speed_mps: Optional[float] = None,
        angular_speed_rps: Optional[float] = None,
        moveit_vel_scale: Optional[float] = None,
    ) -> Dict[str, float]:
        """统一配置并安全钳位 Mode 0（实时笛卡尔）与 Mode 1（MoveIt+关节流式）的运动速度上限。

        安全硬区间：
        - 线速度: [0.005, 0.15] m/s（0.5 cm/s ~ 15.0 cm/s）
        - 角速度: [0.05, 0.80] rad/s（~2.9°/s ~ ~45.8°/s）
        - MoveIt 速度/加速度比例: [0.02, 0.30]（2% ~ 30%）
        """
        if linear_speed_mps is not None:
            v = max(0.005, min(0.15, float(linear_speed_mps)))
            self.config.cartesian_realtime.linear_speed_mps = v
            self.config.moveit_joint_stream.max_cartesian_speed_mps = v

        if angular_speed_rps is not None:
            w = max(0.05, min(0.80, float(angular_speed_rps)))
            self.config.cartesian_realtime.angular_speed_rps = w
            self.config.moveit_joint_stream.max_angular_speed_rps = w

        if moveit_vel_scale is not None:
            s = max(0.02, min(0.30, float(moveit_vel_scale)))
            self.config.moveit_joint_stream.max_velocity_scaling = s
            self.config.moveit_joint_stream.max_acceleration_scaling = s

        return self.get_speed_info()

    def get_speed_info(self) -> Dict[str, float]:
        """返回当前生效的线速度、角速度与 MoveIt 速度比例。"""
        v = self.config.cartesian_realtime.linear_speed_mps
        w = self.config.cartesian_realtime.angular_speed_rps
        s = self.config.moveit_joint_stream.max_velocity_scaling
        return {
            "linear_speed_mps": v,
            "linear_speed_cmps": v * 100.0,
            "angular_speed_rps": w,
            "angular_speed_degps": math.degrees(w),
            "moveit_vel_scale": s,
        }

    def format_speed_summary(self) -> str:
        """格式化输出当前生效速度说明（中文，含 cm/s 与 °/s）。"""
        info = self.get_speed_info()
        return (
            f"线速度 {info['linear_speed_cmps']:.1f} cm/s | "
            f"角速度 {info['angular_speed_degps']:.1f}°/s | "
            f"MoveIt比例 {info['moveit_vel_scale'] * 100:.0f}%"
        )

    def get_tcp_pose(self, arm: str) -> Optional[Pose3D]:
        """获取指定机械臂当前在 base_link 下的夹爪指尖 TCP 位姿。"""
        flange = self.get_flange_pose(arm)
        if flange is None:
            return None
        return self.kinematics.flange_to_tcp(flange)

    def get_joint_positions(self, arm: str) -> Optional[List[float]]:
        """获取指定机械臂当前 6 个关节角（rad）。"""
        return self.state_cache.get_arm_joints(arm)

    def get_gripper_position(self, arm: str) -> Optional[float]:
        """获取指定侧夹爪当前电机位置（rad）。"""
        return self.state_cache.get_gripper_pos(arm)

    def get_lift_position(self) -> Optional[float]:
        """获取当前升降腰绝对高度（m）。"""
        return self.state_cache.get_lift_pos()

    # ------------------------------------------------------------------
    # 核心控制 API（全部以 TCP 位姿为语义，内部自动换算至 link6 法兰）
    # ------------------------------------------------------------------

    def move_tcp_pose(
        self,
        arm: str,
        target_tcp_pose: Pose3D,
        duration_sec: Optional[float] = None,
    ) -> MotionResult:
        """驱动指定机械臂的夹爪指尖 TCP 移动至 base_link 下的绝对三维位姿。"""
        if arm not in self.config.arms:
            return MotionResult(False, f"非法机械臂名: {arm}，应为 left 或 right")

        # 1. 工作空间软围栏检查
        in_bounds, bound_msg = self.watchdog.check_tcp_bounds(arm, target_tcp_pose)
        if not in_bounds:
            return MotionResult(False, f"目标 TCP 被软围栏拦截: {bound_msg}")

        # 2. TCP 目标 -> 末端法兰（link6）目标换算
        target_flange = self.kinematics.tcp_to_flange(target_tcp_pose)

        # 3. 推送 RViz2 目标可视化标记（方便在真机动作前/中对照确认方向）
        self._publish_debug_markers(arm, target_flange, target_tcp_pose)

        # 4. 委托具体后端执行；仅在执行成功时更新锁定目标 TCP
        res = self._backend.move_to_flange_pose(arm, target_flange, duration_sec=duration_sec)
        if res.success:
            self._target_tcp[arm] = target_tcp_pose
        return res

    def move_tcp_delta(
        self,
        arm: str,
        dxyz: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        drpy: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        frame: str = "base_link",
        duration_sec: Optional[float] = None,
    ) -> MotionResult:
        """对指定机械臂的夹爪指尖 TCP 施加增量平移与增量旋转。

        参数:
            arm: "left" 或 "right"
            dxyz: 增量位移 (dx, dy, dz)，单位：米
            drpy: 增量欧拉角 (droll, dpitch, dyaw)，单位：弧度
            frame: "base_link"（机身坐标系，旋转仍以指尖 TCP 为中心）或 "tcp"（夹爪自身坐标系）
            duration_sec: 可选运动时长（秒），不填时按速度与单步限幅自动计算
        """
        live_tcp = self.get_tcp_pose(arm)
        if live_tcp is None:
            return MotionResult(False, f"无法获取 {arm} 臂当前 TCP 位姿，请确认状态话题在线")

        # 优先在锁定目标上叠加增量，防止阻抗静态下垂被逐次吃进目标朝向；
        # 仅在首次或与实测偏差过大（外部移位）时重新对齐实测位姿
        cached = self._target_tcp.get(arm)
        if (
            cached is not None
            and cached.position_distance(live_tcp) < 0.05
            and cached.rotation_distance(live_tcp) < 0.35
        ):
            base_tcp = cached
        else:
            base_tcp = live_tcp

        if frame == "base_link":
            target_tcp = self.kinematics.apply_delta_base(base_tcp, dxyz=dxyz, drpy=drpy)
        elif frame == "tcp":
            target_tcp = self.kinematics.apply_delta_tcp(base_tcp, dxyz=dxyz, drpy=drpy)
        else:
            return MotionResult(False, f"不支持的参考系 '{frame}'，仅支持 'base_link' 或 'tcp'")

        return self.move_tcp_pose(arm, target_tcp, duration_sec=duration_sec)

    def move_joint_trajectory(self, arm: str, trajectory: JointTrajectory) -> MotionResult:
        """直接执行外部规划好的关节轨迹（为后续 grasp_box_planner 的 OMPL/笛卡尔轨迹预留）。"""
        self._target_tcp.pop(arm, None)
        return self._backend.execute_joint_trajectory(arm, trajectory)

    def set_gripper(self, arm: str, target_rad: float) -> MotionResult:
        """设置夹爪目标电机位置（rad，限位 [0.0, 1.53]）。"""
        return self._backend.set_gripper(arm, target_rad)

    def set_lift(self, target_m: float) -> MotionResult:
        """设置升降腰目标绝对高度（m，限位 [0.0, 0.78]）。"""
        self._target_tcp.clear()
        return self._backend.set_lift(target_m)

    def stop(self) -> None:
        """立即触发软急停/冻结。"""
        self._target_tcp.clear()
        self._backend.stop()

    def _spin_loop(self) -> None:
        """后台安全自旋循环（通过 spin_once 响应退出信号，避免退出时销毁节点竞态段错误）。"""
        while not self._spin_stop_event.is_set() and rclpy.ok():
            try:
                self._executor.spin_once(timeout_sec=0.05)
            except Exception:
                break

    def shutdown(self, exit_sdk_mode: bool = False) -> Tuple[bool, str]:
        """安全停止后端并按严格顺序释放后台线程与 ROS 2 节点，防止退出段错误。"""
        ok, msg = self._backend.shutdown(exit_sdk_mode=exit_sdk_mode)
        self._spin_stop_event.set()
        if self._spin_thread is not None and self._spin_thread.is_alive():
            self._spin_thread.join(timeout=2.0)
        if self._executor is not None:
            try:
                self._executor.remove_node(self.node)
            except Exception:
                pass
            self._executor.shutdown(timeout_sec=1.0)
        if self._owns_node:
            self.node.destroy_node()
        if self._owns_rclpy and rclpy.ok():
            rclpy.shutdown()
        return ok, msg

    # ------------------------------------------------------------------
    # RViz2 调试可视化：绘制 TCP 三色坐标轴 + 法兰点 + 法兰到 TCP 连线
    # ------------------------------------------------------------------

    def _publish_debug_markers(self, arm: str, flange_pose: Pose3D, tcp_pose: Pose3D) -> None:
        arr = MarkerArray()
        stamp = self.node.get_clock().now().to_msg()
        frame = self.config.base_frame_id
        ns = f"grasp_box_{arm}"

        # 1. TCP 目标三色坐标轴（红=X 进槽前向, 绿=Y, 蓝=Z）
        mat_tcp = tcp_pose.to_matrix()
        origin = mat_tcp[:3, 3]
        axis_len = 0.08
        colors = [
            ColorRGBA(r=1.0, g=0.15, b=0.15, a=1.0),
            ColorRGBA(r=0.15, g=1.0, b=0.15, a=1.0),
            ColorRGBA(r=0.2, g=0.45, b=1.0, a=1.0),
        ]
        for idx in range(3):
            tip = origin + mat_tcp[:3, idx] * axis_len
            m = Marker()
            m.header.frame_id = frame
            m.header.stamp = stamp
            m.ns = ns
            m.id = idx
            m.type = Marker.ARROW
            m.action = Marker.ADD
            m.points = [
                Point(x=float(origin[0]), y=float(origin[1]), z=float(origin[2])),
                Point(x=float(tip[0]), y=float(tip[1]), z=float(tip[2])),
            ]
            m.scale.x = 0.006
            m.scale.y = 0.012
            m.scale.z = 0.018
            m.color = colors[idx]
            arr.markers.append(m)

        # 2. 法兰 link6 -> 指尖 TCP 的黄色连线（直观展示 gripper_tcp.yaml 21.5cm 偏置）
        line = Marker()
        line.header.frame_id = frame
        line.header.stamp = stamp
        line.ns = ns
        line.id = 10
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.points = [
            Point(x=flange_pose.x, y=flange_pose.y, z=flange_pose.z),
            Point(x=tcp_pose.x, y=tcp_pose.y, z=tcp_pose.z),
        ]
        line.scale.x = 0.005
        line.color = ColorRGBA(r=1.0, g=0.85, b=0.1, a=0.95)
        arr.markers.append(line)

        self._marker_pub.publish(arr)
