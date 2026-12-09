"""原厂机器人健康预检、故障恢复与 SDK 控制模式守护模块（RobotModeGuard）。

严格遵循 EX001 实机核查验证过的状态机链路：
1. 只读预检：检查急停状态、供电电压、12 轴双臂与双夹爪 status_word、活动控制器列表；
2. 双臂/升降故障恢复：仅在急停已松开时调用 /application/recover_exception；
3. 双夹爪故障恢复：因夹爪 control_word 未被 safety_controller 认领，通过
   /controller_manager/set_hardware_component_state 执行 inactive -> active 重载触发 auto_enable；
4. 切入官方 SDK 模式：
   - /application/request/task_operation (START=1, TASK_TYPE_SDK=5, need_homing=False)
   - 等待 TaskManager 1Hz 节拍切至 TASK_STATUS_RUNNING (=3)
   - /application/switch_sdk_controller_mode (control_type=0, control_mode=0末端 / 1关节)
   - 二次核对 /controller_manager/list_controllers 确认目标控制器已 active。
"""

from __future__ import annotations

from dataclasses import dataclass, field
import threading
import time
from typing import Dict, List, Optional, Set, Tuple

from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListControllers, SetHardwareComponentState
from lifecycle_msgs.msg import State as LifecycleState
from protocol.msg import BodyPowerSystemStatus
from protocol.srv import (
    GetCurrentTaskInfo,
    RecoverException,
    SwitchSdkControllerMode,
    TaskOperation,
)
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from grasp_box_executor.config import ExecutorConfig


# 原厂 can_motor_base.h 定义的电机状态字
MOTOR_STATE_ERROR = 1
MOTOR_STATE_READY = 2
MOTOR_STATE_ENABLED = 3

# 原厂 protocol/msg 枚举常量
TASK_OPT_START = 1
TASK_OPT_STOP = 2
TASK_TYPE_SDK = 5
TASK_STATUS_RUNNING = 3

SDK_CONTROL_TYPE_UPPER_BODY = 0
SDK_MODE_END_POSE = 0
SDK_MODE_JOINT = 1


@dataclass
class HealthReport:
    """整机硬件与控制器健康快照。"""

    emergency_stop: Optional[bool] = None
    bus_voltage: Optional[float] = None
    arm_status_words: Dict[str, int] = field(default_factory=dict)
    gripper_status_words: Dict[str, int] = field(default_factory=dict)
    active_controllers: Set[str] = field(default_factory=set)
    current_task_type: Optional[int] = None
    current_task_status: Optional[int] = None

    @property
    def arms_enabled(self) -> bool:
        """全部 12 个机械臂关节均处于 OperationEnable (3) 时返回 True。"""
        return len(self.arm_status_words) >= 12 and all(
            v == MOTOR_STATE_ENABLED for v in self.arm_status_words.values()
        )

    @property
    def grippers_enabled(self) -> bool:
        """左右双夹爪均处于 OperationEnable (3) 时返回 True。"""
        return len(self.gripper_status_words) >= 2 and all(
            v == MOTOR_STATE_ENABLED for v in self.gripper_status_words.values()
        )

    @property
    def summary(self) -> str:
        """生成便于终端日志输出的一行状态摘要。"""
        arm_ok = sum(1 for v in self.arm_status_words.values() if v == MOTOR_STATE_ENABLED)
        grip_ok = sum(1 for v in self.gripper_status_words.values() if v == MOTOR_STATE_ENABLED)
        v_str = f"{self.bus_voltage:.1f}V" if self.bus_voltage is not None else "未知"
        return (
            f"急停={self.emergency_stop}, 母线={v_str}, "
            f"双臂使能={arm_ok}/{len(self.arm_status_words)}, "
            f"夹爪使能={grip_ok}/{len(self.gripper_status_words)}, "
            f"任务=(type={self.current_task_type}, status={self.current_task_status})"
        )


class RobotModeGuard:
    """封装 EX001 健康预检、显式清错恢复与 SDK 模式切换。"""

    def __init__(self, node: Node, config: ExecutorConfig, cb_group: Optional[ReentrantCallbackGroup] = None):
        self._node = node
        self._config = config
        self._cb_group = cb_group or ReentrantCallbackGroup()
        self._lock = threading.Lock()

        # 实时状态缓存
        self._status_words: Dict[str, int] = {}
        self._emergency_stop: Optional[bool] = None
        self._bus_voltage: Optional[float] = None

        self._dyn_sub = node.create_subscription(
            DynamicJointState,
            "/dynamic_joint_states_throttle",
            self._on_dynamic_joint_states,
            5,
            callback_group=self._cb_group,
        )
        self._pwr_sub = node.create_subscription(
            BodyPowerSystemStatus,
            "/hal/body/power_system_status",
            self._on_power_status,
            5,
            callback_group=self._cb_group,
        )

        # 原厂 ROS 2 服务客户端
        self._recover_cli = node.create_client(
            RecoverException, "/application/recover_exception", callback_group=self._cb_group
        )
        self._task_cli = node.create_client(
            TaskOperation, "/application/request/task_operation", callback_group=self._cb_group
        )
        self._task_info_cli = node.create_client(
            GetCurrentTaskInfo, "/application/request/get_current_task_info", callback_group=self._cb_group
        )
        self._switch_sdk_cli = node.create_client(
            SwitchSdkControllerMode, "/application/switch_sdk_controller_mode", callback_group=self._cb_group
        )
        self._list_ctrl_cli = node.create_client(
            ListControllers, "/controller_manager/list_controllers", callback_group=self._cb_group
        )
        self._hw_state_cli = node.create_client(
            SetHardwareComponentState,
            "/controller_manager/set_hardware_component_state",
            callback_group=self._cb_group,
        )

    def _on_dynamic_joint_states(self, msg: DynamicJointState) -> None:
        with self._lock:
            for name, iv in zip(msg.joint_names, msg.interface_values):
                for iface_name, val in zip(iv.interface_names, iv.values):
                    if iface_name == "status_word":
                        self._status_words[name] = int(round(val))
                        break

    def _on_power_status(self, msg: BodyPowerSystemStatus) -> None:
        with self._lock:
            self._emergency_stop = bool(msg.switch_status.emergency_stop)
            self._bus_voltage = float(msg.switch_voltage.total_bus)

    def _call_service_sync(self, client, request, timeout_sec: Optional[float] = None):
        """线程安全的同步服务调用封装（需在后台 MultiThreadedExecutor 运行时调用）。"""
        timeout = timeout_sec or self._config.safety.service_timeout_sec
        if not client.wait_for_service(timeout_sec=min(3.0, timeout)):
            raise RuntimeError(f"ROS 2 服务不可用: {client.srv_name}")

        event = threading.Event()
        holder = {}

        def _done(fut):
            holder["future"] = fut
            event.set()

        future = client.call_async(request)
        future.add_done_callback(_done)
        if not event.wait(timeout=timeout):
            raise TimeoutError(f"调用服务超时 ({timeout}s): {client.srv_name}")
        return holder["future"].result()

    def list_active_controllers(self) -> Set[str]:
        """查询当前所有处于 active 状态的 ros2_control 控制器名集合。"""
        resp = self._call_service_sync(self._list_ctrl_cli, ListControllers.Request(), timeout_sec=4.0)
        return {c.name for c in resp.controller if c.state == "active"}

    def get_current_task_info(self) -> Tuple[Optional[int], Optional[int]]:
        """查询 application 当前任务类型与状态。"""
        try:
            resp = self._call_service_sync(
                self._task_info_cli, GetCurrentTaskInfo.Request(), timeout_sec=3.0
            )
            return int(resp.task_info.type), int(resp.task_info.status)
        except Exception:
            return None, None

    def check_health(self, wait_telemetry_sec: float = 1.5) -> HealthReport:
        """采集当前硬件使能、供电急停与控制器健康报告（纯只读）。"""
        deadline = time.monotonic() + wait_telemetry_sec
        while time.monotonic() < deadline:
            with self._lock:
                if len(self._status_words) >= 14:
                    break
            time.sleep(0.05)

        with self._lock:
            sw_copy = dict(self._status_words)
            estop = self._emergency_stop
            bus_v = self._bus_voltage

        arm_names = set()
        grip_names = set()
        for arm_cfg in self._config.arms.values():
            arm_names.update(arm_cfg.joint_names)
            grip_names.add(arm_cfg.gripper_joint_name)

        active_ctrls: Set[str] = set()
        try:
            active_ctrls = self.list_active_controllers()
        except Exception:
            pass

        task_type, task_status = self.get_current_task_info()

        return HealthReport(
            emergency_stop=estop,
            bus_voltage=bus_v,
            arm_status_words={k: sw_copy[k] for k in sorted(arm_names) if k in sw_copy},
            gripper_status_words={k: sw_copy[k] for k in sorted(grip_names) if k in sw_copy},
            active_controllers=active_ctrls,
            current_task_type=task_type,
            current_task_status=task_status,
        )

    def recover_arms_if_needed(self) -> Tuple[bool, str]:
        """若双臂存在 FAULT / 未使能状态，显式调用 /application/recover_exception 清错使能。"""
        report = self.check_health(wait_telemetry_sec=1.0)
        if report.emergency_stop is True:
            return False, "检测到物理急停已触发（emergency_stop=True），禁止自动清错！"
        if report.arms_enabled:
            return True, "双臂 12 轴已全部处于 OperationEnable (3.0)，无需恢复"

        self._node.get_logger().info("检测到双臂未完全使能，正在调用 /application/recover_exception ...")
        resp = self._call_service_sync(self._recover_cli, RecoverException.Request(), timeout_sec=12.0)
        if not resp.res:
            return False, f"/application/recover_exception 失败 (error_code={resp.error_code})"

        # 等待状态字刷新到 3
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            report = self.check_health(wait_telemetry_sec=0.2)
            if report.arms_enabled:
                return True, "双臂 12 轴已恢复并使能 (OperationEnable)"
            time.sleep(0.15)
        return False, f"恢复调用返回成功但双臂仍未全部使能: {report.arm_status_words}"

    def recover_grippers_if_needed(self) -> Tuple[bool, str]:
        """若双夹爪锁存 FAULT (1.0)，重载其硬件组件生命周期 (inactive -> active) 触发 auto_enable。"""
        report = self.check_health(wait_telemetry_sec=0.8)
        if report.emergency_stop is True:
            return False, "急停已触发，拒绝重载夹爪硬件组件"
        if report.grippers_enabled:
            return True, "双夹爪已全部使能 (OperationEnable)"

        target_hw = [cfg.gripper_hw_name for cfg in self._config.arms.values()]
        self._node.get_logger().info(f"正在重载夹爪硬件组件以清除 FAULT: {target_hw}")

        for hw_name in target_hw:
            req_off = SetHardwareComponentState.Request()
            req_off.name = hw_name
            req_off.target_state = LifecycleState(
                id=LifecycleState.PRIMARY_STATE_INACTIVE, label="inactive"
            )
            resp_off = self._call_service_sync(self._hw_state_cli, req_off, timeout_sec=5.0)
            if not resp_off.ok:
                return False, f"夹爪 {hw_name} 切 inactive 失败"

        time.sleep(0.4)

        for hw_name in target_hw:
            req_on = SetHardwareComponentState.Request()
            req_on.name = hw_name
            req_on.target_state = LifecycleState(
                id=LifecycleState.PRIMARY_STATE_ACTIVE, label="active"
            )
            resp_on = self._call_service_sync(self._hw_state_cli, req_on, timeout_sec=5.0)
            if not resp_on.ok:
                return False, f"夹爪 {hw_name} 切 active 失败"

        deadline = time.monotonic() + 2.5
        while time.monotonic() < deadline:
            report = self.check_health(wait_telemetry_sec=0.2)
            if report.grippers_enabled:
                return True, "双夹爪已重载并使能 (OperationEnable)"
            time.sleep(0.15)
        return False, f"夹爪重载后仍未完全使能: {report.gripper_status_words}"

    def ensure_sdk_mode(self, control_mode: int, expected_controllers: Set[str]) -> Tuple[bool, str]:
        """确保整机进入 TASK_TYPE_SDK 运行态并切换到指定上半身 SDK 控制模式。

        参数:
            control_mode: 0 = SDK_END_POSE_CONTROLLER_MODE (dual_arm_cartesian_controller)
                          1 = SDK_JOINT_CONTROLLER_MODE    (left/right_arm_joint_controller)
            expected_controllers: 切换后期望处于 active 状态的控制器集合
        """
        task_type, task_status = self.get_current_task_info()
        if not (task_type == TASK_TYPE_SDK and task_status == TASK_STATUS_RUNNING):
            self._node.get_logger().info("正在启动原厂 TASK_TYPE_SDK（need_homing=False）...")
            treq = TaskOperation.Request()
            treq.operation_type = TASK_OPT_START
            treq.task_type = TASK_TYPE_SDK
            treq.task_operation_request.need_homing = False
            treq.is_from_remote = False
            tresp = self._call_service_sync(self._task_cli, treq, timeout_sec=8.0)
            if not tresp.res:
                return False, f"启动 TASK_TYPE_SDK 被拒绝 (error_code={tresp.error_code})，请确认整机处于 IDLE"

            # TaskManager 以 1Hz 节拍将任务从 INITED 切到 RUNNING，轮询等待其就绪
            deadline = time.monotonic() + max(2.5, self._config.safety.sdk_task_start_wait_sec + 1.0)
            while time.monotonic() < deadline:
                tt, ts = self.get_current_task_info()
                if tt == TASK_TYPE_SDK and ts == TASK_STATUS_RUNNING:
                    break
                time.sleep(0.2)

        # 调用应用层模式切换服务（带一次重试以容忍 1Hz 边界时序）
        last_err = ""
        for attempt in range(3):
            sreq = SwitchSdkControllerMode.Request()
            sreq.control_type = SDK_CONTROL_TYPE_UPPER_BODY
            sreq.control_mode = int(control_mode)
            sresp = self._call_service_sync(self._switch_sdk_cli, sreq, timeout_sec=8.0)
            if sresp.res:
                break
            last_err = sresp.error_reason
            if "not running" in last_err.lower() and attempt < 2:
                time.sleep(0.8)
                continue
            return False, f"/application/switch_sdk_controller_mode 失败: {last_err}"
        else:
            return False, f"切换 SDK 控制模式多次重试失败: {last_err}"

        # 二次核实底层 ros2_control 控制器激活状态
        time.sleep(0.4)
        active = self.list_active_controllers()
        missing = expected_controllers - active
        if missing:
            return False, f"SDK 模式返回成功，但缺少活动控制器: {sorted(missing)}"

        return True, f"已切入 SDK control_mode={control_mode}，活动控制器就绪: {sorted(expected_controllers)}"

    def stop_sdk_mode(self) -> Tuple[bool, str]:
        """主动退出 TASK_TYPE_SDK，使整机安全切回 IDLE 模式。"""
        try:
            treq = TaskOperation.Request()
            treq.operation_type = TASK_OPT_STOP
            treq.task_type = TASK_TYPE_SDK
            treq.is_from_remote = False
            tresp = self._call_service_sync(self._task_cli, treq, timeout_sec=5.0)
            if tresp.res:
                return True, "已主动停止 TASK_TYPE_SDK 并切回 IDLE"
            return False, f"停止 SDK 任务返回失败 (error_code={tresp.error_code})"
        except Exception as exc:
            return False, f"停止 SDK 任务异常: {exc}"
