"""执行层参数配置与原厂标定文件加载模块。

负责：
1. 读取本功能包的 YAML 参数文件（executor_params.yaml）；
2. 自动从原厂只读标定文件（/opt/xr/config/calibration/gripper_tcp.yaml）读取夹爪 TCP 偏置，
   避免在代码中硬编码与实机漂移。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple
import yaml


@dataclass(frozen=True)
class ArmTopicsConfig:
    """单侧机械臂与夹爪的话题、MoveIt 规划组及硬件组件配置。"""

    arm_name: str
    moveit_group: str
    flange_link: str
    joint_names: Tuple[str, ...]
    joint_states_topic: str
    end_pose_topic: str
    neutral_end_pose_topic: str
    neutral_frame_id: str
    joint_cmd_topic: str
    pose_cmd_topic: str
    gripper_joint_name: str
    gripper_hw_name: str
    gripper_states_topic: str
    gripper_cmd_topic: str


@dataclass(frozen=True)
class LiftConfig:
    """升降腰配置。"""

    joint_name: str = "lift_joint"
    states_topic: str = "/lift/joint_states"
    cmd_topic: str = "/lift_position_controller/commands"
    min_m: float = 0.0
    max_m: float = 0.78


@dataclass(frozen=True)
class TcpOffsetConfig:
    """夹爪指尖中心（TCP）相对末端法兰（*_arm_link6）的刚体偏置。"""

    x: float = 0.215
    y: float = 0.0
    z: float = -0.01
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    source: str = "default"


@dataclass(frozen=True)
class WorkspaceBounds:
    """TCP 在 base_link 坐标系下的三维工作空间软围栏（单位：米）。"""

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    def contains(self, x: float, y: float, z: float) -> Tuple[bool, str]:
        """校验给定坐标是否位于安全软围栏内。"""
        if not (self.x_min <= x <= self.x_max):
            return False, f"x={x:.4f} 超出安全围栏 [{self.x_min}, {self.x_max}]"
        if not (self.y_min <= y <= self.y_max):
            return False, f"y={y:.4f} 超出安全围栏 [{self.y_min}, {self.y_max}]"
        if not (self.z_min <= z <= self.z_max):
            return False, f"z={z:.4f} 超出安全围栏 [{self.z_min}, {self.z_max}]"
        return True, ""


@dataclass
class CartesianRealtimeConfig:
    """Mode 0 实时末端笛卡尔后端参数（支持运行期调节速度）。"""

    rate_hz: float = 50.0
    max_linear_step_m: float = 0.004
    max_angular_step_rad: float = 0.015
    linear_speed_mps: float = 0.03
    angular_speed_rps: float = 0.26
    min_duration_sec: float = 0.35
    settle_hold_sec: float = 0.15
    max_initial_jump_m: float = 0.03
    max_command_delta_m: float = 0.15


@dataclass
class MoveItJointStreamConfig:
    """Mode 1 MoveIt 规划 + 关节流式执行后端参数（支持运行期调节速度）。"""

    rate_hz: float = 50.0
    max_step_m: float = 0.005
    jump_threshold: float = 0.0
    avoid_collisions: bool = True
    min_fraction: float = 0.98
    max_velocity_scaling: float = 0.08
    max_acceleration_scaling: float = 0.08
    max_cartesian_speed_mps: float = 0.03
    max_angular_speed_rps: float = 0.26
    max_joint_step_rad: float = 0.03
    settle_hold_sec: float = 0.20


@dataclass(frozen=True)
class SafetyConfig:
    """安全看门狗与模式守护参数。"""

    max_tracking_error_rad: float = 0.25
    enable_collision_watchdog: bool = True
    collision_status_topic: str = "/arm/collision_status"
    collision_distance_topic: str = "/arm/collision_distance"
    sdk_task_start_wait_sec: float = 1.8
    service_timeout_sec: float = 8.0
    debug_marker_topic: str = "/grasp_box/executor/debug_markers"


@dataclass
class ExecutorConfig:
    """grasp_box_executor 完整运行配置。"""

    base_frame_id: str
    arms: Dict[str, ArmTopicsConfig]
    lift: LiftConfig
    tcp_offset: TcpOffsetConfig
    joint_lower: Tuple[float, ...]
    joint_upper: Tuple[float, ...]
    gripper_lower: float
    gripper_upper: float
    workspace_bounds: Dict[str, WorkspaceBounds]
    cartesian_realtime: CartesianRealtimeConfig = field(default_factory=CartesianRealtimeConfig)
    moveit_joint_stream: MoveItJointStreamConfig = field(default_factory=MoveItJointStreamConfig)
    safety: SafetyConfig = field(default_factory=SafetyConfig)


def _resolve_default_config_path() -> Path:
    """定位默认配置文件路径（优先从 ament share 目录查找，其次回退到源码相对路径）。"""
    try:
        from ament_index_python.packages import get_package_share_directory

        share_cfg = Path(get_package_share_directory("grasp_box_executor")) / "config" / "executor_params.yaml"
        if share_cfg.is_file():
            return share_cfg
    except Exception:
        pass

    local_cfg = Path(__file__).resolve().parent.parent / "config" / "executor_params.yaml"
    if local_cfg.is_file():
        return local_cfg
    raise FileNotFoundError("未找到 executor_params.yaml，请确认包已安装或显式传入 --config 路径")


def load_tcp_offset(calibration_file: str, default_dict: dict) -> TcpOffsetConfig:
    """优先从原厂标定文件加载夹爪 TCP 偏置，文件不可读时安全回退至配置默认值。"""
    roll = float(default_dict.get("roll", 0.0))
    pitch = float(default_dict.get("pitch", 0.0))
    yaw = float(default_dict.get("yaw", 0.0))

    calib_path = Path(calibration_file)
    if calib_path.is_file():
        try:
            with calib_path.open("r", encoding="utf-8") as f:
                raw = yaml.safe_load(f) or {}
            tcp = raw.get("tcp_offset", {})
            if all(k in tcp for k in ("x", "y", "z")):
                return TcpOffsetConfig(
                    x=float(tcp["x"]),
                    y=float(tcp["y"]),
                    z=float(tcp["z"]),
                    roll=roll,
                    pitch=pitch,
                    yaw=yaw,
                    source=str(calib_path),
                )
        except Exception:
            # 标定文件解析异常时降级使用默认值，不阻断离线测试
            pass

    return TcpOffsetConfig(
        x=float(default_dict.get("x", 0.215)),
        y=float(default_dict.get("y", 0.0)),
        z=float(default_dict.get("z", -0.01)),
        roll=roll,
        pitch=pitch,
        yaw=yaw,
        source="executor_params.yaml(default)",
    )


def load_executor_config(config_path: Optional[str] = None) -> ExecutorConfig:
    """从 YAML 文件加载完整的执行层配置。"""
    path = Path(config_path) if config_path else _resolve_default_config_path()
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    arms: Dict[str, ArmTopicsConfig] = {}
    for arm_name, cfg in data["arms"].items():
        arms[arm_name] = ArmTopicsConfig(
            arm_name=arm_name,
            moveit_group=cfg["moveit_group"],
            flange_link=cfg["flange_link"],
            joint_names=tuple(cfg["joint_names"]),
            joint_states_topic=cfg["joint_states_topic"],
            end_pose_topic=cfg["end_pose_topic"],
            neutral_end_pose_topic=cfg.get("neutral_end_pose_topic", f"/{arm_name}_arm/end_pose"),
            neutral_frame_id=cfg.get("neutral_frame_id", f"{arm_name}_arm_neutral"),
            joint_cmd_topic=cfg["joint_cmd_topic"],
            pose_cmd_topic=cfg["pose_cmd_topic"],
            gripper_joint_name=cfg["gripper_joint_name"],
            gripper_hw_name=cfg["gripper_hw_name"],
            gripper_states_topic=cfg["gripper_states_topic"],
            gripper_cmd_topic=cfg["gripper_cmd_topic"],
        )

    lift_raw = data.get("lift", {})
    lift = LiftConfig(
        joint_name=lift_raw.get("joint_name", "lift_joint"),
        states_topic=lift_raw.get("states_topic", "/lift/joint_states"),
        cmd_topic=lift_raw.get("cmd_topic", "/lift_position_controller/commands"),
        min_m=float(lift_raw.get("min_m", 0.0)),
        max_m=float(lift_raw.get("max_m", 0.78)),
    )

    tcp_offset = load_tcp_offset(
        data.get("tcp_calibration_file", "/opt/xr/config/calibration/gripper_tcp.yaml"),
        data.get("default_tcp_offset", {}),
    )

    jlim = data["joint_limits"]
    glim = data["gripper_limits"]
    bounds: Dict[str, WorkspaceBounds] = {}
    for arm_name, b in data["workspace_bounds"].items():
        bounds[arm_name] = WorkspaceBounds(
            x_min=float(b["x_min"]),
            x_max=float(b["x_max"]),
            y_min=float(b["y_min"]),
            y_max=float(b["y_max"]),
            z_min=float(b["z_min"]),
            z_max=float(b["z_max"]),
        )

    cart_raw = data.get("cartesian_realtime", {})
    cart_cfg = CartesianRealtimeConfig(
        rate_hz=float(cart_raw.get("rate_hz", 50.0)),
        max_linear_step_m=float(cart_raw.get("max_linear_step_m", 0.004)),
        max_angular_step_rad=float(cart_raw.get("max_angular_step_rad", 0.015)),
        linear_speed_mps=float(cart_raw.get("linear_speed_mps", 0.03)),
        angular_speed_rps=float(cart_raw.get("angular_speed_rps", 0.26)),
        min_duration_sec=float(cart_raw.get("min_duration_sec", 0.35)),
        settle_hold_sec=float(cart_raw.get("settle_hold_sec", 0.15)),
        max_initial_jump_m=float(cart_raw.get("max_initial_jump_m", 0.03)),
        max_command_delta_m=float(cart_raw.get("max_command_delta_m", 0.15)),
    )

    moveit_raw = data.get("moveit_joint_stream", {})
    vel_scale = float(moveit_raw.get("max_velocity_scaling", 0.08))
    acc_scale = float(moveit_raw.get("max_acceleration_scaling", 0.08))
    # 安全防呆：MoveIt 中 scaling <= 0 会静默回退为 1.0 全速，这里强制合法区间保护
    if not (0.0 < vel_scale <= 1.0):
        raise ValueError(f"max_velocity_scaling 必须在 (0, 1] 内，当前值: {vel_scale}")
    if not (0.0 < acc_scale <= 1.0):
        raise ValueError(f"max_acceleration_scaling 必须在 (0, 1] 内，当前值: {acc_scale}")

    moveit_cfg = MoveItJointStreamConfig(
        rate_hz=float(moveit_raw.get("rate_hz", 50.0)),
        max_step_m=float(moveit_raw.get("max_step_m", 0.005)),
        jump_threshold=float(moveit_raw.get("jump_threshold", 0.0)),
        avoid_collisions=bool(moveit_raw.get("avoid_collisions", True)),
        min_fraction=float(moveit_raw.get("min_fraction", 0.98)),
        max_velocity_scaling=vel_scale,
        max_acceleration_scaling=acc_scale,
        max_cartesian_speed_mps=float(moveit_raw.get("max_cartesian_speed_mps", 0.03)),
        max_angular_speed_rps=float(moveit_raw.get("max_angular_speed_rps", 0.26)),
        max_joint_step_rad=float(moveit_raw.get("max_joint_step_rad", 0.03)),
        settle_hold_sec=float(moveit_raw.get("settle_hold_sec", 0.20)),
    )

    safety_raw = data.get("safety", {})
    safety_cfg = SafetyConfig(
        max_tracking_error_rad=float(safety_raw.get("max_tracking_error_rad", 0.25)),
        enable_collision_watchdog=bool(safety_raw.get("enable_collision_watchdog", True)),
        collision_status_topic=safety_raw.get("collision_status_topic", "/arm/collision_status"),
        collision_distance_topic=safety_raw.get("collision_distance_topic", "/arm/collision_distance"),
        sdk_task_start_wait_sec=float(safety_raw.get("sdk_task_start_wait_sec", 1.8)),
        service_timeout_sec=float(safety_raw.get("service_timeout_sec", 8.0)),
        debug_marker_topic=safety_raw.get("debug_marker_topic", "/grasp_box/executor/debug_markers"),
    )

    return ExecutorConfig(
        base_frame_id=data.get("base_frame_id", "base_link"),
        arms=arms,
        lift=lift,
        tcp_offset=tcp_offset,
        joint_lower=tuple(float(v) for v in jlim["lower"]),
        joint_upper=tuple(float(v) for v in jlim["upper"]),
        gripper_lower=float(glim["lower"]),
        gripper_upper=float(glim["upper"]),
        workspace_bounds=bounds,
        cartesian_realtime=cart_cfg,
        moveit_joint_stream=moveit_cfg,
        safety=safety_cfg,
    )
