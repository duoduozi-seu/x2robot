"""EX001 SDK 通用接口，沿用官方示例的 TOPPRA、SLERP 和 200 Hz 发送循环。"""
from functools import wraps
import math
from pathlib import Path
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import toppra as ta
import toppra.algorithm as algo
import toppra.constraint as constraint
import yaml
from x2robot import geometry_msgs as gm, sdk

from grasp_box_geometry.pose_builder import Pose6D

from .frames import ArmFrames, rigid_matrix
from .session import SdkSession


def _serial_control(method):
    @wraps(method)
    def wrapped(self, *args, **kwargs):
        with self._operation_lock:
            return method(self, *args, **kwargs)
    return wrapped


def _accepted(result, action):
    if not result.is_success:
        raise RuntimeError(f"{action}: {result.error_code} {result.error_message}")


def _sdk_pose(matrix):
    x, y, z = matrix[:3, 3]
    qx, qy, qz, qw = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    return gm.Pose(position=gm.Point(x=x, y=y, z=z),
                   orientation=gm.Quaternion(x=qx, y=qy, z=qz, w=qw))


class SdkArmExecutor:
    """公开 TCP 位姿使用 base_link、米和 xyzw 四元数，可供 bringup 直接调用。

    move_tcp 按规划时间发送轨迹，结束后等待 0.1 秒并返回实测位姿。
    与官方示例一致，该返回表示轨迹发送结束。
    """

    is_dry_run = False

    def __init__(self, server="localhost:50051", *, robot=None,
                 calibration="/opt/xr/config/calibration/gripper_tcp.yaml"):
        offset = yaml.safe_load(Path(calibration).read_text())["tcp_offset"]
        self._tool = np.eye(4)
        self._tool[:3, 3] = [offset[k] for k in ("x", "y", "z")]
        self._tool[:3, :3] = Rotation.from_euler(
            "xyz", [offset.get(k, 0) for k in ("roll", "pitch", "yaw")]).as_matrix()
        self._session = SdkSession(server) if robot is None else None
        self.robot = self._session if robot is None else robot
        self._frames = ArmFrames(self.robot.tf)
        self._operation_lock = threading.RLock()
        self._active_arm = None
        self._closed = False
        self._tcp_targets = {}
        self.linear_speed = 0.03
        self.linear_acceleration = 0.3
        self.angular_speed = math.radians(15)
        self.angular_acceleration = 0.3

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.shutdown()

    @_serial_control
    def shutdown(self):
        self._closed = True
        self._active_arm = None
        if self._session is not None:
            self._session.close()
            self._session = None

    def _arm(self, arm):
        if arm not in ("left", "right"):
            raise ValueError("arm 必须是 left 或 right")
        return getattr(self.robot, f"{arm}_arm")

    @_serial_control
    def prepare(self, arm):
        """进入官方 END_POSE 模式，并回写双臂当前位姿作为各自保持目标。"""
        self._arm(arm)
        if self._closed:
            raise RuntimeError("SDK 会话已关闭")
        if self._active_arm == arm:
            return

        # 首次静态 TF 加载在切模式之前完成。
        self._frames.flange(arm)
        if self._session is not None:
            self._session.start_heartbeat()
        other = "right" if arm == "left" else "left"
        sides = (arm, other)
        held = {side: self._arm(side).get_end_pose().pose for side in sides}
        if self._active_arm is None:
            _accepted(self.robot.system.set_work_mode(
                sdk.RobotModeParam(mode=sdk.RobotWorkMode.SDK)), "进入 SDK 模式")
            _accepted(self.robot.robot_control.set_manipulator_control_mode(
                sdk.ManipulatorControlModeParam(
                    mode=sdk.ManipulatorControlMode.MANIPULATOR_END_POSE)), "切换末端模式")
        self._active_arm = None
        for side in sides:
            _accepted(self._arm(side).set_end_pose(held[side]), f"{side} 臂保持")
        self._active_arm = arm

    def read_tcp(self, arm):
        self._arm(arm)
        flange, _ = self._frames.flange(arm)
        return Pose6D.from_matrix(flange @ self._tool)

    def _snapshot(self, arm):
        flange, _ = self._frames.flange(arm)
        pose = self._arm(arm).get_end_pose().pose
        neutral = rigid_matrix(pose.position, pose.orientation)
        return neutral, flange @ np.linalg.inv(neutral)

    @_serial_control
    def move_tcp(self, arm, pose: Pose6D, stage_name="", *, cancel=None):
        """执行 base_link 下的绝对指尖位姿，返回轨迹结束后的实测位姿。"""
        self.prepare(arm)
        start, base_from_neutral = self._snapshot(arm)
        target = np.linalg.solve(base_from_neutral, pose.to_matrix()) @ np.linalg.inv(self._tool)
        return self._move_end_pose(arm, start, target, base_from_neutral, cancel)

    @_serial_control
    def jog_tcp(self, arm, *, translation=(0, 0, 0), rotation=(0, 0, 0),
                frame="base_link", cancel=None):
        """在上次目标位姿上累加点动，平移用米，xyz 旋转增量用弧度。"""
        if frame not in ("base_link", "tcp"):
            raise ValueError(f"未知参考系 {frame}")
        self.prepare(arm)
        start, base_from_neutral = self._snapshot(arm)
        goal = self._tcp_targets.get(arm, base_from_neutral @ start @ self._tool).copy()
        orient = goal[:3, :3].copy()
        delta = Rotation.from_euler("xyz", rotation).as_matrix()
        if frame == "tcp":
            goal[:3, 3] += orient @ np.asarray(translation)
            goal[:3, :3] = orient @ delta
        else:
            goal[:3, 3] += translation
            goal[:3, :3] = delta @ orient
        target = np.linalg.solve(base_from_neutral, goal) @ np.linalg.inv(self._tool)
        return self._move_end_pose(arm, start, target, base_from_neutral, cancel)

    def _move_end_pose(self, arm, start, target, base_from_neutral, cancel):
        """对应 examples/quanta_x1/arm_control.py 的 move_arm_endpose_toppra。"""
        controller = self._arm(arm)
        distance = np.linalg.norm(target[:3, 3] - start[:3, 3])
        rotations = Rotation.from_matrix(np.stack([start[:3, :3], target[:3, :3]]))
        angle = (rotations[0].inv() * rotations[1]).magnitude()
        if distance <= 1e-6 and angle <= 1e-6:
            return Pose6D.from_matrix(base_from_neutral @ start @ self._tool)
        # 零平移的纯旋转使用角位移规划，避免示例 1 m 占位路径带来长时间等待。
        if distance > 1e-6:
            path_len = distance
            speed, acceleration = self.linear_speed, self.linear_acceleration
        else:
            path_len = angle
            speed, acceleration = self.angular_speed, self.angular_acceleration
        path = ta.SplineInterpolator([0, 1], np.array([[0], [path_len]]))
        planner = algo.TOPPRA([
            constraint.JointVelocityConstraint([speed]),
            constraint.JointAccelerationConstraint([acceleration]),
        ], path)
        trajectory = planner.compute_trajectory(0, 0)
        if trajectory is None:
            raise RuntimeError("TOPPRA 轨迹规划失败")
        duration = max(trajectory.duration, angle / self.angular_speed)
        slerp = Slerp([0, duration], rotations)
        interval = 0.005
        try:
            for t in np.arange(0, duration, interval):
                if cancel is not None and cancel():
                    raise InterruptedError(f"{arm} 末端点动已取消")
                progress = trajectory(t * trajectory.duration / duration)[0]
                alpha = np.clip(progress / path_len, 0, 1)
                waypoint = np.eye(4)
                waypoint[:3, 3] = start[:3, 3] + alpha * (target[:3, 3] - start[:3, 3])
                waypoint[:3, :3] = slerp(t).as_matrix()
                _accepted(controller.set_end_pose(_sdk_pose(waypoint)), f"{arm} 末端指令")
                time.sleep(interval)
            _accepted(controller.set_end_pose(_sdk_pose(target)), f"{arm} 末端终点")
            time.sleep(0.1)
        except (InterruptedError, KeyboardInterrupt):
            _accepted(controller.set_end_pose(controller.get_end_pose().pose), f"{arm} 臂保持")
            raise
        self._tcp_targets[arm] = base_from_neutral @ target @ self._tool
        pose = controller.get_end_pose().pose
        measured = rigid_matrix(pose.position, pose.orientation)
        return Pose6D.from_matrix(base_from_neutral @ measured @ self._tool)

    def read_gripper(self, arm):
        self._arm(arm)
        return getattr(self.robot, f"{arm}_gripper").get_position().position

    @_serial_control
    def set_gripper(self, arm, position_rad):
        self.prepare(arm)
        _accepted(getattr(self.robot, f"{arm}_gripper").set_position(
            sdk.GripperPosition(position=position_rad)), "夹爪指令")
        time.sleep(1.5)

    def read_lift(self):
        return self.robot.lift.get_lift_position().position

    @_serial_control
    def set_lift(self, position_m):
        if self._active_arm is None:
            raise RuntimeError("请先 prepare 左臂或右臂")
        _accepted(self.robot.lift.set_lift_position(sdk.LiftPosition(position=position_m)), "升降腰指令")
        time.sleep(0.5)
