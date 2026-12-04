"""三维刚体位姿（SE(3)）与夹爪 TCP ↔ 末端法兰（link6）坐标变换模块。

核心约定：
- 所有位姿默认统一表达在机器人底盘根坐标系 base_link 下；
- 旋转采用单位四元数 (qx, qy, qz, qw) 顺序（与 ROS geometry_msgs/Quaternion 及 scipy 一致）；
- 法兰到指尖 TCP 的齐次变换记为 T_flange_tcp：
    T_base_tcp    = T_base_flange @ T_flange_tcp
    T_base_flange = T_base_tcp    @ inv(T_flange_tcp)
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Tuple

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from grasp_box_executor.config import TcpOffsetConfig


@dataclass(frozen=True)
class Pose3D:
    """不可变三维刚体位姿（位置单位：米；四元数顺序：x, y, z, w）。"""

    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float

    @classmethod
    def from_matrix(cls, mat: np.ndarray) -> "Pose3D":
        """从 4x4 SE(3) 齐次变换矩阵构造 Pose3D。"""
        rot = Rotation.from_matrix(mat[:3, :3])
        qx, qy, qz, qw = rot.as_quat()
        # 规范化四元数半球（保证 qw >= 0），避免等价双覆盖带来的跳变
        if qw < 0.0:
            qx, qy, qz, qw = -qx, -qy, -qz, -qw
        return cls(
            x=float(mat[0, 3]),
            y=float(mat[1, 3]),
            z=float(mat[2, 3]),
            qx=float(qx),
            qy=float(qy),
            qz=float(qz),
            qw=float(qw),
        )

    @classmethod
    def from_xyz_rpy(
        cls, x: float, y: float, z: float, roll: float, pitch: float, yaw: float
    ) -> "Pose3D":
        """从位置和外旋 XYZ（Roll-Pitch-Yaw，弧度）构造 Pose3D。"""
        qx, qy, qz, qw = Rotation.from_euler("xyz", [roll, pitch, yaw]).as_quat()
        if qw < 0.0:
            qx, qy, qz, qw = -qx, -qy, -qz, -qw
        return cls(x=float(x), y=float(y), z=float(z), qx=float(qx), qy=float(qy), qz=float(qz), qw=float(qw))

    @classmethod
    def from_ros_pose(cls, ros_pose) -> "Pose3D":
        """从 ROS 2 geometry_msgs/Pose 构造 Pose3D 并自动归一化四元数。"""
        q = np.array(
            [
                ros_pose.orientation.x,
                ros_pose.orientation.y,
                ros_pose.orientation.z,
                ros_pose.orientation.w,
            ],
            dtype=float,
        )
        norm = float(np.linalg.norm(q))
        if norm < 1e-9:
            q = np.array([0.0, 0.0, 0.0, 1.0])
        else:
            q = q / norm
        return cls(
            x=float(ros_pose.position.x),
            y=float(ros_pose.position.y),
            z=float(ros_pose.position.z),
            qx=float(q[0]),
            qy=float(q[1]),
            qz=float(q[2]),
            qw=float(q[3]),
        )

    def to_matrix(self) -> np.ndarray:
        """转换为 4x4 SE(3) 齐次变换矩阵。"""
        mat = np.eye(4, dtype=float)
        mat[:3, :3] = Rotation.from_quat([self.qx, self.qy, self.qz, self.qw]).as_matrix()
        mat[0, 3] = self.x
        mat[1, 3] = self.y
        mat[2, 3] = self.z
        return mat

    def to_rpy(self) -> Tuple[float, float, float]:
        """返回外旋 XYZ 欧拉角 (roll, pitch, yaw)，单位：弧度。"""
        r, p, y = Rotation.from_quat([self.qx, self.qy, self.qz, self.qw]).as_euler("xyz")
        return float(r), float(p), float(y)

    def to_ros_pose(self):
        """转换为 ROS 2 geometry_msgs/Pose。"""
        from geometry_msgs.msg import Pose

        msg = Pose()
        msg.position.x = self.x
        msg.position.y = self.y
        msg.position.z = self.z
        msg.orientation.x = self.qx
        msg.orientation.y = self.qy
        msg.orientation.z = self.qz
        msg.orientation.w = self.qw
        return msg

    def position_distance(self, other: "Pose3D") -> float:
        """计算与另一位姿的欧氏位置距离（米）。"""
        return math.sqrt(
            (self.x - other.x) ** 2 + (self.y - other.y) ** 2 + (self.z - other.z) ** 2
        )

    def rotation_distance(self, other: "Pose3D") -> float:
        """计算与另一位姿的测地旋转角距离（弧度，[0, pi]）。"""
        r0 = Rotation.from_quat([self.qx, self.qy, self.qz, self.qw])
        r1 = Rotation.from_quat([other.qx, other.qy, other.qz, other.qw])
        return float((r0.inv() * r1).magnitude())


def invert_se3(mat: np.ndarray) -> np.ndarray:
    """对 4x4 刚体变换矩阵求闭式解析逆（比 np.linalg.inv 更稳且更快）。"""
    inv = np.eye(4, dtype=float)
    rot_t = mat[:3, :3].T
    inv[:3, :3] = rot_t
    inv[:3, 3] = -(rot_t @ mat[:3, 3])
    return inv


def base_to_neutral_pose(
    target_flange_base: Pose3D,
    live_flange_base: Pose3D,
    live_flange_neutral: Pose3D,
) -> Pose3D:
    """将 base_link 下的目标法兰位姿严格换算为 {left,right}_arm_neutral 坐标系下的目标位姿。

    数学推导：
      T_base_neutral   = T_base_flange_live @ inv(T_neutral_flange_live)
      T_neutral_target = inv(T_base_neutral) @ T_base_target
                       = T_neutral_flange_live @ inv(T_base_flange_live) @ T_base_target

    当 target_flange_base == live_flange_base 时，结果严格等于 live_flange_neutral（零跳变）；
    当在 base_link 中沿 Z 抬高 +0.01m 时，结果在 neutral 系下严格只增加 +0.01m。
    """
    t_base_to_neutral = live_flange_neutral.to_matrix() @ invert_se3(live_flange_base.to_matrix())
    t_neutral_target = t_base_to_neutral @ target_flange_base.to_matrix()
    return Pose3D.from_matrix(t_neutral_target)


def interpolate_se3(p0: Pose3D, p1: Pose3D, alpha: float) -> Pose3D:
    """在两个三维位姿之间做线性平移 + 球面线性旋转（SLERP）插值。

    参数:
        p0: 起点位姿
        p1: 终点位姿
        alpha: 插值比例 [0.0, 1.0]
    """
    a = max(0.0, min(1.0, float(alpha)))
    x = p0.x + a * (p1.x - p0.x)
    y = p0.y + a * (p1.y - p0.y)
    z = p0.z + a * (p1.z - p0.z)

    # 保证两个四元数处于同一半球，沿最短大圆路径插值
    q0 = np.array([p0.qx, p0.qy, p0.qz, p0.qw], dtype=float)
    q1 = np.array([p1.qx, p1.qy, p1.qz, p1.qw], dtype=float)
    if float(np.dot(q0, q1)) < 0.0:
        q1 = -q1

    key_rots = Rotation.from_quat([q0, q1])
    slerp = Slerp([0.0, 1.0], key_rots)
    qx, qy, qz, qw = slerp([a]).as_quat()[0]
    return Pose3D(x=x, y=y, z=z, qx=float(qx), qy=float(qy), qz=float(qz), qw=float(qw))


def cosine_ease(step_idx: int, total_steps: int) -> float:
    """余弦缓入缓出插值曲线（起止速度均为 0，显著减小机械臂启停冲击）。"""
    if total_steps <= 0:
        return 1.0
    ratio = max(0.0, min(1.0, float(step_idx) / float(total_steps)))
    return 0.5 * (1.0 - math.cos(math.pi * ratio))


class TcpKinematics:
    """夹爪指尖 TCP 与末端法兰（*_arm_link6）之间的双向坐标换算器。"""

    def __init__(self, tcp_offset: TcpOffsetConfig):
        self.tcp_offset = tcp_offset
        self._t_flange_tcp = Pose3D.from_xyz_rpy(
            tcp_offset.x,
            tcp_offset.y,
            tcp_offset.z,
            tcp_offset.roll,
            tcp_offset.pitch,
            tcp_offset.yaw,
        ).to_matrix()
        self._t_tcp_flange = invert_se3(self._t_flange_tcp)

    def flange_to_tcp(self, flange_pose_base: Pose3D) -> Pose3D:
        """将 base_link 下的法兰位姿（link6）换算为指尖中心（TCP）位姿。"""
        t_base_tcp = flange_pose_base.to_matrix() @ self._t_flange_tcp
        return Pose3D.from_matrix(t_base_tcp)

    def tcp_to_flange(self, tcp_pose_base: Pose3D) -> Pose3D:
        """将 base_link 下的目标指尖 TCP 位姿反算为控制器所需的法兰（link6）位姿。"""
        t_base_flange = tcp_pose_base.to_matrix() @ self._t_tcp_flange
        return Pose3D.from_matrix(t_base_flange)

    @staticmethod
    def apply_delta_base(
        tcp_pose_base: Pose3D,
        dxyz: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        drpy: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> Pose3D:
        """在 base_link 参考系下对 TCP 施加增量运动。

        工程细节：
        - 平移 dxyz 直接叠加到 base_link 的 (x, y, z)；
        - 旋转 drpy 沿 base_link 坐标轴左乘姿态矩阵，但**旋转中心仍固定在当前 TCP 指尖处**，
          避免产生“绕机器人底盘原点公转”的危险甩臂运动。
        """
        mat = tcp_pose_base.to_matrix()
        r_delta = Rotation.from_euler("xyz", drpy).as_matrix()
        new_mat = np.eye(4, dtype=float)
        new_mat[:3, :3] = r_delta @ mat[:3, :3]
        new_mat[0, 3] = mat[0, 3] + float(dxyz[0])
        new_mat[1, 3] = mat[1, 3] + float(dxyz[1])
        new_mat[2, 3] = mat[2, 3] + float(dxyz[2])
        return Pose3D.from_matrix(new_mat)

    @staticmethod
    def apply_delta_tcp(
        tcp_pose_base: Pose3D,
        dxyz: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        drpy: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> Pose3D:
        """在 TCP 自身局部坐标系下施加增量运动（右乘增量矩阵）。

        常用于：
        - 沿夹爪当前朝向直线推进/回撤（例如进出货架槽）；
        - 绕指尖 TCP 原地旋转 Roll/Pitch/Yaw，用于肉眼直观检验 gripper_tcp.yaml 偏置精度。
        """
        t_delta = Pose3D.from_xyz_rpy(dxyz[0], dxyz[1], dxyz[2], drpy[0], drpy[1], drpy[2]).to_matrix()
        new_mat = tcp_pose_base.to_matrix() @ t_delta
        return Pose3D.from_matrix(new_mat)
