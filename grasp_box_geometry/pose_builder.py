"""6DoF 抓取姿态合成、偏置叠加、4 段安全路点生成与自动选臂模块。

TCP 坐标系约定（与 grasp_box_executor 保持一致，全部表达于 base_link 下）：
- x_axis = normalize(n_in_base)：TCP +X 沿咖啡盒正面法线指向盒内
- y_axis = normalize(cross([0, 0, 1], x_axis))
- z_axis = cross(x_axis, y_axis)：TCP +Z 竖直朝上
- 偏置叠加：
    p_grasp = p_front_base + [0, 0, z_offset_m] + normal_push_offset_m * x_axis
- 4 段路点：
    1. pre_grasp  : p_grasp - pre_grasp_retreat_m * x_axis
    2. grasp      : p_grasp
    3. lift_clear : p_grasp + [0, 0, lift_clear_m]
    4. retreat    : p_lift_clear - retreat_out_m * x_axis
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Dict, Tuple

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Pose6D:
    """base_link 下的三维刚体位姿（单位：米；四元数顺序 qx, qy, qz, qw 且 qw >= 0）。"""

    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float

    @classmethod
    def from_matrix(cls, mat: np.ndarray) -> "Pose6D":
        rot = Rotation.from_matrix(np.asarray(mat, dtype=np.float64)[:3, :3])
        qx, qy, qz, qw = rot.as_quat()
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
    def from_pos_rot(cls, position: np.ndarray, rotation: np.ndarray) -> "Pose6D":
        mat = np.eye(4, dtype=np.float64)
        mat[:3, :3] = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
        mat[:3, 3] = np.asarray(position, dtype=np.float64).ravel()
        return cls.from_matrix(mat)

    def to_matrix(self) -> np.ndarray:
        mat = np.eye(4, dtype=np.float64)
        mat[:3, :3] = Rotation.from_quat([self.qx, self.qy, self.qz, self.qw]).as_matrix()
        mat[0, 3] = self.x
        mat[1, 3] = self.y
        mat[2, 3] = self.z
        return mat

    @property
    def position(self) -> np.ndarray:
        return np.array([self.x, self.y, self.z], dtype=np.float64)

    @property
    def quat_xyzw(self) -> np.ndarray:
        return np.array([self.qx, self.qy, self.qz, self.qw], dtype=np.float64)

    def to_rpy_deg(self) -> Tuple[float, float, float]:
        r, p, y = Rotation.from_quat([self.qx, self.qy, self.qz, self.qw]).as_euler("xyz")
        return (math.degrees(float(r)), math.degrees(float(p)), math.degrees(float(y)))

    def to_dict(self) -> Dict[str, Any]:
        r, p, y = self.to_rpy_deg()
        return {
            "xyz_m": [self.x, self.y, self.z],
            "quat_xyzw": [self.qx, self.qy, self.qz, self.qw],
            "rpy_deg": [r, p, y],
        }


@dataclass
class GraspPlan:
    """完整的 base_link 6DoF 抓取方案（含 4 段安全路点与选臂结果）。"""

    arm: str                         # "left" | "right"
    p_front_base: np.ndarray         # (3,) 未加偏置的咖啡盒正面中点
    n_in_base: np.ndarray            # (3,) 指向盒内的单位法线
    rotation_base: np.ndarray        # (3, 3) TCP 姿态矩阵 [x_axis, y_axis, z_axis]
    front_pose: Pose6D
    grasp_pose: Pose6D
    pre_grasp_pose: Pose6D
    lift_clear_pose: Pose6D
    retreat_pose: Pose6D
    gripper_open_rad: float
    gripper_close_rad: float
    z_offset_m: float
    normal_push_offset_m: float
    pre_grasp_retreat_m: float
    lift_clear_m: float
    retreat_out_m: float
    auto_lift_enabled: bool = False

    @property
    def waypoints(self) -> Dict[str, Pose6D]:
        return {
            "pre_grasp": self.pre_grasp_pose,
            "grasp": self.grasp_pose,
            "lift_clear": self.lift_clear_pose,
            "retreat": self.retreat_pose,
        }

    def to_dict(self) -> Dict[str, Any]:
        return {
            "arm": self.arm,
            "p_front_base": self.p_front_base.tolist(),
            "n_in_base": self.n_in_base.tolist(),
            "offsets": {
                "z_offset_m": self.z_offset_m,
                "normal_push_offset_m": self.normal_push_offset_m,
                "pre_grasp_retreat_m": self.pre_grasp_retreat_m,
                "lift_clear_m": self.lift_clear_m,
                "retreat_out_m": self.retreat_out_m,
            },
            "gripper": {
                "open_rad": self.gripper_open_rad,
                "close_rad": self.gripper_close_rad,
            },
            "front_pose": self.front_pose.to_dict(),
            "waypoints": {k: v.to_dict() for k, v in self.waypoints.items()},
        }


def build_grasp_plan(
    center_cam: np.ndarray,
    normal_cam: np.ndarray,
    T_base_cam: np.ndarray,
    *,
    z_offset_m: float = 0.0,
    normal_push_offset_m: float = 0.0,
    pre_grasp_retreat_m: float = 0.12,
    lift_clear_m: float = 0.015,
    retreat_out_m: float = 0.15,
    gripper_open_rad: float = 1.20,
    gripper_close_rad: float = 0.35,
    arm_selection: str = "auto",
    auto_lift_enabled: bool = False,
) -> GraspPlan:
    """将单目 RGB 相机系下的正面中心与法线转换为 base_link 6DoF 抓取方案。"""
    t_mat = np.asarray(T_base_cam, dtype=np.float64)
    if t_mat.shape != (4, 4) or not np.isfinite(t_mat).all():
        raise ValueError(f"T_base_cam 必须为有限 4×4 矩阵，收到 shape={t_mat.shape}")

    c_cam = np.asarray(center_cam, dtype=np.float64).ravel()
    n_cam = np.asarray(normal_cam, dtype=np.float64).ravel()
    if c_cam.size != 3 or n_cam.size != 3:
        raise ValueError("center_cam 与 normal_cam 必须为 3 维向量")

    r_bc = t_mat[:3, :3]
    t_bc = t_mat[:3, 3]

    # 1. 转至 base_link 坐标系
    p_front_base = r_bc @ c_cam + t_bc
    n_raw = r_bc @ n_cam
    n_norm = float(np.linalg.norm(n_raw))
    if n_norm < 1e-9:
        raise ValueError("normal_cam 模长为 0，无法构造抓取姿态")
    x_axis = n_raw / n_norm

    # 2. 构造唯一右手 6DoF 坐标系（TCP +X 入盒，TCP +Z 朝上）
    world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    y_raw = np.cross(world_up, x_axis)
    y_norm = float(np.linalg.norm(y_raw))
    if y_norm < 1e-6:
        raise ValueError(
            f"目标法线 n_in_base={x_axis.tolist()} 与竖直轴 [0, 0, 1] 共线，无法定义唯一水平抓取姿态"
        )
    y_axis = y_raw / y_norm
    z_axis = np.cross(x_axis, y_axis)
    z_axis = z_axis / float(np.linalg.norm(z_axis))

    rotation_base = np.column_stack([x_axis, y_axis, z_axis])

    # 3. 叠加偏置得到最终抓姿
    z_off = float(z_offset_m)
    n_push = float(normal_push_offset_m)
    p_grasp = (
        p_front_base
        + np.array([0.0, 0.0, z_off], dtype=np.float64)
        + n_push * x_axis
    )

    # 4. 生成 4 段安全路点
    pre_ret = float(pre_grasp_retreat_m)
    lift_m = float(lift_clear_m)
    ret_out = float(retreat_out_m)

    p_pre_grasp = p_grasp - pre_ret * x_axis
    p_lift_clear = p_grasp + np.array([0.0, 0.0, lift_m], dtype=np.float64)
    p_retreat = p_lift_clear - ret_out * x_axis

    # 5. 自动 / 指定选臂
    arm_mode = str(arm_selection).lower().strip()
    if arm_mode == "auto":
        arm = "left" if float(p_grasp[1]) >= 0.0 else "right"
    elif arm_mode in ("left", "right"):
        arm = arm_mode
    else:
        raise ValueError(f"不支持的 arm_selection={arm_selection!r}，可选：'auto', 'left', 'right'")

    return GraspPlan(
        arm=arm,
        p_front_base=p_front_base,
        n_in_base=x_axis,
        rotation_base=rotation_base,
        front_pose=Pose6D.from_pos_rot(p_front_base, rotation_base),
        grasp_pose=Pose6D.from_pos_rot(p_grasp, rotation_base),
        pre_grasp_pose=Pose6D.from_pos_rot(p_pre_grasp, rotation_base),
        lift_clear_pose=Pose6D.from_pos_rot(p_lift_clear, rotation_base),
        retreat_pose=Pose6D.from_pos_rot(p_retreat, rotation_base),
        gripper_open_rad=float(gripper_open_rad),
        gripper_close_rad=float(gripper_close_rad),
        z_offset_m=z_off,
        normal_push_offset_m=n_push,
        pre_grasp_retreat_m=pre_ret,
        lift_clear_m=lift_m,
        retreat_out_m=ret_out,
        auto_lift_enabled=bool(auto_lift_enabled),
    )
