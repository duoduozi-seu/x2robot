"""只读 ROS 2 TF 查询与 AprilTag 货架通道定位模块。

职责：
1. lookup_base_from_rgb_camera()：仅以只读方式查询宿主机 ROS 2 TF 树，获取
   base_link ← camera_head_front_color_optical_frame 的 4×4 刚体变换矩阵 T_base_cam。
2. ShelfLocator：读取 config/coffee_shelf_layout.yaml，提供默认通道宽高比查询，
   以及 manual_lane_corners=false 时的 AprilTag 检测 + 多 Tag 联合 PnP + 通道 4 角投影。
"""

from __future__ import annotations

from dataclasses import dataclass
import logging
import math
from pathlib import Path
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

logger = logging.getLogger(__name__)

PROJECT_ROOT = Path(__file__).resolve().parent.parent

APRILTAG_CV2_DICT_MAP = {
    "tag36h11": getattr(cv2.aruco, "DICT_APRILTAG_36h11", None),
    "tag25h9": getattr(cv2.aruco, "DICT_APRILTAG_25h9", None),
    "tag16h5": getattr(cv2.aruco, "DICT_APRILTAG_16h5", None),
    "tag36h10": getattr(cv2.aruco, "DICT_APRILTAG_36h10", None),
}


@dataclass(frozen=True)
class AprilTagDetection:
    """单个检测到的 AprilTag 角点与元数据。"""

    tag_id: int
    family: str
    # 顺序约定：左上、右上、右下、左下 (4, 2) float64
    corners_px: np.ndarray
    decision_margin: float = 100.0


def transform_to_matrix(
    translation_xyz: Sequence[float], quat_xyzw: Sequence[float]
) -> np.ndarray:
    """将平移 (x,y,z) 与四元数 (qx,qy,qz,qw) 转换为 4×4 SE(3) 齐次矩阵。"""
    q = np.asarray(quat_xyzw, dtype=np.float64).ravel()
    norm = float(np.linalg.norm(q))
    if norm < 1e-12:
        raise ValueError("TF 四元数模长为 0，无法构造旋转矩阵")
    q = q / norm

    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = Rotation.from_quat(q).as_matrix()
    mat[:3, 3] = np.asarray(translation_xyz, dtype=np.float64).ravel()
    return mat


def resolve_urdf_fixed_chain(
    node: Any,
    target_frame: str,
    stop_frame: str = "base_link",
) -> Tuple[str, np.ndarray]:
    """沿 /robot_description 的 fixed 关节链回溯到最近活动关节连杆，返回 (anchor_frame, T_anchor_target)。"""
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.wait_for_message import wait_for_message
    from std_msgs.msg import String

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    ok, msg = wait_for_message(String, node, "/robot_description", qos_profile=qos, time_to_wait=2.0)
    if not ok:
        raise TimeoutError("未收到 /robot_description")

    joints = {
        j.find("child").attrib["link"]: (j.find("parent").attrib["link"], j.attrib["type"], j.find("origin"))
        for j in ET.fromstring(msg.data).findall("joint")
    }
    cur, mat = target_frame, np.eye(4, dtype=np.float64)
    while cur != stop_frame and cur in joints and joints[cur][1] == "fixed":
        parent, _, origin = joints[cur]
        if origin is not None:
            step = np.eye(4, dtype=np.float64)
            step[:3, :3] = Rotation.from_euler("xyz", [float(v) for v in origin.attrib.get("rpy", "0 0 0").split()]).as_matrix()
            step[:3, 3] = [float(v) for v in origin.attrib.get("xyz", "0 0 0").split()]
            mat = step @ mat
        cur = parent
    return cur, mat


def lookup_base_from_rgb_camera(
    base_frame: str = "base_link",
    rgb_optical_frame: str = "camera_head_front_color_optical_frame",
    timeout_sec: float = 3.0,
) -> np.ndarray:
    """以只读方式查询宿主机 ROS 2 TF 树，返回 4×4 变换矩阵 T_base_cam。

    满足：p_base = T_base_cam[:3, :3] @ p_cam + T_base_cam[:3, 3]
    """
    import rclpy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    inited_here = False
    if not rclpy.ok():
        rclpy.init(args=[])
        inited_here = True

    node = rclpy.create_node("grasp_box_tf_reader")
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)
    try:
        anchor, t_anchor_cam = resolve_urdf_fixed_chain(node, rgb_optical_frame, base_frame)
        deadline = time.monotonic() + float(timeout_sec)
        last_err = ""
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            ok, err_str = tf_buffer.can_transform(
                base_frame, anchor, Time(), return_debug_tuple=True
            )
            if ok:
                tf_stamped = tf_buffer.lookup_transform(base_frame, anchor, Time())
                tr = tf_stamped.transform.translation
                rot = tf_stamped.transform.rotation
                return transform_to_matrix(
                    [tr.x, tr.y, tr.z], [rot.x, rot.y, rot.z, rot.w]
                ) @ t_anchor_cam
            last_err = str(err_str)
        raise TimeoutError(
            f"在 {timeout_sec:.1f}s 内未查询到 ROS 2 TF 变换 "
            f"{base_frame} <- {anchor}（最后状态：{last_err}）"
        )
    finally:
        tf_listener.unregister()
        node.destroy_node()
        if inited_here:
            rclpy.try_shutdown()


# ==============================================================================
# 货架几何解析与 AprilTag 检测投影（manual_lane_corners=false 时使用）
# ==============================================================================


def _xyz_rpy_deg_to_matrix(xyz_m: Sequence[float], rpy_deg: Sequence[float]) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = Rotation.from_euler(
        "xyz", [math.radians(float(a)) for a in rpy_deg]
    ).as_matrix()
    mat[:3, 3] = np.asarray(xyz_m, dtype=np.float64).ravel()
    return mat


def _invert_se3(mat: np.ndarray) -> np.ndarray:
    inv = np.eye(4, dtype=np.float64)
    rt = mat[:3, :3].T
    inv[:3, :3] = rt
    inv[:3, 3] = -(rt @ mat[:3, 3])
    return inv


def load_shelf_layout(path: str | Path) -> Dict[str, Any]:
    """加载 config/coffee_shelf_layout.yaml。"""
    layout_path = Path(path)
    if not layout_path.is_absolute():
        layout_path = (PROJECT_ROOT / layout_path).resolve()
    if not layout_path.exists():
        raise FileNotFoundError(f"找不到货架布局文件：{layout_path}")
    with layout_path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def resolve_shelf_lanes(layout: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    """解析货架通道位姿与几何尺寸（v2.0 front_bottom_left 原点约定）。"""
    resolved = (layout.get("resolved") or {}).get("lanes")
    shelf = layout["shelf"]
    ll = shelf["lane_layout"]
    origin = str(ll.get("origin", "front_bottom_left"))
    if origin != "front_bottom_left":
        raise ValueError(f"仅支持 v2.0 front_bottom_left 通道原点约定，当前为 {origin!r}")

    if resolved:
        out: Dict[str, Dict[str, Any]] = {}
        for k, v in resolved.items():
            entry = dict(v)
            entry.setdefault("origin", origin)
            out[str(k)] = entry
        return out

    num_layers = int(shelf.get("num_layers", 4))
    num_lanes = int(shelf.get("num_lanes_per_layer", 8))
    mode = str(ll.get("mode", "uniform_center"))
    layer_ov = ll.get("layer_overrides") or {}
    lane_ov = ll.get("lane_overrides") or {}
    geom_default = dict(shelf["lane_geometry_m"])
    geom_overrides = shelf.get("lane_geometry_overrides_m") or {}

    uc = ll.get("uniform_center") or {}
    pitch_x = float(uc.get("pitch_x_m", 0.112))
    pitch_z = float(uc.get("pitch_z_m", 0.320))
    front_y = float(uc.get("front_y_m", 0.0))
    c_off = [float(v) for v in uc.get("center_offset_m", [-0.0525, 0.0, -0.140])]

    tp = ll.get("two_point_anchors") or {}
    p0 = [float(v) for v in tp.get("first_lane_L1_C1_xyz_m", [-0.4445, 0.0, -0.620])]
    p1 = [float(v) for v in tp.get("last_lane_L4_C8_xyz_m", [0.3395, 0.0, 0.340])]

    lanes: Dict[str, Dict[str, Any]] = {}
    for layer in range(1, num_layers + 1):
        lov = layer_ov.get(f"L{layer}") or {}
        for lane in range(1, num_lanes + 1):
            key = f"L{layer}_C{lane}"
            cov = lane_ov.get(key) or {}
            if mode == "two_point_anchors":
                u = (lane - 1) / float(num_lanes - 1) if num_lanes > 1 else 0.0
                v = (layer - 1) / float(num_layers - 1) if num_layers > 1 else 0.0
                bx = p0[0] + u * (p1[0] - p0[0])
                by = p0[1] + 0.5 * (u + v) * (p1[1] - p0[1])
                bz = p0[2] + v * (p1[2] - p0[2])
            else:
                bx = c_off[0] + (lane - (num_lanes + 1) / 2.0) * pitch_x
                by = c_off[1] + front_y
                bz = c_off[2] + (layer - (num_layers + 1) / 2.0) * pitch_z

            x = bx + float(lov.get("dx", 0.0)) + float(cov.get("dx", 0.0))
            y = by + float(lov.get("dy", 0.0)) + float(cov.get("dy", 0.0))
            z = bz + float(lov.get("dz", 0.0)) + float(cov.get("dz", 0.0))
            r = float(lov.get("droll", 0.0)) + float(cov.get("droll", 0.0))
            p = float(lov.get("dpitch", 0.0)) + float(cov.get("dpitch", 0.0))
            yw = float(lov.get("dyaw", 0.0)) + float(cov.get("dyaw", 0.0))

            lanes[key] = {
                "layer": layer,
                "lane": lane,
                "origin": origin,
                "geometry_m": {**geom_default, **(geom_overrides.get(key) or {})},
                "pose_in_shelf_base": {
                    "xyz_m": [x, y, z],
                    "rpy_deg": [r, p, yw],
                },
            }
    return lanes


def get_default_lane_aspect_ratio(
    layout_path: str | Path, lane_id: Optional[str] = None
) -> float:
    """从 coffee_shelf_layout.yaml 读取默认通道宽/高比（width_x / height_z ≈ 0.375）。"""
    layout = load_shelf_layout(layout_path)
    geom = layout["shelf"]["lane_geometry_m"]
    if lane_id:
        lanes = resolve_shelf_lanes(layout)
        if lane_id in lanes:
            geom = lanes[lane_id]["geometry_m"]
    width_x = float(geom["width_x"])
    height_z = float(geom["height_z"])
    if width_x <= 0 or height_z <= 0:
        raise ValueError(f"非法通道尺寸：width_x={width_x}, height_z={height_z}")
    return width_x / height_z


def detect_apriltags(
    image_bgr: np.ndarray,
    family: str = "tag36h11",
    min_decision_margin: float = 30.0,
) -> List[AprilTagDetection]:
    """检测图像中的 AprilTag（优先 pupil_apriltags，未安装时自动使用 cv2.aruco）。"""
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY) if image_bgr.ndim == 3 else image_bgr

    # 优先使用 pupil_apriltags（若宿主机已安装）
    try:
        from pupil_apriltags import Detector  # type: ignore

        detector = Detector(families=family)
        raw_dets = detector.detect(gray)
        results: List[AprilTagDetection] = []
        for det in raw_dets:
            margin = float(getattr(det, "decision_margin", 100.0))
            if margin < min_decision_margin:
                continue
            # pupil_apriltags 角点为 BL, BR, TR, TL，统一重排为 TL, TR, BR, BL
            c = np.asarray(det.corners, dtype=np.float64).reshape(4, 2)
            tl_tr_br_bl = c[[3, 2, 1, 0], :]
            results.append(
                AprilTagDetection(
                    tag_id=int(det.tag_id),
                    family=family,
                    corners_px=tl_tr_br_bl,
                    decision_margin=margin,
                )
            )
        return results
    except ImportError:
        pass

    # 回退到 OpenCV cv2.aruco 内置 AprilTag 字典（兼容 OpenCV 4.6 与 4.7+）
    dict_id = APRILTAG_CV2_DICT_MAP.get(family)
    if dict_id is None:
        raise ValueError(
            f"不支持的 AprilTag family={family!r}，可选：{sorted(APRILTAG_CV2_DICT_MAP)}"
        )
    dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
    if hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        corners_list, ids, _ = detector.detectMarkers(gray)
    else:
        params = cv2.aruco.DetectorParameters_create()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        corners_list, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=params)

    if ids is None:
        return []

    results = []
    for corners, tid in zip(corners_list, ids.ravel()):
        c = np.asarray(corners, dtype=np.float64).reshape(4, 2)
        results.append(
            AprilTagDetection(
                tag_id=int(tid),
                family=family,
                corners_px=c,
                decision_margin=100.0,
            )
        )
    return results


class ShelfLocator:
    """货架 AprilTag 定位与指定通道四角点投影器。"""

    def __init__(self, layout_path: str | Path):
        self.layout_path = Path(layout_path)
        self.layout = load_shelf_layout(layout_path)
        self.lanes = resolve_shelf_lanes(self.layout)

    def get_lane_aspect_ratio(self, lane_id: Optional[str] = None) -> float:
        if lane_id and lane_id in self.lanes:
            geom = self.lanes[lane_id]["geometry_m"]
        else:
            geom = self.layout["shelf"]["lane_geometry_m"]
        return float(geom["width_x"]) / float(geom["height_z"])

    def _get_tag_in_shelf_matrix(self, item: Dict[str, Any]) -> np.ndarray:
        """返回 T_shelf_from_tag（将 Tag 局部点映射到 shelf_base 坐标系）。"""
        if "tag_in_shelf_base" in item and item["tag_in_shelf_base"]:
            pose = item["tag_in_shelf_base"]
            return _xyz_rpy_deg_to_matrix(pose["xyz_m"], pose["rpy_deg"])
        if "tag_to_shelf_base" in item and item["tag_to_shelf_base"]:
            pose = item["tag_to_shelf_base"]
            return _invert_se3(_xyz_rpy_deg_to_matrix(pose["xyz_m"], pose["rpy_deg"]))
        raise ValueError(f"AprilTag #{item.get('id')} 缺少位姿定义")

    def locate_shelf_in_camera(
        self,
        image_bgr: np.ndarray,
        camera_matrix: np.ndarray,
        dist_coeffs: np.ndarray,
        pose_refiner: Optional[Callable[..., np.ndarray]] = None,
    ) -> Tuple[np.ndarray, List[AprilTagDetection]]:
        """检测货架上的 AprilTag，解算 camera ← shelf_base 的 4×4 变换 T_cam_shelf。"""
        tags_cfg = self.layout.get("apriltags") or {}
        items = tags_cfg.get("items") or []
        if not items:
            raise RuntimeError(
                "coffee_shelf_layout.yaml 中 apriltags.items 为空，无法运行 AprilTag 自动定位。"
                "请先用 tools/shelf_layout_tool.py 标注 AprilTag，或在 grasp_pipeline.yaml 中设置 "
                "lane_warp.manual_lane_corners: true。"
            )

        default_family = str(tags_cfg.get("default_family", "tag36h11"))
        default_size = float(tags_cfg.get("default_size_m", 0.05))
        fusion_cfg = tags_cfg.get("fusion") or {}
        min_margin = float(fusion_cfg.get("min_decision_margin", 30.0))

        families = sorted({str(it.get("family", default_family)) for it in items})
        detected_by_key: Dict[Tuple[str, int], AprilTagDetection] = {}
        for fam in families:
            for det in detect_apriltags(image_bgr, family=fam, min_decision_margin=min_margin):
                detected_by_key[(fam, det.tag_id)] = det

        obj_pts_shelf: List[np.ndarray] = []
        img_pts: List[np.ndarray] = []
        matched_dets: List[AprilTagDetection] = []
        single_tag_poses: List[np.ndarray] = []

        for item in items:
            fam = str(item.get("family", default_family))
            tid = int(item["id"])
            det = detected_by_key.get((fam, tid))
            if det is None:
                continue
            half = float(item.get("size_m", default_size)) / 2.0
            # 与 coffee_shelf_layout.yaml & check_head_camera_calibration.py 一致：
            # TL, TR, BR, BL；Tag +X 向右，+Y 向上，+Z 指向相机
            tag_corners_3d = np.array(
                [
                    [-half, half, 0.0],
                    [half, half, 0.0],
                    [half, -half, 0.0],
                    [-half, -half, 0.0],
                ],
                dtype=np.float64,
            )
            t_shelf_tag = self._get_tag_in_shelf_matrix(item)
            corners_in_shelf = (
                tag_corners_3d @ t_shelf_tag[:3, :3].T + t_shelf_tag[:3, 3]
            )
            obj_pts_shelf.append(corners_in_shelf)
            img_pts.append(det.corners_px)
            matched_dets.append(det)

            # 单 Tag PnP 解（用于初值或融合回退）
            ok_single, rvec_s, tvec_s = cv2.solvePnP(
                tag_corners_3d,
                det.corners_px.reshape(-1, 1, 2),
                camera_matrix,
                dist_coeffs,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            if ok_single:
                t_cam_tag = np.eye(4, dtype=np.float64)
                t_cam_tag[:3, :3] = cv2.Rodrigues(rvec_s)[0]
                t_cam_tag[:3, 3] = tvec_s.ravel()
                t_cam_shelf_single = t_cam_tag @ _invert_se3(t_shelf_tag)
                single_tag_poses.append(t_cam_shelf_single)

        if not matched_dets:
            raise RuntimeError("当前图像未检测到 coffee_shelf_layout.yaml 中配置的任何 AprilTag")

        all_obj = np.vstack(obj_pts_shelf).astype(np.float64)
        all_img = np.vstack(img_pts).astype(np.float64).reshape(-1, 1, 2)

        # 多 Tag 联合 PnP（带单 Tag 初值提升迭代收敛稳定性）
        use_guess = len(single_tag_poses) > 0
        if use_guess:
            rot_mean = Rotation.from_matrix([p[:3, :3] for p in single_tag_poses]).mean()
            rvec_init = rot_mean.as_rotvec().reshape(3, 1)
            tvec_init = np.mean([p[:3, 3] for p in single_tag_poses], axis=0).reshape(3, 1)
            ok, rvec, tvec = cv2.solvePnP(
                all_obj,
                all_img,
                camera_matrix,
                dist_coeffs,
                rvec=rvec_init,
                tvec=tvec_init,
                useExtrinsicGuess=True,
                flags=cv2.SOLVEPNP_ITERATIVE,
            )
        else:
            ok, rvec, tvec = cv2.solvePnP(
                all_obj,
                all_img,
                camera_matrix,
                dist_coeffs,
                flags=cv2.SOLVEPNP_ITERATIVE,
            )

        if ok:
            t_cam_shelf = np.eye(4, dtype=np.float64)
            t_cam_shelf[:3, :3] = cv2.Rodrigues(rvec)[0]
            t_cam_shelf[:3, 3] = tvec.ravel()
        elif single_tag_poses:
            rot_mean = Rotation.from_matrix([p[:3, :3] for p in single_tag_poses]).mean()
            t_mean = np.mean([p[:3, 3] for p in single_tag_poses], axis=0)
            t_cam_shelf = np.eye(4, dtype=np.float64)
            t_cam_shelf[:3, :3] = rot_mean.as_matrix()
            t_cam_shelf[:3, 3] = t_mean
        else:
            raise RuntimeError("AprilTag 货架位姿 PnP 求解失败")

        if pose_refiner is not None:
            t_cam_shelf = pose_refiner(t_cam_shelf, all_obj, all_img, camera_matrix, dist_coeffs)
        return t_cam_shelf, matched_dets

    def lane_front_corners_in_shelf(self, lane_id: str) -> Tuple[np.ndarray, float]:
        """返回指定通道正面 4 角在 shelf_base 下的 3D 坐标（顺时针 TL, TR, BR, BL）与宽高比。"""
        if lane_id not in self.lanes:
            keys = list(self.lanes)
            hint = f"{keys[0]} .. {keys[-1]}" if keys else "无"
            raise KeyError(f"未知通道编号 {lane_id!r}，可选范围：{hint}（共 {len(keys)} 个）")
        lane = self.lanes[lane_id]
        geom = lane["geometry_m"]
        w = float(geom["width_x"])
        h = float(geom["height_z"])
        origin = str(lane.get("origin", "front_bottom_left"))
        if origin != "front_bottom_left":
            raise ValueError(f"仅支持 v2.0 front_bottom_left 通道原点约定，当前为 {origin!r}")

        local_corners = np.array(
            [
                [0.0, 0.0, h],  # TL
                [w, 0.0, h],    # TR
                [w, 0.0, 0.0],  # BR
                [0.0, 0.0, 0.0],  # BL
            ],
            dtype=np.float64,
        )

        pose = lane["pose_in_shelf_base"]
        t_shelf_lane = _xyz_rpy_deg_to_matrix(pose["xyz_m"], pose["rpy_deg"])
        corners_shelf = local_corners @ t_shelf_lane[:3, :3].T + t_shelf_lane[:3, 3]
        return corners_shelf, w / h

    def project_lane_corners(
        self,
        lane_id: str,
        t_cam_shelf: np.ndarray,
        camera_matrix: np.ndarray,
        dist_coeffs: np.ndarray,
    ) -> Tuple[np.ndarray, float]:
        """将指定通道的 4 个正面角点投影到单目 RGB 像素平面（顺时针 TL, TR, BR, BL）。"""
        corners_shelf, aspect_ratio = self.lane_front_corners_in_shelf(lane_id)
        corners_cam = corners_shelf @ t_cam_shelf[:3, :3].T + t_cam_shelf[:3, 3]
        if np.any(corners_cam[:, 2] <= 0.0):
            raise RuntimeError(f"通道 {lane_id} 投影角点位于相机后方（Z <= 0）")
        uv, _ = cv2.projectPoints(
            corners_cam.reshape(-1, 1, 3),
            np.zeros(3, dtype=np.float64),
            np.zeros(3, dtype=np.float64),
            camera_matrix,
            dist_coeffs,
        )
        return uv.reshape(4, 2).astype(np.float32), aspect_ratio

    def locate_and_project_lane(
        self,
        image_bgr: np.ndarray,
        lane_id: str,
        camera_matrix: np.ndarray,
        dist_coeffs: np.ndarray,
        pose_refiner: Optional[Callable[..., np.ndarray]] = None,
    ) -> Tuple[np.ndarray, float, np.ndarray]:
        """AprilTag 端到端定位货架并投影指定通道 4 角，返回 (corners_4x2, aspect_ratio, T_cam_shelf)。"""
        t_cam_shelf, _ = self.locate_shelf_in_camera(
            image_bgr, camera_matrix, dist_coeffs, pose_refiner=pose_refiner
        )
        corners_px, aspect_ratio = self.project_lane_corners(
            lane_id, t_cam_shelf, camera_matrix, dist_coeffs
        )
        return corners_px, aspect_ratio, t_cam_shelf
