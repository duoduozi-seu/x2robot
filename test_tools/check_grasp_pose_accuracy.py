#!/usr/bin/env python3
"""用头部实时 RGB 中的单个 AprilTag，与已保存的盒面中心和入盒法线比较。

Tag 平贴在同一盒面的中心，测量期间保持盒子和底盘位置一致。
例：/usr/bin/python3 test_tools/check_grasp_pose_accuracy.py \
    debug_dumps/shelf_dry_01 --tag-size-m 0.05
"""

import argparse
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from grasp_box_vision.shelf_locator import (
    APRILTAG_CV2_DICT_MAP,
    resolve_urdf_fixed_chain,
    transform_to_matrix,
)

RGB_TOPIC = "/camera_head_front/color"


def read_rgb():
    """读取一帧头部 RGB、CameraInfo 和该帧时刻的 base_link 外参。"""
    rclpy.init(args=[])
    node = rclpy.create_node("grasp_pose_accuracy")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    messages = {}
    node.create_subscription(CameraInfo, RGB_TOPIC + "/camera_info",
                             lambda msg: messages.update(info=msg), qos_profile_sensor_data)
    node.create_subscription(Image, RGB_TOPIC + "/image_raw",
                             lambda msg: messages.update(image=msg), qos_profile_sensor_data)
    anchor, anchor_from_camera = None, None
    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if "info" not in messages or "image" not in messages:
                continue
            image = messages["image"]
            if anchor is None:
                anchor, anchor_from_camera = resolve_urdf_fixed_chain(node, image.header.frame_id)
            stamp = Time.from_msg(image.header.stamp)
            if not buffer.can_transform("base_link", anchor, stamp):
                continue
            transform = buffer.lookup_transform("base_link", anchor, stamp).transform
            position, rotation = transform.translation, transform.rotation
            base_from_camera = transform_to_matrix(
                [position.x, position.y, position.z],
                [rotation.x, rotation.y, rotation.z, rotation.w],
            ) @ anchor_from_camera
            rgb = CvBridge().imgmsg_to_cv2(image, desired_encoding="bgr8")
            info = messages["info"]
            intrinsics = np.asarray(info.k).reshape(3, 3)
            return rgb, intrinsics, np.asarray(info.d), base_from_camera
        raise RuntimeError("5 秒内未收到头部 RGB、CameraInfo 或图像时刻的 base_link TF")
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


def estimate_tag_plane(rgb, intrinsics, distortion, base_from_camera, tag_size_m, family):
    dictionary = cv2.aruco.getPredefinedDictionary(APRILTAG_CV2_DICT_MAP[family])
    if hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
    else:
        params = cv2.aruco.DetectorParameters_create()
    # 小 Tag 的通用 SUBPIX 搜索窗口容易吸附到周边纹理，改用 AprilTag 边缘细化。
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    corners_px, ids, _ = cv2.aruco.detectMarkers(rgb, dictionary, parameters=params)
    count = 0 if ids is None else len(ids)
    if count != 1:
        raise RuntimeError(f"需要画面中有一个 {family}，本帧检测到 {count} 个")
    observed = corners_px[0].reshape(4, 2)
    half = tag_size_m / 2
    # IPPE_SQUARE 要求此角点顺序；Tag +Z 朝印刷面外侧。
    corners = np.array([[-half, half, 0], [half, half, 0],
                        [half, -half, 0], [-half, -half, 0]], dtype=np.float64)
    ok, rvec, tvec = cv2.solvePnP(corners, observed, intrinsics, distortion,
                                 flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        raise RuntimeError("AprilTag 位姿解算失败")
    projected = cv2.projectPoints(corners, rvec, tvec, intrinsics, distortion)[0].reshape(4, 2)
    residual_px = np.sqrt(np.mean(np.sum((projected - observed) ** 2, axis=1)))
    sides_px = np.linalg.norm(np.roll(observed, -1, axis=0) - observed, axis=1)
    print(f"Tag 边长 {sides_px.min():.1f}～{sides_px.max():.1f} px，PnP 重投影 RMS = {residual_px:.3f} px")
    camera_from_tag = cv2.Rodrigues(rvec)[0]
    center = base_from_camera[:3, :3] @ tvec.ravel() + base_from_camera[:3, 3]
    normal_cam = camera_from_tag[:, 2]
    # 与记录里的 n_in_base 一致，法向量朝盒内、远离相机。
    if np.dot(normal_cam, tvec.ravel()) < 0:
        normal_cam = -normal_cam
    normal = base_from_camera[:3, :3] @ normal_cam
    return int(ids[0, 0]), center, normal / np.linalg.norm(normal)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("debug_dir", type=Path, help="含 result_summary.json 的记录目录")
    parser.add_argument("--tag-size-m", type=float, required=True, help="Tag 黑框外边长，单位 m")
    parser.add_argument("--tag-family", choices=APRILTAG_CV2_DICT_MAP, default="tag25h9")
    args = parser.parse_args()
    if not math.isfinite(args.tag_size_m) or args.tag_size_m <= 0:
        parser.error("--tag-size-m 必须为有限正数")
    summary = json.loads((args.debug_dir / "result_summary.json").read_text(encoding="utf-8"))
    plan = summary["grasp_plan"]
    saved_center = np.asarray(plan["p_front_base"])
    saved_normal = np.asarray(plan["n_in_base"])

    rgb, intrinsics, distortion, base_from_camera = read_rgb()
    tag_id, center, normal = estimate_tag_plane(
        rgb, intrinsics, distortion, base_from_camera, args.tag_size_m, args.tag_family,
    )
    delta_mm = (saved_center - center) * 1000
    cosine = np.dot(saved_normal, normal) / np.linalg.norm(saved_normal)
    angle_deg = math.degrees(math.acos(float(np.clip(cosine, -1, 1))))
    print(f"记录 {args.debug_dir}，实时 {args.tag_family} ID {tag_id}，坐标系 base_link")
    print(f"记录平面中心 xyz (m) = {saved_center.round(6).tolist()}")
    print(f"Tag 参考中心 xyz (m) = {center.round(6).tolist()}")
    print("位置误差 = 记录中心 − Tag 中心")
    print(f"Δx = {delta_mm[0]:+.3f} mm，Δy = {delta_mm[1]:+.3f} mm，Δz = {delta_mm[2]:+.3f} mm")
    print(f"三维距离误差 = {np.linalg.norm(delta_mm):.3f} mm")
    print(f"记录入盒单位法线 = {saved_normal.round(6).tolist()}")
    print(f"Tag 参考入盒单位法线 = {normal.round(6).tolist()}")
    print(f"法线夹角误差 = {angle_deg:.3f}°")


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as exc:
        raise SystemExit(str(exc)) from None
