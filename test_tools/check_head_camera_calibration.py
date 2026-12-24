#!/usr/bin/env python3
"""用单个 AprilTag 检查头部相机到左臂指尖的标定精度。"""

import argparse
import math
from pathlib import Path
import sys
from time import monotonic

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from rclpy.wait_for_message import wait_for_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "seu_moveit_bringup"))

from grasp_box_vision.shelf_locator import resolve_urdf_fixed_chain, transform_to_matrix
from seu_moveit_bringup import ArmControl
from seu_moveit_bringup.lib.tcp import make_pose


CAMERA_COLOR = "/camera_head_front/color"
DEFAULT_TAG_FAMILY = "tag25h9"
TAG_DICTIONARIES = {
    "tag25h9": cv2.aruco.DICT_APRILTAG_25h9,
    "tag36h11": cv2.aruco.DICT_APRILTAG_36h11,
}


def tag_detector(tag_family):
    dictionary = cv2.aruco.getPredefinedDictionary(TAG_DICTIONARIES[tag_family])
    if hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        return cv2.aruco.ArucoDetector(dictionary, params).detectMarkers

    # 开发容器中的 OpenCV 4.6 使用函数式接口。
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)


def read_target(node, tag_size_m, tag_family=DEFAULT_TAG_FAMILY):
    """从能按拍摄时间查到 TF 的 Tag 图像计算 base_link 下的目标 TCP。"""
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)
    ok, info = wait_for_message(
        CameraInfo, node, f"{CAMERA_COLOR}/camera_info",
        qos_profile=qos_profile_sensor_data, time_to_wait=5.0,
    )
    if not ok:
        raise RuntimeError("等待头部相机 camera_info 超时")

    bridge = CvBridge()
    detect = tag_detector(tag_family)
    camera_matrix = np.asarray(info.k).reshape(3, 3)
    distortion = np.asarray(info.d)
    half = tag_size_m / 2.0
    # 左上、右上、右下、左下。Tag 的 +Y 向上，+Z 指向印刷面外侧。
    tag_corners = np.array([
        [-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0],
    ])
    observation = Future()
    frames = 0
    detected_id = None
    tf_error = None

    def on_image(image):
        nonlocal frames, detected_id
        if observation.done():
            return
        frames += 1
        gray = bridge.imgmsg_to_cv2(image, desired_encoding="mono8")
        corners, ids, _ = detect(gray)
        if ids is None:
            return
        detected_id = int(ids[0, 0])
        ok, rvec, tvec = cv2.solvePnP(tag_corners, corners[0], camera_matrix, distortion)
        if ok:
            camera_from_tag = np.eye(4)
            camera_from_tag[:3, :3] = cv2.Rodrigues(rvec)[0]
            camera_from_tag[:3, 3] = tvec.ravel()
            observation.set_result((image.header, detected_id, camera_from_tag))

    anchor, anchor_from_camera = resolve_urdf_fixed_chain(node, info.header.frame_id)
    image_sub = node.create_subscription(
        Image, f"{CAMERA_COLOR}/image_raw", on_image, qos_profile_sensor_data,
    )
    deadline = monotonic() + 10.0
    tf = None
    try:
        while rclpy.ok() and (remaining := deadline - monotonic()) > 0:
            rclpy.spin_until_future_complete(node, observation, timeout_sec=remaining)
            if not observation.done():
                break
            header, tag_id, camera_from_tag = observation.result()
            stamp = Time.from_msg(header.stamp)
            transform = tf_buffer.wait_for_transform_async("base_link", anchor, stamp)
            rclpy.spin_until_future_complete(node, transform, timeout_sec=0.3)
            if transform.done():
                tf = transform.result().transform
                break
            # 启动时图像可能早于 TF 缓存的起点，继续取下一帧。
            tf_error = tf_buffer.can_transform("base_link", anchor, stamp, return_debug_tuple=True)[1]
            transform.cancel()
            observation = Future()
    finally:
        node.destroy_subscription(image_sub)
        tf_listener.unregister()
    if tf is None:
        if frames == 0:
            raise RuntimeError(f"10 秒内未收到 {CAMERA_COLOR}/image_raw 图像")
        if detected_id is None:
            raise RuntimeError(f"检查了 {frames} 帧头部图像，未识别到 {tag_family}")
        if tf_error is None:
            raise RuntimeError(f"已识别 {tag_family} ID {detected_id}，但未能解算标签位姿")
        raise RuntimeError(f"已解算 {tag_family} ID {tag_id} 的位姿，图像时刻的 TF 查询失败：{tf_error}")

    p, q = tf.translation, tf.rotation
    base_from_camera = transform_to_matrix([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]) @ anchor_from_camera
    # 指尖停在 Tag 外侧 5 cm，TCP +X 指向 Tag 中心。
    tag_from_tcp = np.array([
        [0, -1, 0, 0],
        [0, 0, 1, 0],
        [-1, 0, 0, 0.05],
        [0, 0, 0, 1],
    ])
    base_from_tcp = base_from_camera @ camera_from_tag @ tag_from_tcp
    # 标签倒贴时绕指尖前向轴转 180°，让夹爪 +Z 朝上，避免翻腕。
    if base_from_tcp[2, 2] < 0:
        base_from_tcp[:3, 1:3] *= -1
    target = PoseStamped()
    target.header.frame_id = "base_link"
    target.pose = make_pose(base_from_tcp[:3, 3], Rotation.from_matrix(base_from_tcp[:3, :3]))
    return tag_id, target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag-size-m", type=float, required=True, help="Tag 黑框外边长（米）")
    parser.add_argument("--tag-family", choices=TAG_DICTIONARIES, default=DEFAULT_TAG_FAMILY,
                        help="标签字典，默认 %(default)s")
    parser.add_argument("--execute", action="store_true", help="执行已规划的 TCP 轨迹，默认仅规划")
    parser.add_argument("--sdk-server", default="localhost:50051")
    args = parser.parse_args()
    if not math.isfinite(args.tag_size_m) or args.tag_size_m <= 0:
        parser.error("--tag-size-m 必须为正数")

    rclpy.init(args=[])
    try:
        node = rclpy.create_node("head_camera_calibration_test")
        try:
            tag_id, target = read_target(node, args.tag_size_m, args.tag_family)
        finally:
            node.destroy_node()

        p, q = target.pose.position, target.pose.orientation
        print(
            f"Tag {tag_id} 左臂 TCP 目标（base_link）"
            f" xyz=({p.x:.4f}, {p.y:.4f}, {p.z:.4f}) m"
            f" quat=({q.x:.4f}, {q.y:.4f}, {q.z:.4f}, {q.w:.4f})",
            flush=True,
        )
        with ArmControl(sdk_server=args.sdk_server) as controller:
            plan = controller.plan_j("left", target, velocity=0.08, acceleration=0.08)
            print(f"左臂 TCP 位姿规划成功，{len(plan.joint_trajectory.points)} 个轨迹点")
            if args.execute:
                controller.execute(plan).wait()
                print("左臂执行完成")
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as exc:
        raise SystemExit(str(exc)) from None
