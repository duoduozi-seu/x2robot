"""按订单顺序将盒子放到桌面标注点。"""

from dataclasses import replace
import logging

import numpy as np
from scipy.spatial.transform import Rotation

from grasp_box_geometry.pose_builder import Pose6D
from grasp_box_vision.camera_capture import HeadCameraCapture
from grasp_box_vision.shelf_locator import ShelfLocator, lookup_base_from_rgb_camera
from grasp_box_vision.shelf_pose_refiner import make_vertical_4dof_refiner


def get_place_pose(cfg, calibration, item_index: int) -> Pose6D:
    """到站后重新定位货架，按桌面坐标和放手高度生成水平 TCP 位姿。"""
    locator = ShelfLocator(cfg["lane_warp"]["shelf_layout_file"])
    table = locator.layout["table"]
    point = table["points"][item_index - 1]

    cam = cfg["camera"]
    with HeadCameraCapture.from_config(cam, calibration) as camera:
        # 放置只用 RGB 定位 AprilTag，无需采集双目。
        rgb, _, _ = camera._grab_rgb()
    base_cam = lookup_base_from_rgb_camera(
        cam["base_frame"], cam["rgb_optical_frame"], cam["tf_timeout_sec"]
    )
    cam_shelf, _ = locator.locate_shelf_in_camera(
        rgb, calibration.rgb.camera_matrix, calibration.rgb.distortion_coefficients,
        pose_refiner=make_vertical_4dof_refiner(base_cam),
    )
    base_shelf = base_cam @ cam_shelf
    origin = (base_shelf @ [*table["origin_xyz_m"], 1])[:3]
    shelf_yaw = np.degrees(np.arctan2(base_shelf[1, 0], base_shelf[0, 0]))
    table_yaw = shelf_yaw + table["yaw_deg"]
    offset = [point["x_m"], point["y_m"], table["height_m"]]
    position = origin + Rotation.from_euler("z", table_yaw, degrees=True).apply(offset)
    rotation = Rotation.from_euler("z", table_yaw + point["yaw_deg"], degrees=True)
    return Pose6D.from_pos_rot(position, rotation.as_matrix())


def place(cfg, calibration, executor, arm, item_index: int) -> None:
    import time

    if executor.control is None:
        executor.open()
    current = executor.control.read_tcp(arm, frame="base_link").pose
    p, q = current.position, current.orientation
    target = Pose6D(p.x + 0.20, p.y, p.z, q.x, q.y, q.z, q.w)
    plan = executor.plan(arm, [("MoveJ", "place", target)])
    executor.execute(plan)
    time.sleep(1.0)
    executor.go_home(arm)

    # target = get_place_pose(cfg, calibration, item_index)
    # for step in range(5):
    #     pose = replace(target, z=target.z + step * 0.02)
    #     try:
    #         plan = executor.plan(arm, [("MoveJ", "place", pose)])
    #     except RuntimeError:
    #         continue
    #     executor.execute(plan)
    #     # TODO: 关闭气泵松手
    #     executor.go_home(arm)
    #     return
    #
    # logging.warning("放置点 %d 提高 8 cm 后仍不可达，保持 homing，松手待接入", item_index)
    # TODO: 关闭气泵松手
