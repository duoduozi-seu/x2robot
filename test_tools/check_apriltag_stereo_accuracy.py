#!/usr/bin/env python3
"""按回车采集，拍满后比较 FoundationStereo、RGB PnP 和头部 RGB-D 的标签中心。

在 grasp_box 目录运行 /usr/bin/python3 test_tools/check_apriltag_stereo_accuracy.py
可加 --compare config/head_camera_calibration.yaml.20261224.disabled 对照另一套标定。
RGB-D 仅提供独立的中心深度参考。法线夹角仍只比较 FoundationStereo 与 PnP。
保持头部和标签静止直到每次保存完成。只采图和查询 TF，不控制机器人。
"""

import argparse
from collections import deque
from contextlib import contextmanager, ExitStack
import csv
import json
from pathlib import Path
import shutil
import sys
from threading import Condition, Thread

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from grasp_box_geometry import fit_front_plane, render_disparity_colormap
from grasp_box_remote import DualRemoteClient, generate_request_id
from grasp_box_vision import (
    FisheyeStereoRectifier, HeadCameraCapture, load_head_camera_calibration,
    lookup_base_from_rgb_camera,
)
from grasp_box_vision.shelf_locator import transform_to_matrix

TAG_ID = 9
TAG_SIZE_M = 0.050  # tag25h9 黑框外边长
METRICS = ("dx_mm", "dy_mm", "dz_mm", "distance_mm", "normal_deg")
DEPTH_TOPIC = "/camera_head_front/depth"
DEPTH_METRICS = tuple(prefix + key for prefix in ("rgbd_pnp_", "fs_rgbd_") for key in METRICS[:4])


def save_json(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False,
                               default=lambda value: value.tolist()), encoding="utf-8")


def save_image(path, image):
    if image is None or not cv2.imwrite(str(path), image):
        raise OSError(f"保存图像失败 {path}")


def read_image(path):
    image = cv2.imread(str(path))
    if image is None:
        raise OSError(f"读取图像失败 {path}")
    return image


def ask_count():
    while True:
        try:
            count = int(input("请输入测试位置数 N（正整数）> "))
            if count > 0:
                return count
        except ValueError:
            pass
        print("请输入大于 0 的整数。")


def stamp_s(msg):
    stamp = msg.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


@contextmanager
def depth_reader(rgb_frame):
    """缓存原生深度帧。SDK 返回 RGB 时，曝光时间最接近的深度帧可能已经过去。"""
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer

    frames = deque(maxlen=30)
    infos = deque(maxlen=30)
    changed = Condition()
    bridge = CvBridge()

    def receive(queue, msg):
        with changed:
            queue.append(msg)
            changed.notify_all()

    def camera_tf(msg):
        # EX001 的 URDF 和 Orbbec 驱动都发布同名光学系。只有驱动直接发布
        # depth_frame -> color_frame，单独读取这条链，避免接收顺序改变外参。
        for tr in msg.transforms:
            if tr.header.frame_id == "camera_head_front_depth_frame" or (
                    tr.header.frame_id == "camera_head_front_color_frame"
                    and tr.child_frame_id == rgb_frame):
                buffer.set_transform_static(tr, "head_rgbd")

    def nearest(rgb_stamp):
        with changed:
            changed.wait_for(lambda: frames and infos and stamp_s(frames[-1]) >= rgb_stamp,
                             timeout=1.0)
            if not frames or not infos:
                raise TimeoutError(f"没有收到 {DEPTH_TOPIC} 的深度图和 CameraInfo")
            msg = min(frames, key=lambda m: abs(stamp_s(m) - rgb_stamp))
            info = min(infos, key=lambda m: abs(stamp_s(m) - stamp_s(msg)))
        src = msg.header.frame_id
        if (src != info.header.frame_id or (msg.width, msg.height) != (info.width, info.height)
                or info.k[0] <= 0 or info.k[4] <= 0):
            raise ValueError("深度图与深度 CameraInfo 不匹配或内参无效")
        scale = {"16UC1": 0.001, "32FC1": 1.0}.get(msg.encoding)
        if scale is None:
            raise ValueError(f"未知深度单位 {msg.encoding}")
        # 用相机驱动发布的光学系 TF，不能把未配准的深度图按 RGB 比例缩放。
        if not buffer.can_transform(rgb_frame, src, Time()):
            raise ValueError(f"缺少头部 RGB-D 驱动静态外参 {rgb_frame} ← {src}")
        tf = buffer.lookup_transform(rgb_frame, src, Time()).transform
        p, q = tf.translation, tf.rotation
        meta = dict(topic=DEPTH_TOPIC + "/image_raw", stamp=stamp_s(msg),
                    rgb_skew_ms=abs(stamp_s(msg) - rgb_stamp) * 1000,
                    encoding=msg.encoding, unit_m=scale, frame=src, rgb_frame=rgb_frame,
                    width=msg.width, height=msg.height, info_stamp=stamp_s(info),
                    K=np.array(info.k).reshape(3, 3), D=list(info.d), model=info.distortion_model,
                    rgb_from_depth=transform_to_matrix([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]))
        return bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough"), meta

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    with ExitStack() as cleanup:
        if not rclpy.ok():
            rclpy.init(args=[])
            cleanup.callback(rclpy.try_shutdown)
        node = rclpy.create_node("apriltag_depth_reader")
        cleanup.callback(node.destroy_node)
        buffer = Buffer()
        node.create_subscription(TFMessage, "/tf_static", camera_tf,
                                 QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(Image, DEPTH_TOPIC + "/image_raw",
                                 lambda msg: receive(frames, msg), qos_profile_sensor_data)
        node.create_subscription(CameraInfo, DEPTH_TOPIC + "/camera_info",
                                 lambda msg: receive(infos, msg), qos_profile_sensor_data)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        thread = Thread(target=spin, name="rgbd-depth")
        thread.start()
        cleanup.callback(thread.join)
        cleanup.callback(executor.shutdown)
        with changed:
            if not changed.wait_for(lambda: frames and infos, timeout=5.0):
                raise TimeoutError(f"5 秒内未收到 {DEPTH_TOPIC} 图像或内参，请检查 ROS 2")
        yield nearest


def capture_all(run, count, camera_cfg, cal):
    """每次回车只取一组，立即落盘。整批使用同一坐标系统计。"""
    base = camera_cfg.get("base_frame", "base_link")
    samples = []
    use_tf = True
    print("请放好 50 mm 的 tag25h9 ID 9，保持头部和标签静止至保存完成。")
    with (depth_reader(cal.rgb_optical_frame) as get_depth,
          HeadCameraCapture.from_config(camera_cfg, calibration=cal) as camera):
        while len(samples) < count:
            number = len(samples) + 1
            if input(f"[{number}/{count}] 按回车采集 > ").strip():
                continue
            try:
                bundle = camera.capture_bundle()
                raw_depth, depth_meta = get_depth(bundle.rgb_stamp)
                depth_skew = depth_meta["rgb_skew_ms"]
                if depth_skew > camera.max_sync_skew_ms:
                    raise ValueError(f"RGB 与 D 时间差 {depth_skew:.1f} ms 超限")
            except Exception as exc:
                print(f"采集失败，位置编号未增加，请重试。{exc}")
                continue
            folder = run / f"{number:03d}"
            folder.mkdir()
            np.save(folder / "rgbd_raw.npy", raw_depth)
            for name in ("orig_rgb", "left_raw", "right_raw", "left_rect", "right_rect"):
                save_image(folder / f"{name}.png", getattr(bundle, name))
            meta = {k: getattr(bundle, k) for k in (
                "capture_stamp", "rgb_stamp", "stereo_stamp", "sync_skew_ms",
                "rgb_backend", "stereo_backend",
            )}
            meta["rgbd"] = depth_meta
            meta["T_base_cam"] = None
            if use_tf:
                try:
                    meta["T_base_cam"] = lookup_base_from_rgb_camera(
                        base_frame=base,
                        rgb_optical_frame=camera_cfg.get("rgb_optical_frame", cal.rgb_optical_frame),
                        timeout_sec=camera_cfg.get("tf_timeout_sec", 3.0),
                    )
                except Exception as exc:
                    use_tf = False
                    meta["tf_error"] = str(exc)
                    print(f"TF 不可用，整批 XYZ 将统一使用 RGB 光学坐标系。{exc}")
            save_json(folder / "capture.json", meta)
            samples.append((folder, meta))
            skew = bundle.sync_skew_ms
            warning = "（超过配置阈值，请检查是否有移动）" if skew > camera.max_sync_skew_ms else ""
            print(f"已保存 {folder.name}，RGB 与 D 时间差 {depth_skew:.1f} ms，"
                  f"RGB 与双目时间差 {skew:.1f} ms{warning}")
    return samples, base if use_tf else cal.rgb_optical_frame


def detect_tag(image, name, output, correction_bits=0):
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_25h9)
    # 小尺寸左目标签允许纠错。仍要求唯一的 ID 9，RGB 保持严格解码。
    dictionary.maxCorrectionBits = correction_bits
    if hasattr(aruco, "ArucoDetector"):
        params = aruco.DetectorParameters()
    else:
        params = aruco.DetectorParameters_create()
    params.cornerRefinementMethod = aruco.CORNER_REFINE_APRILTAG
    params.errorCorrectionRate = 1.0
    if hasattr(aruco, "ArucoDetector"):
        corners, ids, _ = aruco.ArucoDetector(dictionary, params).detectMarkers(image)
    else:
        corners, ids, _ = aruco.detectMarkers(image, dictionary, parameters=params)
    found = [] if ids is None else ids.ravel().tolist()
    if found.count(TAG_ID) != 1:
        raise ValueError(f"{name} 需要唯一的 ID {TAG_ID}，检测到 {found}")
    observed = corners[found.index(TAG_ID)].reshape(4, 2)
    overlay = image.copy()
    aruco.drawDetectedMarkers(overlay, corners, ids)
    save_image(output / f"tag_{name}.png", overlay)
    return observed


def rgb_pose(corners, rgb):
    # 沿用 check_grasp_pose_accuracy.py 的 IPPE_SQUARE 角点顺序和入盒法线方向。
    obj = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]]) * (TAG_SIZE_M / 2)
    k, dist = rgb.camera_matrix, rgb.distortion_coefficients
    ok, rvec, tvec = cv2.solvePnP(obj, corners, k, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok or not np.isfinite([rvec, tvec]).all() or tvec[2, 0] <= 0:
        raise ValueError("RGB AprilTag PnP 解算失败")
    center = tvec.ravel()
    normal = cv2.Rodrigues(rvec)[0][:, 2]
    if normal @ center < 0:
        normal = -normal
    projected = cv2.projectPoints(obj, rvec, tvec, k, dist)[0].reshape(4, 2)
    rms = np.sqrt(np.mean(np.sum((projected - corners) ** 2, axis=1)))
    return center, normal, rms


def rgbd_center(corners, rgb, raw, meta, geometry):
    """RGB 四角只决定中心射线。唯一的距离来源是投影到中心附近的原生 D 像素。"""
    if raw.shape != (meta["height"], meta["width"]):
        raise ValueError("D 尺寸与 CameraInfo 不符")
    # 透视中心要在去畸变后求，禁止用 PnP 或双目距离来选择深度点。
    uv = cv2.undistortPoints(corners.astype(np.float64).reshape(-1, 1, 2),
                             rgb.camera_matrix, rgb.distortion_coefficients).reshape(4, 2)
    rays = np.column_stack((uv, np.ones(4)))
    ray = np.cross(np.cross(rays[0], rays[2]), np.cross(rays[1], rays[3]))
    if abs(ray[2]) < 1e-12:
        raise ValueError("RGB 标签对角线交点无效")
    ray /= ray[2]
    focal = rgb.camera_matrix.diagonal()[:2]
    polygon = ((uv - ray[:2]) * focal).astype(np.float32)
    inner_radius = 0.6 * cv2.pointPolygonTest(polygon, (0., 0.), True)

    depth = raw.astype(np.float64) * meta["unit_m"]
    v, u = np.nonzero(np.isfinite(depth) & (depth >= geometry["min_depth_m"])
                      & (depth <= geometry["max_depth_m"]))
    if not len(u):
        raise ValueError("D 没有有效深度")
    if meta["model"] not in ("plumb_bob", "rational_polynomial"):
        raise ValueError(f"不支持的深度畸变模型 {meta['model']}")
    pixels = np.column_stack((u, v)).astype(np.float64)
    xy = cv2.undistortPoints(pixels.reshape(-1, 1, 2), np.asarray(meta["K"]),
                             np.asarray(meta["D"], dtype=np.float64)).reshape(-1, 2)
    xyz = np.column_stack((xy, np.ones(len(u)))) * depth[v, u, None]
    tf = np.asarray(meta["rgb_from_depth"])
    points = xyz @ tf[:3, :3].T + tf[:3, 3]
    offsets = (points[:, :2] / points[:, 2:] - ray[:2]) * focal
    distance = np.linalg.norm(offsets, axis=1)
    radius = min(5.5, inner_radius)
    indices = np.flatnonzero((points[:, 2] > 0) & (distance <= radius))
    # 黑色印刷区域可能无返回值。只允许在标签内部扩大一次，并标记邻域估计。
    expanded = len(indices) < 5 or distance[indices].min() > 2.5
    if expanded:
        radius = min(10., inner_radius)
        indices = np.flatnonzero((points[:, 2] > 0) & (distance <= radius))
    if len(indices) < 5:
        raise ValueError(f"标签中心附近 D 有效点不足，仅 {len(indices)} 个")
    # 中心附近小圆内做中值抗离群。深度空洞、边界跳变不能用其他方法补值。
    z = points[indices, 2]
    keep = np.abs(z - np.median(z)) <= 0.015
    if keep.sum() < max(5, 0.7 * len(z)) or distance[indices[keep]].min() > 6.0:
        raise ValueError("标签中心深度空洞或跨越深度边界")
    center_z = float(np.median(z[keep]))
    stats = dict(center_ray_rgb=ray, radius_px=radius, z_rgb_m=center_z, expanded=expanded,
                 nearest_px=distance[indices[keep]].min(),
                 depth_uv=pixels[indices[keep]].astype(int), total=len(z),
                 mad_mm=float(np.median(abs(z[keep] - center_z)) * 1000))
    return ray * center_z, stats


def position_errors(delta_m, prefix=""):
    delta = 1000 * delta_m
    return dict(zip((prefix + key for key in METRICS[:4]), [*delta, np.linalg.norm(delta)]))


def stereo_pose(corners, disparity, cal, geometry, output, result):
    """仅使用左图角点和视差，避免用 RGB 参考中心约束双目中心。"""
    rect = cal.rectification
    xyz = cv2.reprojectImageTo3D(disparity.astype(np.float32), rect.Q)
    z = xyz[:, :, 2]
    valid = np.isfinite(xyz).all(axis=2) & (disparity > 0)
    np.save(output / "depth_left_m.npy", np.where(valid, z, np.nan))
    mask = np.zeros(disparity.shape, np.uint8)
    cv2.fillConvexPoly(mask, np.rint(corners * 256).astype(np.int32), 255, shift=8)
    radius = int(geometry["mask_erode_px"])
    if radius > 0:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1,) * 2)
        mask = cv2.erode(mask, kernel)
    valid &= (z >= geometry["min_depth_m"]) & (z <= geometry["max_depth_m"])
    mask[~valid] = 0
    save_image(output / "tag_mask_left.png", mask)
    v, u = np.nonzero(mask)
    if len(u) < geometry["min_inliers"]:
        raise ValueError(f"标签内有效深度点不足，仅 {len(u)} 个")
    options = {key: geometry[key] for key in (
        "depth_mad_k", "ransac_distance_threshold_m", "ransac_max_iterations",
        "ransac_seed", "min_inliers", "min_inlier_ratio",
    )}
    fit = fit_front_plane(xyz[v, u], np.column_stack((u, v)), mask, **options)
    # 对角线交点为透视投影后的标签中心。对应射线与拟合平面的交点给出三维中心。
    rays = np.linalg.solve(rect.P_left[:, :3], np.column_stack((corners, np.ones(4))).T).T
    ray = np.cross(np.cross(rays[0], rays[2]), np.cross(rays[1], rays[3]))
    ray /= np.linalg.norm(ray)
    denom = fit.normal_cam @ ray
    if not np.isfinite(denom) or abs(denom) < 1e-8:
        raise ValueError("标签中心射线与平面无有效交点")
    center = ray * (-fit.plane_d / denom)
    if not geometry["min_depth_m"] <= center[2] <= geometry["max_depth_m"]:
        raise ValueError("标签中心深度超出有效范围")
    result["plane_rectified_left"] = dict(
        center_m=center, normal=fit.normal_cam, plane_d=fit.plane_d,
        inliers=fit.inlier_count, total=fit.total_points, rms_mm=fit.rms_residual_m * 1000,
    )
    trans = cal.rgb_from_rectified_left
    return trans[:3, :3] @ center + trans[:3, 3], trans[:3, :3] @ fit.normal_cam


def evaluate(folder, output, cal, rectifier, geometry, client, transform, result, depth_meta):
    if rectifier is None:
        left, right = (read_image(folder / f"{eye}_rect.png") for eye in ("left", "right"))
    else:
        # 对照标定必须从原始鱼眼图重新校正并重新推理，不能套用第一套标定的视差。
        left, right = rectifier.rectify(read_image(folder / "left_raw.png"),
                                        read_image(folder / "right_raw.png"))
        save_image(output / "left_rect.png", left)
        save_image(output / "right_rect.png", right)
    rgb = read_image(folder / "orig_rgb.png")
    result["rgb_corners_px"] = detect_tag(rgb, "rgb", output)
    ref, ref_n, rms = rgb_pose(result["rgb_corners_px"], cal.rgb)
    result["pnp_rms_px"] = rms
    rotation, offset = transform[:3, :3], transform[:3, 3]
    result["rgb_pnp"] = dict(center_m=rotation @ ref + offset, normal=rotation @ ref_n)
    try:
        raw = np.load(folder / "rgbd_raw.npy", allow_pickle=False)
        d_center, stats = rgbd_center(result["rgb_corners_px"], cal.rgb, raw, depth_meta, geometry)
        result["rgbd"] = dict(center_m=rotation @ d_center + offset, **stats)
        result["rgbd_errors"] = position_errors(rotation @ (d_center - ref), "rgbd_pnp_")
    except (ValueError, OSError, cv2.error) as exc:
        result["rgbd_error"] = str(exc)
        d_center = None
    result["left_corners_px"] = detect_tag(left, "left", output, correction_bits=3)
    response = client.request_disparity(left, right, request_id=result["request_id"], save_debug=False)
    result["stereo_response"] = {k: v for k, v in response.raw_json.items()
                                 if k != "disparity_lz4_b64"}
    if not response.ok or response.request_id != result["request_id"]:
        raise RuntimeError("视差服务失败或返回的请求编号不匹配")
    disp = response.disparity
    np.save(output / "disparity_f16.npy", disp)
    save_image(output / "disparity_vis.png", render_disparity_colormap(disp))
    point, normal = stereo_pose(result["left_corners_px"], disp, cal, geometry, output, result)
    result["foundation_stereo"] = dict(center_m=rotation @ point + offset, normal=rotation @ normal)
    if d_center is not None:
        result["rgbd_errors"].update(position_errors(rotation @ (point - d_center), "fs_rgbd_"))
    angle = np.degrees(np.arctan2(np.linalg.norm(np.cross(normal, ref_n)), normal @ ref_n))
    return dict(**position_errors(rotation @ (point - ref)), normal_deg=angle)


def report(rows, name, frame):
    lines = [f"{name}  |  {frame}"]

    def line(label, x, y, z, distance, angle=None):
        s = f"{label:>4}  {x:+9.3f}  {y:+9.3f}  {z:+9.3f}  {distance:13.3f}"
        return s if angle is None else s + f"  {angle:12.3f}"

    for title, keys in (("FoundationStereo − RGB PnP", METRICS),
                        ("RGB-D − RGB PnP", DEPTH_METRICS[:4]),
                        ("FoundationStereo − RGB-D", DEPTH_METRICS[4:])):
        valid = [row for row in rows if keys[-1] in row]
        lines.append(f"\n{title}  |  有效 {len(valid)}/{len(rows)}")
        lines.append("位置     ΔX (mm)    ΔY (mm)    ΔZ (mm)   三维距离 (mm)"
                     + ("   法线夹角 (°)" if keys == METRICS else ""))
        for row in rows:
            if keys[-1] in row:
                suffix = "  *" if keys != METRICS and row["rgbd_expanded"] else ""
                lines.append(line(row["sample"], *(row[k] for k in keys)) + suffix)
            else:
                reason = row.get("rgbd_error") if keys != METRICS else None
                lines.append(f"{row['sample']:>4}  无效  {reason or row['error']}")
        if valid:
            values = np.array([[row[k] for k in keys] for row in valid])
            lines.append(line("Mean", *values.mean(axis=0)))
    if any(row["rgbd_expanded"] for row in rows):
        lines.append("* 中心深度稀疏，使用标签内扩大邻域的深度中位数，计入均值。")
    return "\n".join(lines)


def process(run, samples, frame, configs, cfg):
    reports = []
    failures = 0
    with DualRemoteClient.from_config(cfg["remote"]) as client, \
            (run / "errors.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=[
            "calibration", "sample", "frame", *METRICS, "error", *DEPTH_METRICS,
            "rgbd_error", "rgbd_expanded", "rgbd_skew_ms", "stereo_skew_ms",
        ])
        writer.writeheader()
        for label, source, cal in configs:
            rectifier = None if label == "current" else FisheyeStereoRectifier(cal)
            rows = []
            for folder, meta in samples:
                print(f"正在计算 {label} {folder.name}/{len(samples)} ...", flush=True)
                output = folder if rectifier is None else folder / label
                output.mkdir(exist_ok=True)
                transform = (np.eye(4) if frame == cal.rgb_optical_frame
                             else np.asarray(meta["T_base_cam"]))
                row = dict(calibration=label, sample=folder.name, frame=frame, error="",
                           rgbd_skew_ms=meta["rgbd"]["rgb_skew_ms"], stereo_skew_ms=meta["sync_skew_ms"])
                result = dict(request_id=f"{run.name}_{folder.name}_{label}", frame=frame,
                              T_base_cam=meta["T_base_cam"], calibration=str(source),
                              tag_family="tag25h9", tag_id=TAG_ID, tag_size_m=TAG_SIZE_M)
                try:
                    metrics = evaluate(folder, output, cal, rectifier, cfg["geometry"],
                                       client, transform, result, meta["rgbd"])
                    result["errors"] = metrics
                    row.update(metrics)
                except Exception as exc:
                    row["error"] = result["error"] = f"{type(exc).__name__} {exc}"
                    failures += 1
                    print(f"位置 {folder.name} 失败，继续下一组。{row['error']}")
                row.update(result.get("rgbd_errors", {}))
                row["rgbd_error"] = result.get("rgbd_error", "")
                row["rgbd_expanded"] = result.get("rgbd", {}).get("expanded", "")
                save_json(output / "result_summary.json", result)
                writer.writerow(row)
                stream.flush()
                rows.append(row)
            reports.append(report(rows, f"{label}  {source.name}", frame))
    text = "\n\n".join(reports)
    (run / "errors.txt").write_text(text + "\n", encoding="utf-8")
    print(f"\n{text}\n\n数据和误差表已保存到 {run}")
    return 1 if failures else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--compare", type=Path, help="可选的第二套标定 YAML，相对路径从 grasp_box 起算")
    args = parser.parse_args()
    count = ask_count()
    pipeline = ROOT / "config/grasp_pipeline.yaml"
    cfg = yaml.safe_load(pipeline.read_text(encoding="utf-8"))
    camera_cfg = cfg["camera"]
    sources = [("current", ROOT / camera_cfg["calibration_file"])]
    if args.compare:
        sources.append(("compare", ROOT / args.compare))
    run = ROOT / cfg["visualization"]["debug_dir"] / generate_request_id("apriltag")
    run.mkdir(parents=True)
    print(f"本次数据目录 {run}")
    shutil.copyfile(pipeline, run / pipeline.name)
    configs = []
    for label, source in sources:
        snapshot = run / f"{label}_calibration.yaml"
        shutil.copyfile(source, snapshot)
        cal = load_head_camera_calibration(snapshot)
        if configs:
            primary = configs[0][2]
            if (cal.stereo_swapped != primary.stereo_swapped or
                    cal.rgb_optical_frame != primary.rgb_optical_frame or
                    cal.rgb.image_size != primary.rgb.image_size):
                raise ValueError("两套标定的左右目顺序、RGB 坐标系和图像尺寸必须一致")
        configs.append((label, source, cal))
    samples, frame = capture_all(run, count, camera_cfg, configs[0][2])
    print(f"已完成 {count} 组采集，开始批量计算。")
    return process(run, samples, frame, configs, cfg)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (KeyboardInterrupt, EOFError):
        sys.exit("\n已中止，已保存的数据保留在本次目录。")
