#!/usr/bin/env python3
"""Capture ChArUco poses and calibrate the EX001 head stereo and RGB cameras.

Run in a graphical terminal on the robot host. Press Space/Enter or click
Capture with the board held still. U removes the last accepted sample.
"""

import argparse
from collections import deque
from datetime import datetime, timezone
from itertools import count
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from threading import Condition, Thread
import time

import cv2
import numpy as np
import yaml

from head_calibration_math import BoardDetector, Lens, Samples, shared_ids, solve_calibration
from head_stereo_capture import DEVICE, SIZE, Frame, StereoCapture


OUT = Path(__file__).resolve().parents[1] / "config" / "head_camera_calibration.yaml"
WINDOW = "EX001 Head Camera Calibration"
PREVIEW_WIDTH = 400
PANEL_HEIGHT = 300
BAR_HEIGHT = 92
BUTTON = (1052, 19, 1184, 71)


class RgbInput:
    def __init__(self, node, topic):
        from cv_bridge import CvBridge
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo, Image

        self.history = deque(maxlen=15)
        self._changed = Condition()
        self.error = None
        self.lens = None
        self.frame_id = None
        self.bridge = CvBridge()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions = [
            node.create_subscription(Image, topic + "/image_raw", self.on_image, qos),
            node.create_subscription(CameraInfo, topic + "/camera_info", self.on_info, qos),
        ]
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(node)
        self._thread = Thread(target=self._spin, name="head-rgb")

    def _spin(self):
        from rclpy.executors import ExternalShutdownException

        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass
        except Exception as exc:
            with self._changed:
                self.error = str(exc)
                self._changed.notify_all()

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._executor.shutdown()
        self._thread.join()

    def on_image(self, msg):
        received_at = time.monotonic()
        age = time.time() - (msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9)
        # Orbbec publishes host-clock stamps. Fall back to receipt for other clocks.
        if not math.isfinite(age) or abs(age) > 0.3:
            age = 0.0
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        with self._changed:
            self.history.append(Frame(image, received_at - age))
            self._changed.notify_all()

    def on_info(self, msg):
        allowed_lengths = {"plumb_bob": (4, 5), "rational_polynomial": (8, 12, 14)}
        if msg.distortion_model not in allowed_lengths or (
            len(msg.d) not in allowed_lengths[msg.distortion_model]
        ):
            raise ValueError(f"Unsupported RGB CameraInfo distortion: {msg.distortion_model}/{len(msg.d)}")
        matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        distortion = np.array(msg.d, dtype=np.float64)
        if msg.width <= 0 or msg.height <= 0 or min(matrix[0, 0], matrix[1, 1]) <= 0:
            raise ValueError("RGB CameraInfo has no valid intrinsics")
        if not np.isfinite(matrix).all() or not np.isfinite(distortion).all():
            raise ValueError("RGB CameraInfo has non-finite intrinsics")
        candidate = Lens(matrix, distortion, (msg.width, msg.height), msg.distortion_model)
        if self.lens is not None and (
            candidate.size != self.lens.size or candidate.model != self.lens.model
            or not np.allclose(candidate.matrix, self.lens.matrix)
            or not np.array_equal(candidate.distortion, self.lens.distortion)
            or self.frame_id != msg.header.frame_id
        ):
            raise ValueError("RGB CameraInfo changed during capture. Restart the session")
        self.lens = candidate
        self.frame_id = msg.header.frame_id

    @property
    def latest(self):
        with self._changed:
            return self.history[-1] if self.history else None

    def nearest(self, stamp, wait_s=0.0):
        with self._changed:
            if wait_s:
                # A freshly selected stereo frame may arrive before its nearest RGB frame.
                self._changed.wait_for(
                    lambda: self.error is not None
                    or (self.history and self.history[-1].captured_at >= stamp),
                    timeout=wait_s,
                )
            if self.error is not None:
                raise RuntimeError(self.error)
            return min(self.history, key=lambda frame: abs(frame.captured_at - stamp), default=None)


def split_stereo(image, swap):
    left, right = np.hsplit(image, 2)
    return (right, left) if swap else (left, right)


def image_size(image):
    return image.shape[1], image.shape[0]


def archive_current_yaml(path):
    """Keep the active file readable until its replacement is ready."""
    date = datetime.now().strftime("%Y%m%d")
    for index in count(1):
        suffix = "" if index == 1 else f"_{index}"
        archive = path.with_name(f"{path.name}.{date}{suffix}.disabled")
        try:
            # A hard link preserves the old file without overwriting a prior archive.
            os.link(path, archive)
        except FileNotFoundError:
            return None
        except FileExistsError:
            continue
        return archive


def write_yaml(path, result):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            yaml.safe_dump(result, stream, sort_keys=False, allow_unicode=True)
            stream.flush()
            os.fsync(stream.fileno())
        archive = archive_current_yaml(path)
        try:
            os.replace(temporary, path)
        except OSError:
            if archive is not None:
                archive.unlink(missing_ok=True)
            raise
        return archive
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def wait_for_cameras(rclpy, stereo, rgb):
    deadline = time.monotonic() + 12
    while rclpy.ok() and time.monotonic() < deadline:
        if stereo.error:
            raise RuntimeError(stereo.error)
        if rgb.error is not None:
            raise RuntimeError(rgb.error)
        latest_rgb = rgb.latest
        if stereo.latest is not None and latest_rgb is not None and rgb.lens is not None:
            if image_size(latest_rgb.image) != rgb.lens.size:
                raise RuntimeError("RGB Image size does not match its CameraInfo")
            print(
                f"Stereo {image_size(stereo.latest.image)} via {stereo.backend}, "
                f"RGB {rgb.lens.size} via ROS 2",
                flush=True,
            )
            return
        time.sleep(0.02)
    raise RuntimeError("Timed out waiting for stereo, RGB or RGB CameraInfo")


def save_calibration(args, result, stereo, rgb):
    result["captured_at_utc"] = datetime.now(timezone.utc).isoformat(timespec="seconds")
    result["sources"] = {
        "stereo_backend": stereo.backend,
        "stereo_layout": "side_by_side",
        "stereo_swapped": args.swap_stereo,
        "rgb_image_topic": args.rgb_namespace + "/image_raw",
        "rgb_camera_info_topic": args.rgb_namespace + "/camera_info",
        "rgb_optical_frame": rgb.frame_id,
        "rgb_intrinsics_source": "ROS CameraInfo (fixed during fitting)",
    }
    archive = write_yaml(args.output, result)
    if archive is not None:
        print(f"Archived previous calibration as {archive}", flush=True)
    print(f"Saved {args.output}", flush=True)
    print(
        f"Baseline {1000 * result['baseline_m']:.2f} mm, "
        f"stereo RMS {result['quality']['stereo_rms_px']:.3f} px, "
        f"RGB rig RMS {result['quality']['rgb_rms_px']:.3f} px",
        flush=True,
    )


def render(images, annotations, counts, message, accepted):
    canvas = np.zeros((BAR_HEIGHT + PANEL_HEIGHT, 3 * PREVIEW_WIDTH, 3), np.uint8)
    for index, (image, name) in enumerate(zip(images, ("LEFT", "RIGHT", "RGB"))):
        x = index * PREVIEW_WIDTH
        scale = min(PREVIEW_WIDTH / image.shape[1], PANEL_HEIGHT / image.shape[0])
        thumb = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        y = BAR_HEIGHT + (PANEL_HEIGHT - thumb.shape[0]) // 2
        canvas[y:y + thumb.shape[0], x:x + thumb.shape[1]] = thumb
        text = name
        if annotations is not None:
            text += f"  ({len(annotations[index])} corners)"
            for px, py in annotations[index].values():
                cv2.circle(canvas, (x + round(px * scale), y + round(py * scale)), 2, (0, 235, 255), -1)
        cv2.putText(canvas, text, (x + 10, BAR_HEIGHT + 23), 0, 0.56, (235, 240, 235), 1, cv2.LINE_AA)

    def label(text, location, color=(240, 240, 240), scale=0.63):
        cv2.putText(canvas, text, location, 0, scale, color, 1, cv2.LINE_AA)

    label(counts, (15, 27))
    color = (110, 245, 160) if accepted else (110, 200, 255)
    label(message, (15, 54), color, 0.53)
    label("Space / Enter: Capture     U: Undo     Q / Esc: Quit", (15, 79), (180, 180, 180), 0.49)
    x0, y0, x1, y1 = BUTTON
    cv2.rectangle(canvas, (x0, y0), (x1, y1), (120, 83, 33), -1)
    label("Capture", (x0 + 19, y0 + 33))
    cv2.imshow(WINDOW, canvas)


def run_window(args, rclpy, stereo, rgb):
    board = BoardDetector()
    samples = Samples(args.min_corners)
    stereo_size = (args.stereo_width // 2, args.stereo_height)
    clicked = False

    def on_mouse(event, x, y, _flags, _param):
        nonlocal clicked
        x0, y0, x1, y1 = BUTTON
        if event == cv2.EVENT_LBUTTONUP and x0 <= x <= x1 and y0 <= y <= y1:
            clicked = True

    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WINDOW, on_mouse)
    message = "Hold board still, then capture. Vary position, distance and tilt"
    accepted = False
    freeze_until = 0.0
    sampled = None
    last_capture_stamp = None
    try:
        while rclpy.ok():
            if stereo.error:
                raise RuntimeError(stereo.error)
            live = stereo.latest
            now = time.monotonic()
            candidate = rgb.nearest(live.captured_at)
            if candidate is None or image_size(candidate.image) != rgb.lens.size:
                raise RuntimeError("RGB frame and CameraInfo have different sizes")
            images = (*split_stereo(live.image, args.swap_stereo), candidate.image)
            if image_size(images[0]) != stereo_size:
                raise RuntimeError("Stereo camera resolution changed")
            annotations = None
            if sampled is not None and now < freeze_until:
                sampled_images, annotations = sampled
            else:
                sampled_images = images
            counts = (f"Stereo {len(samples.stereo)}/{args.stereo_samples}"
                      f"      L/R + RGB {len(samples.triples)}/{args.triple_samples}")
            freshness = max(now - live.captured_at, now - rgb.latest.captured_at)
            status = "Waiting for fresh camera frames" if freshness > 0.5 else message
            render(sampled_images, annotations, counts, status, accepted)
            key = cv2.waitKey(16) & 0xFF
            if key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                return 0
            if key in (ord("u"), ord("U")) and samples.stereo:
                last_pair = samples.stereo.pop()
                if samples.triples and samples.triples[-1][0] is last_pair[0]:
                    samples.triples.pop()
                    samples.triple_skews_s.pop()
                message = "Removed the last accepted pose"
                freeze_until = 0.0
                continue
            if not (clicked or key in (10, 13, 32)):
                continue
            clicked = False
            live = stereo.latest
            if time.monotonic() - live.captured_at > 0.5 or live.captured_at == last_capture_stamp:
                continue
            last_capture_stamp = live.captured_at
            candidate = rgb.nearest(live.captured_at, wait_s=0.25)
            if image_size(candidate.image) != rgb.lens.size:
                raise RuntimeError("RGB frame and CameraInfo have different sizes")
            images = (*split_stereo(live.image, args.swap_stereo), candidate.image)
            detections = tuple(board.detect(image) for image in images)
            skew = candidate.captured_at - live.captured_at
            valid_skew = skew if abs(skew) * 1000 <= args.max_skew_ms else None
            accepted, message = samples.add(detections, valid_skew)
            sampled = images, detections
            freeze_until = time.monotonic() + 0.7
            print(
                f"{message} | corners L/R/RGB {'/'.join(str(len(d)) for d in detections)} "
                f"| shared L/R {len(shared_ids(*detections[:2]))} "
                f"L/R/RGB {len(shared_ids(*detections))} | estimated dt {skew * 1000:+.1f} ms "
                f"(limit {args.max_skew_ms:g}) "
                f"| {len(samples.stereo)}/{args.stereo_samples} stereo, "
                f"{len(samples.triples)}/{args.triple_samples} triple",
                flush=True,
            )
            if (accepted and len(samples.stereo) >= args.stereo_samples
                    and len(samples.triples) >= args.triple_samples):
                counts = f"Stereo {len(samples.stereo)}      L/R + RGB {len(samples.triples)}"
                render(images, detections, counts, "Solving calibration...", True)
                cv2.waitKey(30)
                try:
                    result = solve_calibration(board, samples, stereo_size, rgb.lens)
                except (ValueError, cv2.error) as exc:
                    print(f"Calibration needs more data: {exc}", flush=True)
                    message = "Fit rejected. Add varied poses, or use U to remove the last pose"
                    accepted = False
                    continue
                save_calibration(args, result, stereo, rgb)
                render(images, detections, counts, f"Saved {args.output.name}", True)
                cv2.waitKey(1200)
                return 0
    finally:
        cv2.destroyAllWindows()
    return 0


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stereo-samples", type=int, default=28, help="Valid stereo poses, including triples")
    parser.add_argument("--triple-samples", type=int, default=18, help="Valid poses shared by all three cameras")
    parser.add_argument("--min-corners", type=int, default=12, help="Minimum shared ChArUco corners per pose")
    parser.add_argument(
        "--max-skew-ms", type=float, default=100.0,
        help="Maximum estimated stereo to RGB timing gap in ms (default: %(default)g)",
    )
    parser.add_argument(
        "--stereo-source", default="auto",
        help=f"auto ({DEVICE} then running EX001 teleoperation), teleoperation, a /dev path, or a live URL",
    )
    parser.add_argument("--stereo-width", type=int, default=SIZE[0], help="Side-by-side frame width")
    parser.add_argument("--stereo-height", type=int, default=SIZE[1], help="Side-by-side frame height")
    parser.add_argument("--swap-stereo", action="store_true", help="Swap the two halves of an alternate stereo source")
    parser.add_argument("--rgb-namespace", default="/camera_head_front/color")
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--probe", action="store_true", help="Verify all three live images and RGB CameraInfo without a GUI")
    args = parser.parse_args()
    args.rgb_namespace = args.rgb_namespace.rstrip("/")
    if min(args.stereo_samples, args.triple_samples) < 6:
        parser.error("Set at least six stereo and six triple poses")
    if not 8 <= args.min_corners <= 88:
        parser.error("--min-corners must be in [8, 88]")
    if args.stereo_width <= 0 or args.stereo_width % 2 or args.stereo_height <= 0:
        parser.error("A side-by-side frame requires a positive even width and positive height")
    if not math.isfinite(args.max_skew_ms) or args.max_skew_ms <= 0:
        parser.error("--max-skew-ms must be positive")
    return args


def main():
    args = arguments()
    if not args.probe and not os.environ.get("DISPLAY"):
        raise RuntimeError("Open a graphical terminal on the robot host (DISPLAY is missing)")
    import rclpy

    rclpy.init(args=[])
    node = rclpy.create_node("calibrate_head_cameras")
    try:
        with (
            RgbInput(node, args.rgb_namespace) as rgb,
            StereoCapture(args.stereo_source, (args.stereo_width, args.stereo_height)) as stereo,
        ):
            wait_for_cameras(rclpy, stereo, rgb)
            if args.probe:
                eye_size = image_size(split_stereo(stereo.latest.image, args.swap_stereo)[0])
                print(f"Live inputs OK: L {eye_size}, R {eye_size}, RGB {rgb.lens.size}")
                return 0
            return run_window(args, rclpy, stereo, rgb)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130) from None
    except (ValueError, RuntimeError, OSError, cv2.error) as error:
        raise SystemExit(str(error)) from None
