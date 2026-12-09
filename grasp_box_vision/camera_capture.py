"""X2Robot SDK 采图（含可插拔回退后端）与鱼眼双目极线校正模块。

核心约定：
- 标定唯一真源：config/head_camera_calibration.yaml
- 双目为 equidistant 鱼眼模型（1280×960），必须使用 cv2.fisheye.initUndistortRectifyMap
- 单目 RGB 为 1280×720（rational_polynomial 8 参畸变）
- 图像采集默认主后端为 X2Robot SDK（localhost:50051）：
  - 单目 RGB：robot.head_camera.get_rgb_image()（当前 x2robot-1.0.9 实测可用，返回 1280×720）
  - 独立双目：优先探测 SDK 原生双目接口（get_left_eye_image/get_right_eye_image、
    get_stereo_image 或 gRPC /xr.sdk.HeadCamera/GetLeftEyeImage & GetRightEyeImage）；
    若当前 sdk_server / x2robot-1.0.9 未实现（UNIMPLEMENTED），按配置日志告警并自动
    回退至 tools/head_stereo_capture.py（V4L2 / EX001 teleoperation 共享缓存）。
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import importlib.util
import logging
from pathlib import Path
import sys
import threading
import time
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np
import yaml

logger = logging.getLogger(__name__)

PROJECT_ROOT = Path(__file__).resolve().parent.parent


@dataclass(frozen=True)
class CameraIntrinsics:
    """单个相机内参与畸变参数。"""

    width: int
    height: int
    distortion_model: str
    camera_matrix: np.ndarray
    distortion_coefficients: np.ndarray

    @property
    def image_size(self) -> Tuple[int, int]:
        return (self.width, self.height)


@dataclass(frozen=True)
class StereoRectificationParams:
    """双目极线校正矩阵与 Q 矩阵。"""

    image_size: Tuple[int, int]  # (width, height)
    R_left: np.ndarray
    R_right: np.ndarray
    P_left: np.ndarray
    P_right: np.ndarray
    Q: np.ndarray
    horizontal_fov_deg: float = 100.0


@dataclass(frozen=True)
class HeadCameraCalibration:
    """头部单目 RGB + 独立鱼眼双目完整标定参数。"""

    left: CameraIntrinsics
    right: CameraIntrinsics
    rgb: CameraIntrinsics
    baseline_m: float
    right_from_left: np.ndarray
    rgb_from_left: np.ndarray
    rgb_from_right: np.ndarray
    rgb_from_rectified_left: np.ndarray
    rectification: StereoRectificationParams
    stereo_swapped: bool = False
    rgb_optical_frame: str = "camera_head_front_color_optical_frame"
    source_path: Optional[Path] = None


@dataclass
class CaptureBundle:
    """一次同步抓拍得到的单目原图与极线校正双目图。"""

    orig_rgb: np.ndarray
    left_rect: np.ndarray
    right_rect: np.ndarray
    capture_stamp: float
    rgb_stamp: float = 0.0
    stereo_stamp: float = 0.0
    sync_skew_ms: float = 0.0
    rgb_backend: str = "sdk"
    stereo_backend: str = "sdk"
    left_raw: Optional[np.ndarray] = None
    right_raw: Optional[np.ndarray] = None


def _parse_intrinsics(block: Dict[str, Any]) -> CameraIntrinsics:
    return CameraIntrinsics(
        width=int(block["image_width"]),
        height=int(block["image_height"]),
        distortion_model=str(block["distortion_model"]),
        camera_matrix=np.asarray(block["camera_matrix"], dtype=np.float64).reshape(3, 3),
        distortion_coefficients=np.asarray(
            block["distortion_coefficients"], dtype=np.float64
        ).ravel(),
    )


def load_head_camera_calibration(path: str | Path) -> HeadCameraCalibration:
    """从 config/head_camera_calibration.yaml 加载头部相机真源标定。"""
    cal_path = Path(path)
    if not cal_path.is_absolute():
        cal_path = (PROJECT_ROOT / cal_path).resolve()
    if not cal_path.exists():
        raise FileNotFoundError(f"找不到头部相机标定文件：{cal_path}")

    with cal_path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    cams = data["cameras"]
    left = _parse_intrinsics(cams["left"])
    right = _parse_intrinsics(cams["right"])
    rgb = _parse_intrinsics(cams["rgb"])

    if left.distortion_model != "equidistant" or right.distortion_model != "equidistant":
        raise ValueError(
            f"双目标定必须为 equidistant 鱼眼模型，当前为 "
            f"left={left.distortion_model}, right={right.distortion_model}"
        )

    ext = data["extrinsics"]
    rect = data["rectification"]
    rect_size = (int(rect["image_size"][0]), int(rect["image_size"][1]))
    rect_params = StereoRectificationParams(
        image_size=rect_size,
        R_left=np.asarray(rect["R_left"], dtype=np.float64).reshape(3, 3),
        R_right=np.asarray(rect["R_right"], dtype=np.float64).reshape(3, 3),
        P_left=np.asarray(rect["P_left"], dtype=np.float64).reshape(3, 4),
        P_right=np.asarray(rect["P_right"], dtype=np.float64).reshape(3, 4),
        Q=np.asarray(rect["Q"], dtype=np.float64).reshape(4, 4),
        horizontal_fov_deg=float(rect.get("horizontal_fov_deg", 100.0)),
    )

    sources = data.get("sources") or {}
    return HeadCameraCalibration(
        left=left,
        right=right,
        rgb=rgb,
        baseline_m=float(data["baseline_m"]),
        right_from_left=np.asarray(ext["right_from_left"]["matrix_4x4"], dtype=np.float64).reshape(4, 4),
        rgb_from_left=np.asarray(ext["rgb_from_left"]["matrix_4x4"], dtype=np.float64).reshape(4, 4),
        rgb_from_right=np.asarray(ext["rgb_from_right"]["matrix_4x4"], dtype=np.float64).reshape(4, 4),
        rgb_from_rectified_left=np.asarray(
            ext["rgb_from_rectified_left"]["matrix_4x4"], dtype=np.float64
        ).reshape(4, 4),
        rectification=rect_params,
        stereo_swapped=bool(sources.get("stereo_swapped", False)),
        rgb_optical_frame=str(
            sources.get("rgb_optical_frame", "camera_head_front_color_optical_frame")
        ),
        source_path=cal_path,
    )


class FisheyeStereoRectifier:
    """基于 cv2.fisheye.initUndistortRectifyMap 的鱼眼双目极线校正器。"""

    def __init__(self, calibration: HeadCameraCalibration):
        self.calibration = calibration
        size = calibration.rectification.image_size  # (W, H) = (1280, 960)
        if calibration.left.distortion_model != "equidistant":
            raise ValueError("左目畸变模型必须为 equidistant")
        if calibration.right.distortion_model != "equidistant":
            raise ValueError("右目畸变模型必须为 equidistant")

        self.image_size = size
        self.map1_left, self.map2_left = cv2.fisheye.initUndistortRectifyMap(
            calibration.left.camera_matrix,
            calibration.left.distortion_coefficients,
            calibration.rectification.R_left,
            calibration.rectification.P_left,
            size,
            cv2.CV_16SC2,
        )
        self.map1_right, self.map2_right = cv2.fisheye.initUndistortRectifyMap(
            calibration.right.camera_matrix,
            calibration.right.distortion_coefficients,
            calibration.rectification.R_right,
            calibration.rectification.P_right,
            size,
            cv2.CV_16SC2,
        )

    def split_side_by_side(
        self, sbs_image: np.ndarray, swapped: Optional[bool] = None
    ) -> Tuple[np.ndarray, np.ndarray]:
        """将 2560×960 并排双目图切分为左右两张 1280×960 图像。"""
        exp_w, exp_h = self.calibration.left.image_size
        h, w = sbs_image.shape[:2]
        if w != exp_w * 2 or h != exp_h:
            raise ValueError(
                f"并排双目图尺寸不匹配：收到 {w}×{h}，期望 {exp_w * 2}×{exp_h}"
            )
        left_raw, right_raw = np.hsplit(sbs_image, 2)
        use_swap = self.calibration.stereo_swapped if swapped is None else bool(swapped)
        if use_swap:
            return right_raw.copy(), left_raw.copy()
        return left_raw.copy(), right_raw.copy()

    def rectify(
        self, left_raw: np.ndarray, right_raw: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        """对原始鱼眼左右图执行极线校正。"""
        lw, lh = self.calibration.left.image_size
        rw, rh = self.calibration.right.image_size
        if (left_raw.shape[1], left_raw.shape[0]) != (lw, lh):
            raise ValueError(
                f"左目原图尺寸不匹配：收到 {left_raw.shape[1]}×{left_raw.shape[0]}，期望 {lw}×{lh}"
            )
        if (right_raw.shape[1], right_raw.shape[0]) != (rw, rh):
            raise ValueError(
                f"右目原图尺寸不匹配：收到 {right_raw.shape[1]}×{right_raw.shape[0]}，期望 {rw}×{rh}"
            )

        left_rect = cv2.remap(
            left_raw, self.map1_left, self.map2_left, interpolation=cv2.INTER_LINEAR
        )
        right_rect = cv2.remap(
            right_raw, self.map1_right, self.map2_right, interpolation=cv2.INTER_LINEAR
        )
        return left_rect, right_rect

    def rectify_side_by_side(
        self, sbs_image: np.ndarray, swapped: Optional[bool] = None
    ) -> Tuple[np.ndarray, np.ndarray]:
        """一步切分并排双目图并执行鱼眼极线校正。"""
        left_raw, right_raw = self.split_side_by_side(sbs_image, swapped=swapped)
        return self.rectify(left_raw, right_raw)


# ==============================================================================
# X2Robot SDK 与可选回退采集后端
# ==============================================================================


def import_x2robot(extra_site_packages: Optional[str] = None):
    """导入 x2robot SDK；若系统 Python 未安装则按需附加配置的 venv site-packages。"""
    try:
        import x2robot  # type: ignore

        return x2robot
    except ImportError:
        if extra_site_packages:
            candidate = Path(extra_site_packages)
            if candidate.is_dir():
                if str(candidate) not in sys.path:
                    sys.path.append(str(candidate))
                try:
                    import x2robot  # type: ignore

                    logger.info("已从附加路径加载 x2robot SDK：%s", candidate)
                    return x2robot
                except ImportError:
                    pass
        raise ImportError(
            "未检测到 x2robot Python SDK。请安装 x2robot wheel "
            "（如 /home/xr/seu_project/sdk_robot/wheels/x2robot-1.0.9-py3-none-any.whl）"
            "或在 config/grasp_pipeline.yaml 中配置 camera.sdk_extra_site_packages。"
        )


def _decode_sdk_compressed_image(msg: Any, label: str) -> Tuple[np.ndarray, float]:
    """将 X2Robot SDK 返回的 CompressedImage 解码为 BGR uint8 图像与时间戳。"""
    if msg is None or not getattr(msg, "data", None):
        raise RuntimeError(f"X2Robot SDK {label} 返回空图像数据")

    raw_bytes = bytes(msg.data)
    np_buf = np.frombuffer(raw_bytes, dtype=np.uint8)
    frame = cv2.imdecode(np_buf, cv2.IMREAD_COLOR)
    if frame is None:
        raise RuntimeError(
            f"无法解码 X2Robot SDK {label} 图像（format={getattr(msg, 'format', None)!r}, "
            f"bytes={len(raw_bytes)}）"
        )

    stamp = time.time()
    header = getattr(msg, "header", None)
    if header is not None and getattr(header, "stamp", None) is not None:
        sec = getattr(header.stamp, "sec", 0)
        nsec = getattr(header.stamp, "nanosec", 0)
        header_t = float(sec) + float(nsec) * 1e-9
        # 仅当头时间戳与宿主机时钟接近时采用，避免时钟源不一致引起假 skew
        if np.isfinite(header_t) and abs(stamp - header_t) < 5.0:
            stamp = header_t
    return frame, stamp


def _load_head_stereo_capture_module():
    """动态加载项目内 tools/head_stereo_capture.py（不依赖外部包装）。"""
    module_path = PROJECT_ROOT / "tools" / "head_stereo_capture.py"
    if not module_path.exists():
        raise FileNotFoundError(f"找不到回退双目采集工具：{module_path}")
    spec = importlib.util.spec_from_file_location("_grasp_box_head_stereo_capture", module_path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"无法加载模块：{module_path}")
    module = importlib.util.module_from_spec(spec)
    # Python 3.12 dataclasses 需要模块已注册在 sys.modules 中
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _decode_ros_image_msg(msg: Any) -> np.ndarray:
    """纯 NumPy 解码 ROS 2 sensor_msgs/Image 为 BGR8，避免 cv_bridge ABI 冲突。"""
    enc = str(msg.encoding).lower()
    h, w = int(msg.height), int(msg.width)
    step = int(msg.step)
    buf = np.frombuffer(msg.data, dtype=np.uint8)

    if enc == "bgr8":
        row = buf.reshape(h, step)
        return row[:, : w * 3].reshape(h, w, 3).copy()
    if enc == "rgb8":
        row = buf.reshape(h, step)
        rgb = row[:, : w * 3].reshape(h, w, 3)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if enc == "bgra8":
        row = buf.reshape(h, step)
        bgra = row[:, : w * 4].reshape(h, w, 4)
        return cv2.cvtColor(bgra, cv2.COLOR_BGRA2BGR)
    if enc == "rgba8":
        row = buf.reshape(h, step)
        rgba = row[:, : w * 4].reshape(h, w, 4)
        return cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
    raise ValueError(f"暂不支持的 ROS 2 图像编码：{msg.encoding}")


class _SdkRobotClientPool:
    """按 sdk_server 复用单一 X2Robot SDK 连接（线程安全）。"""

    def __init__(self, sdk_server: str, extra_site_packages: Optional[str] = None):
        self.sdk_server = sdk_server
        self.extra_site_packages = extra_site_packages
        self._lock = threading.Lock()
        self._robot = None
        self._x2robot = None

    def get_robot(self):
        with self._lock:
            if self._robot is None:
                self._x2robot = import_x2robot(self.extra_site_packages)
                uri = self.sdk_server if "://" in self.sdk_server else f"x2://{self.sdk_server}"
                logger.info("正在连接 X2Robot SDK：%s", uri)
                self._robot = self._x2robot.connect(uri)
            return self._robot

    def close(self) -> None:
        with self._lock:
            if self._robot is not None:
                try:
                    self._robot.close()
                except Exception:
                    pass
                self._robot = None


class _HeadStereoFallbackReader:
    """封装 tools/head_stereo_capture.py 的只读双目流采集器。"""

    def __init__(self, source: str = "auto", size: Tuple[int, int] = (2560, 960)):
        self.source = source
        self.size = size
        self._capture = None

    def open(self) -> None:
        if self._capture is not None:
            return
        mod = _load_head_stereo_capture_module()
        self._capture = mod.StereoCapture(self.source, size=self.size)
        self._capture.__enter__()

    def grab_sbs(self, timeout_sec: float = 8.0) -> Tuple[np.ndarray, float, str]:
        if self._capture is None:
            self.open()
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if self._capture.error:
                raise RuntimeError(f"双目回退采集异常：{self._capture.error}")
            latest = self._capture.latest
            if latest is not None:
                # latest.captured_at 为 monotonic 秒，换算为当前墙钟秒以便与 RGB 对齐计算 skew
                age = max(0.0, time.monotonic() - float(latest.captured_at))
                wall_stamp = time.time() - age
                backend_label = f"head_stereo_capture({self._capture.backend or self.source})"
                return latest.image.copy(), wall_stamp, backend_label
            time.sleep(0.02)
        raise TimeoutError(
            f"{timeout_sec:.1f}s 内未收到双目图像（source={self.source}）。"
            "请检查 /dev/HeadStereoRGB 或 ex001-teleoperation-1 容器状态。"
        )

    def close(self) -> None:
        if self._capture is not None:
            try:
                self._capture.__exit__(None, None, None)
            finally:
                self._capture = None


class HeadCameraCapture:
    """单目 RGB + 独立鱼眼双目同步采集与极线校正入口。"""

    def __init__(
        self,
        calibration: HeadCameraCalibration,
        *,
        rgb_backend: str = "sdk",
        stereo_backend: str = "sdk",
        sdk_server: str = "localhost:50051",
        sdk_timeout_sec: float = 5.0,
        sdk_extra_site_packages: Optional[str] = None,
        sdk_stereo_fallback_to_head_stereo_capture: bool = True,
        stereo_source: str = "auto",
        stereo_swapped: Optional[bool] = None,
        rgb_image_topic: str = "/camera_head_front/color/image_raw",
        max_sync_skew_ms: float = 100.0,
    ):
        self.calibration = calibration
        self.rectifier = FisheyeStereoRectifier(calibration)
        self.rgb_backend = rgb_backend.lower().strip()
        self.stereo_backend = stereo_backend.lower().strip()
        self.sdk_server = sdk_server
        self.sdk_timeout_sec = float(sdk_timeout_sec)
        self.sdk_extra_site_packages = sdk_extra_site_packages
        self.sdk_stereo_fallback = bool(sdk_stereo_fallback_to_head_stereo_capture)
        self.stereo_source = stereo_source
        self.stereo_swapped = (
            calibration.stereo_swapped if stereo_swapped is None else bool(stereo_swapped)
        )
        self.rgb_image_topic = rgb_image_topic
        self.max_sync_skew_ms = float(max_sync_skew_ms)

        self._sdk_pool = _SdkRobotClientPool(sdk_server, sdk_extra_site_packages)
        self._sdk_stereo_probe_failed: Optional[str] = None
        self._fallback_stereo_reader: Optional[_HeadStereoFallbackReader] = None

    @classmethod
    def from_config(
        cls,
        camera_cfg: Dict[str, Any],
        calibration: Optional[HeadCameraCalibration] = None,
    ) -> "HeadCameraCapture":
        cal = calibration or load_head_camera_calibration(
            camera_cfg.get("calibration_file", "config/head_camera_calibration.yaml")
        )
        return cls(
            calibration=cal,
            rgb_backend=str(camera_cfg.get("rgb_backend", "sdk")),
            stereo_backend=str(camera_cfg.get("stereo_backend", "sdk")),
            sdk_server=str(camera_cfg.get("sdk_server", "localhost:50051")),
            sdk_timeout_sec=float(camera_cfg.get("sdk_timeout_sec", 5.0)),
            sdk_extra_site_packages=camera_cfg.get("sdk_extra_site_packages"),
            sdk_stereo_fallback_to_head_stereo_capture=bool(
                camera_cfg.get("sdk_stereo_fallback_to_head_stereo_capture", True)
            ),
            stereo_source=str(camera_cfg.get("stereo_source", "auto")),
            stereo_swapped=camera_cfg.get("stereo_swapped", cal.stereo_swapped),
            rgb_image_topic=str(
                camera_cfg.get("rgb_image_topic", "/camera_head_front/color/image_raw")
            ),
            max_sync_skew_ms=float(camera_cfg.get("max_sync_skew_ms", 100.0)),
        )

    def __enter__(self) -> "HeadCameraCapture":
        if self.stereo_backend == "head_stereo_capture":
            self._ensure_fallback_stereo_reader(self.stereo_source)
        elif self.stereo_backend == "v4l2":
            self._ensure_fallback_stereo_reader("/dev/HeadStereoRGB")
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def close(self) -> None:
        if self._fallback_stereo_reader is not None:
            self._fallback_stereo_reader.close()
            self._fallback_stereo_reader = None
        self._sdk_pool.close()

    def _ensure_fallback_stereo_reader(self, source: str) -> _HeadStereoFallbackReader:
        if self._fallback_stereo_reader is None:
            sbs_size = (self.calibration.left.width * 2, self.calibration.left.height)
            self._fallback_stereo_reader = _HeadStereoFallbackReader(source=source, size=sbs_size)
            self._fallback_stereo_reader.open()
        return self._fallback_stereo_reader

    def _grab_rgb_sdk(self) -> Tuple[np.ndarray, float, str]:
        robot = self._sdk_pool.get_robot()
        msg = robot.head_camera.get_rgb_image(timeout=self.sdk_timeout_sec)
        img, stamp = _decode_sdk_compressed_image(msg, "head_camera.get_rgb_image()")
        return img, stamp, "sdk:head_camera.get_rgb_image"

    def _grab_rgb_ros2(self, timeout_sec: float = 5.0) -> Tuple[np.ndarray, float, str]:
        """只读 ROS 2 话题回退后端：读取单帧 /camera_head_front/color/image_raw。"""
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.wait_for_message import wait_for_message
        from sensor_msgs.msg import Image

        inited_here = False
        if not rclpy.ok():
            rclpy.init(args=[])
            inited_here = True
        node = rclpy.create_node("grasp_box_rgb_reader")
        try:
            ok, msg = wait_for_message(
                Image,
                node,
                self.rgb_image_topic,
                qos_profile=qos_profile_sensor_data,
                time_to_wait=timeout_sec,
            )
            if not ok or msg is None:
                raise TimeoutError(f"{timeout_sec:.1f}s 内未收到 ROS 2 图像话题 {self.rgb_image_topic}")
            img = _decode_ros_image_msg(msg)
            stamp = time.time()
            header_t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            if np.isfinite(header_t) and abs(stamp - header_t) < 5.0:
                stamp = header_t
            return img, stamp, f"ros2:{self.rgb_image_topic}"
        finally:
            node.destroy_node()
            if inited_here:
                rclpy.try_shutdown()

    def _try_grab_stereo_sdk_native(self) -> Tuple[np.ndarray, np.ndarray, float, str]:
        """尝试通过 X2Robot SDK 原生接口获取双目左右图。

        兼容顺序：
        1. robot.head_camera.get_left_eye_image() + get_right_eye_image()（SDK 文档定义）
        2. robot.head_camera.get_stereo_image()（若未来返回 2560×960 并排图）
        3. 直接探测 gRPC /xr.sdk.HeadCamera/GetLeftEyeImage & GetRightEyeImage
        """
        robot = self._sdk_pool.get_robot()
        head_cam = robot.head_camera

        # 路径 1：新版 SDK 暴露 get_left_eye_image / get_right_eye_image
        if hasattr(head_cam, "get_left_eye_image") and hasattr(head_cam, "get_right_eye_image"):
            with ThreadPoolExecutor(max_workers=2) as pool:
                f_l = pool.submit(head_cam.get_left_eye_image, timeout=self.sdk_timeout_sec)
                f_r = pool.submit(head_cam.get_right_eye_image, timeout=self.sdk_timeout_sec)
                msg_l = f_l.result()
                msg_r = f_r.result()
            left_img, ts_l = _decode_sdk_compressed_image(msg_l, "head_camera.get_left_eye_image()")
            right_img, ts_r = _decode_sdk_compressed_image(
                msg_r, "head_camera.get_right_eye_image()"
            )
            if self.stereo_swapped:
                left_img, right_img = right_img, left_img
            return left_img, right_img, 0.5 * (ts_l + ts_r), "sdk:head_camera.get_{left,right}_eye_image"

        # 路径 2：若未来 SDK 暴露并排双目 get_stereo_image
        if hasattr(head_cam, "get_stereo_image"):
            msg = head_cam.get_stereo_image(timeout=self.sdk_timeout_sec)
            sbs, ts = _decode_sdk_compressed_image(msg, "head_camera.get_stereo_image()")
            left_img, right_img = self.rectifier.split_side_by_side(sbs, swapped=self.stereo_swapped)
            return left_img, right_img, ts, "sdk:head_camera.get_stereo_image"

        # 路径 3：直接探测服务端 gRPC RPC（x2robot-1.0.9 wheel 缺少 stub 但未来服务端可能先实现）
        channel = getattr(head_cam, "_channel", None)
        if channel is not None:
            from x2robot import sensor_msgs as _sm  # type: ignore
            from x2robot.google import protobuf as _gp  # type: ignore

            def _call_rpc(method_path: str):
                rpc = channel.unary_unary(
                    method_path,
                    _gp.Empty.SerializeToString,
                    _sm.CompressedImage.FromString,
                )
                return rpc(_gp.Empty(), timeout=self.sdk_timeout_sec)

            with ThreadPoolExecutor(max_workers=2) as pool:
                f_l = pool.submit(_call_rpc, "/xr.sdk.HeadCamera/GetLeftEyeImage")
                f_r = pool.submit(_call_rpc, "/xr.sdk.HeadCamera/GetRightEyeImage")
                msg_l = f_l.result()
                msg_r = f_r.result()
            left_img, ts_l = _decode_sdk_compressed_image(msg_l, "GetLeftEyeImage")
            right_img, ts_r = _decode_sdk_compressed_image(msg_r, "GetRightEyeImage")
            if self.stereo_swapped:
                left_img, right_img = right_img, left_img
            return left_img, right_img, 0.5 * (ts_l + ts_r), "sdk:grpc.Get{Left,Right}EyeImage"

        raise RuntimeError("HeadCameraStub 未提供双目接口且无可用 gRPC channel")

    def _grab_stereo(self) -> Tuple[np.ndarray, np.ndarray, float, str]:
        if self.stereo_backend == "sdk":
            if self._sdk_stereo_probe_failed is None:
                try:
                    return self._try_grab_stereo_sdk_native()
                except Exception as exc:
                    self._sdk_stereo_probe_failed = (
                        f"X2Robot SDK 双目接口不可用（HeadCameraStub 无 get_left_eye_image/"
                        f"get_right_eye_image，且 /xr.sdk.HeadCamera/GetLeftEyeImage 返回：{exc}）"
                    )
                    if not self.sdk_stereo_fallback:
                        raise RuntimeError(self._sdk_stereo_probe_failed) from exc
                    logger.warning(
                        "%s；已按配置回退至 tools/head_stereo_capture.py (source=%s)。",
                        self._sdk_stereo_probe_failed,
                        self.stereo_source,
                    )
            reader = self._ensure_fallback_stereo_reader(self.stereo_source)
            sbs, stamp, backend = reader.grab_sbs()
            left_raw, right_raw = self.rectifier.split_side_by_side(
                sbs, swapped=self.stereo_swapped
            )
            return left_raw, right_raw, stamp, f"sdk->fallback:{backend}"

        if self.stereo_backend == "head_stereo_capture":
            reader = self._ensure_fallback_stereo_reader(self.stereo_source)
            sbs, stamp, backend = reader.grab_sbs()
            left_raw, right_raw = self.rectifier.split_side_by_side(
                sbs, swapped=self.stereo_swapped
            )
            return left_raw, right_raw, stamp, backend

        if self.stereo_backend == "v4l2":
            reader = self._ensure_fallback_stereo_reader("/dev/HeadStereoRGB")
            sbs, stamp, backend = reader.grab_sbs()
            left_raw, right_raw = self.rectifier.split_side_by_side(
                sbs, swapped=self.stereo_swapped
            )
            return left_raw, right_raw, stamp, backend

        raise ValueError(
            f"不支持的 stereo_backend={self.stereo_backend!r}，"
            "可选值：'sdk', 'head_stereo_capture', 'v4l2'"
        )

    def _grab_rgb(self) -> Tuple[np.ndarray, float, str]:
        if self.rgb_backend == "sdk":
            return self._grab_rgb_sdk()
        if self.rgb_backend == "ros2":
            return self._grab_rgb_ros2()
        raise ValueError(
            f"不支持的 rgb_backend={self.rgb_backend!r}，可选值：'sdk', 'ros2'"
        )

    def _validate_rgb_shape(self, orig_rgb: np.ndarray) -> None:
        exp_w, exp_h = self.calibration.rgb.image_size
        h, w = orig_rgb.shape[:2]
        if (w, h) != (exp_w, exp_h):
            raise ValueError(
                f"单目 RGB 尺寸与标定不符：收到 {w}×{h}，标定期望 {exp_w}×{exp_h}"
            )

    def capture_bundle(self) -> CaptureBundle:
        """同步采集单目 RGB (1280×720) 与鱼眼双目左右图 (1280×960) 并执行极线校正。"""
        # 若使用 SDK，预先确保连接已建立；若双目尚未就绪，先取双目热启动后再紧邻抓拍以控制时间差
        if self.rgb_backend == "sdk" or self.stereo_backend == "sdk":
            self._sdk_pool.get_robot()

        if self.stereo_backend == "sdk" and self._sdk_stereo_probe_failed is None:
            # 首次调用可能触发 SDK 探测与回退采集器冷启动，先完成双目取帧再立刻抓单目 RGB，避免冷启动放大 skew
            left_raw, right_raw, stereo_stamp, stereo_be = self._grab_stereo()
            orig_rgb, rgb_stamp, rgb_be = self._grab_rgb()
        else:
            # 稳态并发抓取单目 RGB 与双目左右图以最小化时间偏移
            with ThreadPoolExecutor(max_workers=2) as pool:
                rgb_future = pool.submit(self._grab_rgb)
                stereo_future = pool.submit(self._grab_stereo)
                orig_rgb, rgb_stamp, rgb_be = rgb_future.result()
                left_raw, right_raw, stereo_stamp, stereo_be = stereo_future.result()

        self._validate_rgb_shape(orig_rgb)
        left_rect, right_rect = self.rectifier.rectify(left_raw, right_raw)

        skew_ms = abs(rgb_stamp - stereo_stamp) * 1000.0
        if skew_ms > self.max_sync_skew_ms:
            logger.warning(
                "单目 RGB 与双目采集时间差 %.1f ms 超过阈值 %.1f ms（请确保场景静止）",
                skew_ms,
                self.max_sync_skew_ms,
            )

        return CaptureBundle(
            orig_rgb=orig_rgb,
            left_rect=left_rect,
            right_rect=right_rect,
            capture_stamp=0.5 * (rgb_stamp + stereo_stamp),
            rgb_stamp=rgb_stamp,
            stereo_stamp=stereo_stamp,
            sync_skew_ms=skew_ms,
            rgb_backend=rgb_be,
            stereo_backend=stereo_be,
            left_raw=left_raw,
            right_raw=right_raw,
        )
