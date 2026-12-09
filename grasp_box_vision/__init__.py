"""模块 1：SDK 采图、鱼眼双目极线校正、只读 TF 查询与通道透视变换。"""

from .camera_capture import (
    CameraIntrinsics,
    CaptureBundle,
    FisheyeStereoRectifier,
    HeadCameraCalibration,
    HeadCameraCapture,
    StereoRectificationParams,
    load_head_camera_calibration,
)
from .lane_warper import (
    LaneWarpResult,
    UserCancelledError,
    acquire_lane_warp,
    compute_warp_size,
    map_warp_bbox_to_orig,
    map_warp_points_to_orig,
    parse_aspect_ratio,
    select_lane_manually,
    warp_lane,
)
from .shelf_locator import (
    AprilTagDetection,
    ShelfLocator,
    detect_apriltags,
    get_default_lane_aspect_ratio,
    load_shelf_layout,
    lookup_base_from_rgb_camera,
    resolve_shelf_lanes,
)

__all__ = [
    "AprilTagDetection",
    "CameraIntrinsics",
    "CaptureBundle",
    "FisheyeStereoRectifier",
    "HeadCameraCalibration",
    "HeadCameraCapture",
    "LaneWarpResult",
    "ShelfLocator",
    "StereoRectificationParams",
    "UserCancelledError",
    "acquire_lane_warp",
    "compute_warp_size",
    "detect_apriltags",
    "get_default_lane_aspect_ratio",
    "load_head_camera_calibration",
    "load_shelf_layout",
    "lookup_base_from_rgb_camera",
    "map_warp_bbox_to_orig",
    "map_warp_points_to_orig",
    "parse_aspect_ratio",
    "resolve_shelf_lanes",
    "select_lane_manually",
    "warp_lane",
]
