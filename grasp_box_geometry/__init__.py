"""模块 3：本地 3D 对齐、RANSAC+SVD 平面拟合、6DoF 抓姿合成与 2D/3D 可视化。"""

from .plane_fitting import PlaneFitResult, PlaneFittingError, fit_front_plane
from .pose_builder import GraspPlan, Pose6D, build_grasp_plan
from .rgbd_align import AlignedFrontCloud, align_disparity_to_rgb_mask
from .visualizer import (
    render_2d_overlay,
    render_disparity_colormap,
    save_debug_bundle,
    show_2d_overlay,
    show_3d_scene,
)

__all__ = [
    "AlignedFrontCloud",
    "GraspPlan",
    "PlaneFitResult",
    "PlaneFittingError",
    "Pose6D",
    "align_disparity_to_rgb_mask",
    "build_grasp_plan",
    "fit_front_plane",
    "render_2d_overlay",
    "render_disparity_colormap",
    "save_debug_bundle",
    "show_2d_overlay",
    "show_3d_scene",
]
