"""无 argparse 耦合的抓取感知、选臂建姿与可视化落盘纯函数接口（供状态机调度调用）。"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import logging
from pathlib import Path
import sys
from typing import Any, Dict, Mapping, Optional, Tuple

import cv2
import numpy as np
import yaml

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))
CONTROL_ROOT = PROJECT_ROOT.parent / "seu_moveit_bringup"
if (CONTROL_ROOT / "seu_moveit_bringup" / "__init__.py").is_file() and str(CONTROL_ROOT) not in sys.path:
    sys.path.append(str(CONTROL_ROOT))

from grasp_box_bringup.executor_adapter import (
    ArmExecutorBase,
    DryRunExecutor,
    MoveItPickExecutor,
    pick_sequence,
)
from grasp_box_geometry.plane_fitting import PlaneFitResult, fit_front_plane
from grasp_box_geometry.pose_builder import GraspPlan, Pose6D, build_grasp_plan
from grasp_box_geometry.rgbd_align import align_disparity_to_rgb_mask
from grasp_box_geometry.visualizer import (
    render_2d_overlay,
    save_debug_bundle,
    show_2d_overlay,
    show_3d_scene,
)
from grasp_box_remote.client import DualRemoteClient, generate_request_id
from grasp_box_vision.camera_capture import (
    CaptureBundle,
    HeadCameraCalibration,
    HeadCameraCapture,
    load_head_camera_calibration,
)
from grasp_box_vision.lane_warper import LaneWarpResult, acquire_lane_warp, warp_lane
from grasp_box_vision.shelf_locator import (
    get_default_lane_aspect_ratio,
    lookup_base_from_rgb_camera,
    transform_to_matrix,
)

logger = logging.getLogger("grasp_box.pipeline_api")

# 离线目录未提供 T_base_cam 且未启用 use_live_tf 时的 EX001 典型头部相机默认位姿
_DEFAULT_EX001_T_BASE_CAM = transform_to_matrix(
    translation_xyz=[0.1637, 0.0, 1.6513],
    quat_xyzw=[-0.6252, 0.6253, -0.3303, 0.3302],
)


@dataclass
class SurfaceObservation:
    """阶段一感知与平面拟合产物（表达于相机系 + T_base_cam，此时不绑死左/右手）。"""

    request_id: str
    has_target: bool
    bundle: CaptureBundle
    t_base_cam: np.ndarray
    calibration: HeadCameraCalibration
    plane_fit: Optional[PlaneFitResult] = None
    target_mask_orig: Optional[np.ndarray] = None
    disparity: Optional[np.ndarray] = None
    lane_warp_rgb: Optional[np.ndarray] = None
    homography_H: Optional[np.ndarray] = None
    target_slot_id: Optional[int] = None
    target_quad_orig: Optional[Any] = None
    target_bbox_orig: Optional[Any] = None
    remote_meta: Dict[str, Any] = field(default_factory=dict)
    skipped_stereo: bool = False


def resolve_project_path(path_like: str | Path) -> Path:
    p = Path(path_like)
    return p if p.is_absolute() else (PROJECT_ROOT / p).resolve()


def load_pipeline_config(config_path: str | Path) -> Dict[str, Any]:
    path = resolve_project_path(config_path)
    if not path.exists():
        raise FileNotFoundError(f"找不到流水线配置文件：{path}")
    with path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _load_offline_t_base_cam(offline_dir: Path, summary: Mapping[str, Any]) -> Optional[np.ndarray]:
    npy_path = offline_dir / "T_base_cam.npy"
    if npy_path.exists():
        return np.load(npy_path).astype(np.float64).reshape(4, 4)
    json_path = offline_dir / "T_base_cam.json"
    if json_path.exists():
        data = json.loads(json_path.read_text(encoding="utf-8"))
        mat = data["T_base_cam"] if isinstance(data, dict) and "T_base_cam" in data else data
        return np.asarray(mat, dtype=np.float64).reshape(4, 4)
    if "T_base_cam" in summary:
        return np.asarray(summary["T_base_cam"], dtype=np.float64).reshape(4, 4)
    return None


def load_offline_assets(offline_dir: Path) -> Dict[str, Any]:
    """读取离线目录中可用的图像、视差、mask、单应矩阵与元数据。"""
    if not offline_dir.is_dir():
        raise FileNotFoundError(f"离线目录不存在：{offline_dir}")

    assets: Dict[str, Any] = {"dir": offline_dir}

    def _read_img(name: str, flags: int = cv2.IMREAD_COLOR) -> Optional[np.ndarray]:
        p = offline_dir / name
        if not p.exists():
            return None
        img = cv2.imread(str(p), flags)
        if img is None:
            raise RuntimeError(f"无法读取离线图像：{p}")
        return img

    assets["orig_rgb"] = _read_img("orig_rgb.png", cv2.IMREAD_COLOR)
    assets["lane_warp_rgb"] = _read_img("lane_warp_rgb.png", cv2.IMREAD_COLOR)
    assets["left_rect"] = _read_img("left_rect.png", cv2.IMREAD_COLOR)
    assets["right_rect"] = _read_img("right_rect.png", cv2.IMREAD_COLOR)
    assets["target_mask_orig"] = _read_img("target_mask_orig.png", cv2.IMREAD_GRAYSCALE)

    for disp_name in ("disparity_f16.npy", "disparity.npy"):
        dp = offline_dir / disp_name
        if dp.exists():
            assets["disparity"] = np.load(dp)
            break

    summary_path = offline_dir / "result_summary.json"
    summary: Dict[str, Any] = {}
    if summary_path.exists():
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
    assets["summary"] = summary

    if "homography_H" in summary:
        assets["homography_H"] = np.asarray(summary["homography_H"], dtype=np.float64).reshape(3, 3)
    elif (offline_dir / "homography.json").exists():
        h_data = json.loads((offline_dir / "homography.json").read_text(encoding="utf-8"))
        mat = h_data["homography_H"] if isinstance(h_data, dict) else h_data
        assets["homography_H"] = np.asarray(mat, dtype=np.float64).reshape(3, 3)

    if (offline_dir / "lane_corners.json").exists():
        assets["lane_corners"] = json.loads(
            (offline_dir / "lane_corners.json").read_text(encoding="utf-8")
        )

    assets["T_base_cam"] = _load_offline_t_base_cam(offline_dir, summary)
    return assets


def acquire_images_and_tf(
    cfg: Mapping[str, Any],
    calibration: HeadCameraCalibration,
    *,
    offline_assets: Optional[Mapping[str, Any]],
    use_live_tf: bool,
) -> Tuple[CaptureBundle, np.ndarray]:
    cam_cfg = cfg["camera"]
    if offline_assets is not None:
        orig_rgb = offline_assets.get("orig_rgb")
        if orig_rgb is None:
            raise FileNotFoundError(
                f"离线目录 {offline_assets['dir']} 缺少 orig_rgb.png"
            )
        left_rect = offline_assets.get("left_rect")
        right_rect = offline_assets.get("right_rect")
        bundle = CaptureBundle(
            orig_rgb=orig_rgb,
            left_rect=left_rect if left_rect is not None else np.zeros((1, 1, 3), dtype=np.uint8),
            right_rect=right_rect if right_rect is not None else np.zeros((1, 1, 3), dtype=np.uint8),
            capture_stamp=0.0,
            rgb_backend="offline",
            stereo_backend="offline",
        )
        if use_live_tf:
            t_base_cam = lookup_base_from_rgb_camera(
                base_frame=str(cam_cfg.get("base_frame", "base_link")),
                rgb_optical_frame=str(
                    cam_cfg.get("rgb_optical_frame", calibration.rgb_optical_frame)
                ),
                timeout_sec=float(cam_cfg.get("tf_timeout_sec", 3.0)),
            )
        elif offline_assets.get("T_base_cam") is not None:
            t_base_cam = offline_assets["T_base_cam"]
        else:
            logger.warning(
                "离线目录未提供 T_base_cam.npy/.json，使用 EX001 默认头部外参（可启用 use_live_tf 查询实时 TF）。"
            )
            t_base_cam = _DEFAULT_EX001_T_BASE_CAM.copy()
        return bundle, t_base_cam

    with HeadCameraCapture.from_config(dict(cam_cfg), calibration=calibration) as cam:
        bundle = cam.capture_bundle()

    t_base_cam = lookup_base_from_rgb_camera(
        base_frame=str(cam_cfg.get("base_frame", "base_link")),
        rgb_optical_frame=str(cam_cfg.get("rgb_optical_frame", calibration.rgb_optical_frame)),
        timeout_sec=float(cam_cfg.get("tf_timeout_sec", 3.0)),
    )
    return bundle, t_base_cam


def acquire_lane_warp_maybe_offline(
    orig_rgb: np.ndarray,
    cfg: Mapping[str, Any],
    calibration: HeadCameraCalibration,
    *,
    offline_assets: Optional[Mapping[str, Any]],
    lane_id: Optional[str],
    t_base_cam: Optional[np.ndarray] = None,
) -> LaneWarpResult:
    lw_cfg = cfg["lane_warp"]
    if offline_assets is not None:
        if (
            offline_assets.get("lane_warp_rgb") is not None
            and offline_assets.get("homography_H") is not None
        ):
            warp_img = offline_assets["lane_warp_rgb"]
            h, w = warp_img.shape[:2]
            return LaneWarpResult(
                lane_warp_rgb=warp_img,
                homography_H=offline_assets["homography_H"],
                src_corners_orig=np.zeros((4, 2), dtype=np.float32),
                dst_corners_warp=np.array(
                    [[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]], dtype=np.float32
                ),
                aspect_ratio=float(w) / float(h),
                warp_size=(w, h),
                mode="preset",
                lane_id=lane_id,
            )
        if offline_assets.get("lane_corners") is not None:
            lc = offline_assets["lane_corners"]
            corners = lc["corners"] if isinstance(lc, dict) else lc
            ratio = lc.get("aspect_ratio") if isinstance(lc, dict) else None
            if ratio is None:
                ratio = lw_cfg.get("default_aspect_ratio") or get_default_lane_aspect_ratio(
                    lw_cfg.get("shelf_layout_file", "config/coffee_shelf_layout.yaml"),
                    lane_id=lane_id,
                )
            return warp_lane(
                orig_rgb,
                corners,
                aspect_ratio=float(ratio),
                warp_max_side_px=int(lw_cfg.get("warp_max_side_px", 640)),
                mode="preset",
                lane_id=lane_id,
            )

    return acquire_lane_warp(
        orig_rgb,
        dict(lw_cfg),
        calibration=calibration,
        lane_id=lane_id,
        t_base_cam=t_base_cam,
    )


def build_executor_from_config(
    cfg: Mapping[str, Any],
    *,
    backend: Optional[str] = None,
    dry_run: bool = False,
    plan_only: bool = False,
    offline_dir: Optional[str | Path] = None,
    executor: Optional[ArmExecutorBase] = None,
) -> ArmExecutorBase:
    """按配置与运行开关创建执行器，并在采图前校验离线安全约束。"""
    settings = cfg.get("executor", {})
    chosen_backend = backend
    if plan_only:
        if dry_run or chosen_backend == "dry-run":
            raise ValueError("--plan-only 和 dry-run 不能同时使用")
        chosen_backend = "moveit"

    if dry_run or chosen_backend == "dry-run":
        chosen = executor if (executor is not None and executor.is_dry_run) else DryRunExecutor()
    elif executor is not None:
        chosen = executor
    else:
        chosen_backend = chosen_backend or settings.get("backend", "dry-run")
        if chosen_backend == "dry-run":
            chosen = DryRunExecutor()
        elif chosen_backend == "moveit":
            camera = cfg["camera"]
            if camera.get("base_frame", "base_link") != "base_link":
                raise ValueError("MoveIt TCP 目标要求 camera.base_frame 为 base_link")
            chosen = MoveItPickExecutor(
                server=camera.get("sdk_server", "localhost:50051"),
                extra_site_packages=camera.get("sdk_extra_site_packages"),
                position_tolerance_m=float(settings.get("position_tolerance_m", 0.01)),
                orientation_tolerance_deg=float(settings.get("orientation_tolerance_deg", 5.0)),
                attempts_per_arm=int(settings.get("plan_attempts_per_arm", 3)),
                skip_tcp_check_stages=settings.get("skip_tcp_check_stages") or (),
            )
        else:
            raise ValueError(f"未知 executor.backend={chosen_backend!r}，可选 dry-run 或 moveit")

    if offline_dir and not (chosen.is_dry_run or plan_only):
        raise ValueError("--offline-dir 使用历史图像，只允许 --dry-run 或 --plan-only")
    return chosen


def perceive_box_surface(
    cfg: Mapping[str, Any],
    *,
    calibration: Optional[HeadCameraCalibration] = None,
    offline_dir: Optional[str | Path] = None,
    use_live_tf: bool = False,
    lane_id: Optional[str] = None,
    target_slot: Optional[int] = None,
    request_id: Optional[str] = None,
    remote_client: Optional[DualRemoteClient] = None,
) -> SurfaceObservation:
    """阶段一完整感知：采图/离线读取 + TF + 料道透视 + Ada5000 推理 + 3D 对齐 + RANSAC 拟合盒面。"""
    cam_cfg = cfg["camera"]
    geom_cfg = cfg["geometry"]
    remote_cfg = cfg["remote"]

    if calibration is None:
        calibration = load_head_camera_calibration(
            cam_cfg.get("calibration_file", "config/head_camera_calibration.yaml")
        )

    offline_assets: Optional[Dict[str, Any]] = None
    if offline_dir:
        offline_assets = load_offline_assets(Path(offline_dir).resolve())

    req_id = request_id or generate_request_id()
    bundle, t_base_cam = acquire_images_and_tf(
        cfg, calibration, offline_assets=offline_assets, use_live_tf=bool(use_live_tf)
    )

    full_offline_replay = (
        offline_assets is not None
        and offline_assets.get("target_mask_orig") is not None
        and offline_assets.get("disparity") is not None
    )

    resolved_slot_id: Optional[int] = target_slot
    target_quad_orig = None
    target_bbox_orig = None
    remote_meta: Dict[str, Any] = {}

    if full_offline_replay:
        logger.info("检测到离线目录包含 target_mask_orig 与 disparity，进入本地全离线回归模式。")
        target_mask_orig = np.where(offline_assets["target_mask_orig"] > 0, 255, 0).astype(np.uint8)
        disparity = np.asarray(offline_assets["disparity"], dtype=np.float16)
        summary = offline_assets.get("summary") or {}
        if not request_id and summary.get("request_id"):
            req_id = f"replay_{summary['request_id']}"
        meta_block = summary.get("meta") or {}
        resolved_slot_id = meta_block.get("target_slot_id", resolved_slot_id)
        target_quad_orig = meta_block.get("target_quad_orig")
        target_bbox_orig = meta_block.get("target_bbox_orig")
        lane_warp_rgb = offline_assets.get("lane_warp_rgb")
        homography_H = offline_assets.get("homography_H")
        remote_meta = {"mode": "offline_replay", "source_dir": str(offline_assets["dir"])}
    else:
        lane_warp_res = acquire_lane_warp_maybe_offline(
            bundle.orig_rgb,
            cfg,
            calibration,
            offline_assets=offline_assets,
            lane_id=lane_id,
            t_base_cam=t_base_cam,
        )
        lane_warp_rgb = lane_warp_res.lane_warp_rgb
        homography_H = lane_warp_res.homography_H

        client = remote_client or DualRemoteClient.from_config(dict(remote_cfg))
        try:
            pair = client.infer_pair(
                lane_warp_rgb=lane_warp_res.lane_warp_rgb,
                orig_rgb=bundle.orig_rgb,
                homography_H=lane_warp_res.homography_H,
                left_rect=bundle.left_rect,
                right_rect=bundle.right_rect,
                request_id=req_id,
                target_slot_id=target_slot,
                dispatch_mode=remote_cfg.get("dispatch_mode", "sequential"),
            )
        finally:
            if remote_client is None:
                client.close()

        mask_res = pair.mask_result
        remote_meta = {
            "dispatch_mode": pair.dispatch_mode,
            "skipped_stereo": pair.skipped_stereo,
            "yolo_mode": mask_res.yolo_mode,
            "target_slot_id": mask_res.target_slot_id,
            "target_bbox_warp": mask_res.target_bbox_warp,
            "target_quad_orig": mask_res.target_quad_orig,
            "target_bbox_orig": mask_res.target_bbox_orig,
            "target_center_orig": mask_res.target_center_orig,
            "mask_timing_ms": mask_res.timing_ms,
            "stereo_timing_ms": (
                pair.disparity_result.timing_ms if pair.disparity_result is not None else {}
            ),
        }

        if not mask_res.has_target:
            return SurfaceObservation(
                request_id=req_id,
                has_target=False,
                bundle=bundle,
                t_base_cam=t_base_cam,
                calibration=calibration,
                lane_warp_rgb=lane_warp_rgb,
                homography_H=homography_H,
                remote_meta=remote_meta,
                skipped_stereo=pair.skipped_stereo,
            )

        assert mask_res.target_mask_orig is not None
        assert pair.disparity_result is not None
        target_mask_orig = mask_res.target_mask_orig
        disparity = pair.disparity_result.disparity
        resolved_slot_id = mask_res.target_slot_id
        target_quad_orig = mask_res.target_quad_orig
        target_bbox_orig = mask_res.target_bbox_orig

    aligned = align_disparity_to_rgb_mask(
        disparity=disparity,
        target_mask_orig=target_mask_orig,
        calibration=calibration,
        min_depth_m=float(geom_cfg.get("min_depth_m", 0.20)),
        max_depth_m=float(geom_cfg.get("max_depth_m", 2.50)),
        mask_erode_px=int(geom_cfg.get("mask_erode_px", 3)),
    )

    plane_fit: PlaneFitResult = fit_front_plane(
        points_cam=aligned.points_cam,
        pixels_uv=aligned.pixels_uv,
        target_mask_orig=target_mask_orig,
        depth_mad_k=float(geom_cfg.get("depth_mad_k", 3.5)),
        ransac_distance_threshold_m=float(geom_cfg.get("ransac_distance_threshold_m", 0.003)),
        ransac_max_iterations=int(geom_cfg.get("ransac_max_iterations", 600)),
        min_inliers=int(geom_cfg.get("min_inliers", 100)),
        min_inlier_ratio=float(geom_cfg.get("min_inlier_ratio", 0.35)),
        center_patch_ratio=float(geom_cfg.get("center_patch_ratio", 0.20)),
        center_patch_min_points=int(geom_cfg.get("center_patch_min_points", 15)),
        ransac_seed=int(geom_cfg.get("ransac_seed", 42)),
    )

    return SurfaceObservation(
        request_id=req_id,
        has_target=True,
        bundle=bundle,
        t_base_cam=t_base_cam,
        calibration=calibration,
        plane_fit=plane_fit,
        target_mask_orig=target_mask_orig,
        disparity=disparity,
        lane_warp_rgb=lane_warp_rgb,
        homography_H=homography_H,
        target_slot_id=resolved_slot_id,
        target_quad_orig=target_quad_orig,
        target_bbox_orig=target_bbox_orig,
        remote_meta=remote_meta,
    )


def build_arm_pick_plan(
    obs: SurfaceObservation,
    grasp_cfg: Mapping[str, Any],
    arm_selection: str = "auto",
) -> Tuple[GraspPlan, list[tuple[str, str, Pose6D | float]]]:
    """基于已有盒面观测与指定选臂策略（auto / left / right）合成基准抓姿及动作序列。"""
    if not obs.has_target or obs.plane_fit is None:
        raise ValueError("当前观测无有效目标盒面，无法构造抓取方案")

    path = grasp_cfg.get("path")
    if not isinstance(path, Mapping):
        raise ValueError("抓取配置需要 grasp.path 距离参数，请参考 config/grasp_pipeline.yaml")

    grasp_plan: GraspPlan = build_grasp_plan(
        center_cam=obs.plane_fit.center_cam,
        normal_cam=obs.plane_fit.normal_cam,
        T_base_cam=obs.t_base_cam,
        z_offset_m=float(grasp_cfg.get("z_offset_m", 0.0)),
        normal_push_offset_m=float(grasp_cfg.get("normal_push_offset_m", 0.0)),
        gripper_open_rad=float(grasp_cfg.get("gripper_open_rad", 1.20)),
        gripper_close_rad=float(grasp_cfg.get("gripper_close_rad", 0.35)),
        arm_selection=str(arm_selection),
        auto_lift_enabled=bool(grasp_cfg.get("auto_lift_enabled", False)),
    )
    actions = pick_sequence(grasp_plan, path)
    return grasp_plan, actions


def save_and_show_debug(
    obs: SurfaceObservation,
    grasp_plan: GraspPlan,
    actions: list[tuple[str, str, Pose6D | float]],
    vis_cfg: Mapping[str, Any],
    *,
    show_gui: bool = True,
) -> Optional[Path]:
    """按最终胜出或最后尝试的抓姿渲染 2D 叠加图、落盘 debug_dumps，并按开关弹出 2D/3D 预览。"""
    if obs.plane_fit is None or obs.target_mask_orig is None or obs.disparity is None:
        return None

    overlay_2d = render_2d_overlay(
        orig_rgb=obs.bundle.orig_rgb,
        target_mask_orig=obs.target_mask_orig,
        plane_fit=obs.plane_fit,
        grasp_plan=grasp_plan,
        T_base_cam=obs.t_base_cam,
        calibration=obs.calibration,
        request_id=obs.request_id,
        target_slot_id=obs.target_slot_id,
        target_quad_orig=obs.target_quad_orig,
        target_bbox_orig=obs.target_bbox_orig,
    )

    dump_dir: Optional[Path] = None
    if bool(vis_cfg.get("save_debug", True)):
        debug_root = resolve_project_path(vis_cfg.get("debug_dir", "debug_dumps"))
        dump_dir = save_debug_bundle(
            debug_root,
            obs.request_id,
            orig_rgb=obs.bundle.orig_rgb,
            lane_warp_rgb=obs.lane_warp_rgb,
            left_rect=obs.bundle.left_rect if obs.bundle.left_rect.shape[0] > 1 else None,
            right_rect=obs.bundle.right_rect if obs.bundle.right_rect.shape[0] > 1 else None,
            target_mask_orig=obs.target_mask_orig,
            disparity=obs.disparity,
            overlay_2d=overlay_2d,
            plane_fit=obs.plane_fit,
            grasp_plan=grasp_plan,
            actions=actions,
            T_base_cam=obs.t_base_cam,
            homography_H=obs.homography_H,
            extra_meta=obs.remote_meta,
            save_3d_snapshot=True,
        )
        print(f"[grasp_box] 调试文件已落盘：{dump_dir}")

    if show_gui:
        if bool(vis_cfg.get("show_2d_overlay", True)):
            show_2d_overlay(overlay_2d)
        if bool(vis_cfg.get("show_3d_viewer", True)):
            show_3d_scene(
                obs.plane_fit,
                grasp_plan,
                obs.t_base_cam,
                actions=actions,
                viewer_backend=str(vis_cfg.get("viewer_backend", "matplotlib")),
                show=True,
                save_path=None,
                request_id=obs.request_id,
            )

    return dump_dir
