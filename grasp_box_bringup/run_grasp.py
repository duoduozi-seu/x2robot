#!/usr/bin/env python3
"""grasp_box x2robot 端到端总控编排与 CLI 入口。

支持场景：
1. 在线联调 / 干跑验证：
   python3 -m grasp_box_bringup.run_grasp --dry-run
2. 并发调度 / 指定槽位：
   python3 -m grasp_box_bringup.run_grasp --dry-run --dispatch parallel --target-slot 7
3. 本地离线全链路回归（不依赖相机与 Ada5000，直接复现 debug_dumps/<id> 或离线目录）：
   python3 -m grasp_box_bringup.run_grasp --offline-dir debug_dumps/<request_id> --dry-run --no-gui-vis
4. 单服务调试（健康检查 / 单独调 :8000 / 单独调 :8001 / debug yolo / debug sam2）：
   python3 -m grasp_box_bringup.run_grasp --debug-service health
5. MoveIt 仅规划：
   python3 -m grasp_box_bringup.run_grasp --plan-only
6. 真机抓取：
   python3 -m grasp_box_bringup.run_grasp --executor moveit
"""

from __future__ import annotations

import argparse
import json
import logging
from pathlib import Path
import sys
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np
import yaml

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))
# 直接从工作区源码运行时，也能找到同级公共包。已安装的包优先。
CONTROL_ROOT = PROJECT_ROOT.parent / "seu_moveit_bringup"
if (CONTROL_ROOT / "seu_moveit_bringup" / "__init__.py").is_file():
    sys.path.append(str(CONTROL_ROOT))

from grasp_box_bringup.executor_adapter import (
    ArmExecutorBase,
    DryRunExecutor,
    MoveItPickExecutor,
    execute_pick_sequence,
    pick_sequence,
)
from grasp_box_geometry.plane_fitting import PlaneFitResult, fit_front_plane
from grasp_box_geometry.pose_builder import GraspPlan, build_grasp_plan
from grasp_box_geometry.rgbd_align import align_disparity_to_rgb_mask
from grasp_box_geometry.visualizer import (
    render_2d_overlay,
    render_disparity_colormap,
    save_debug_bundle,
    show_2d_overlay,
    show_3d_scene,
)
from grasp_box_remote.client import (
    DualRemoteClient,
    RemoteServiceError,
    SlotNotOccupiedError,
    generate_request_id,
)
from grasp_box_vision.camera_capture import (
    CaptureBundle,
    HeadCameraCalibration,
    HeadCameraCapture,
    load_head_camera_calibration,
)
from grasp_box_vision.lane_warper import (
    LaneWarpResult,
    UserCancelledError,
    acquire_lane_warp,
    warp_lane,
)
from grasp_box_vision.shelf_locator import (
    get_default_lane_aspect_ratio,
    lookup_base_from_rgb_camera,
    transform_to_matrix,
)

logger = logging.getLogger("grasp_box.run_grasp")

# 离线目录未提供 T_base_cam 且未启用 --use-live-tf 时的 EX001 典型头部相机默认位姿
_DEFAULT_EX001_T_BASE_CAM = transform_to_matrix(
    translation_xyz=[0.1637, 0.0, 1.6513],
    quat_xyzw=[-0.6252, 0.6253, -0.3303, 0.3302],
)


def _resolve_path(path_like: str | Path) -> Path:
    p = Path(path_like)
    return p if p.is_absolute() else (PROJECT_ROOT / p).resolve()


def load_pipeline_config(config_path: str | Path) -> Dict[str, Any]:
    path = _resolve_path(config_path)
    if not path.exists():
        raise FileNotFoundError(f"找不到流水线配置文件：{path}")
    with path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _load_offline_t_base_cam(offline_dir: Path, summary: Dict[str, Any]) -> Optional[np.ndarray]:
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


def _load_offline_assets(offline_dir: Path) -> Dict[str, Any]:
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


def _acquire_images_and_tf(
    cfg: Dict[str, Any],
    calibration: HeadCameraCalibration,
    *,
    offline_assets: Optional[Dict[str, Any]],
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
                "离线目录未提供 T_base_cam.npy/.json，使用 EX001 默认头部外参（可加 --use-live-tf 查询实时 TF）。"
            )
            t_base_cam = _DEFAULT_EX001_T_BASE_CAM.copy()
        return bundle, t_base_cam

    with HeadCameraCapture.from_config(cam_cfg, calibration=calibration) as cam:
        bundle = cam.capture_bundle()

    t_base_cam = lookup_base_from_rgb_camera(
        base_frame=str(cam_cfg.get("base_frame", "base_link")),
        rgb_optical_frame=str(cam_cfg.get("rgb_optical_frame", calibration.rgb_optical_frame)),
        timeout_sec=float(cam_cfg.get("tf_timeout_sec", 3.0)),
    )
    return bundle, t_base_cam


def _acquire_lane_warp_maybe_offline(
    orig_rgb: np.ndarray,
    cfg: Dict[str, Any],
    calibration: HeadCameraCalibration,
    *,
    offline_assets: Optional[Dict[str, Any]],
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
        lw_cfg,
        calibration=calibration,
        lane_id=lane_id,
        t_base_cam=t_base_cam,
    )


def _run_single_service_debug(
    mode: str,
    cfg: Dict[str, Any],
    calibration: HeadCameraCalibration,
    client: DualRemoteClient,
    args: argparse.Namespace,
    offline_assets: Optional[Dict[str, Any]],
) -> int:
    """单服务调试模式：health / mask / stereo / yolo / sam2。"""
    if mode == "health":
        print("检查 Ada5000 服务一 (:8000 选盒分割)...")
        print(json.dumps(client.check_mask_health(), ensure_ascii=False, indent=2))
        print("检查 Ada5000 服务二 (:8001 双目视差)...")
        print(json.dumps(client.check_stereo_health(), ensure_ascii=False, indent=2))
        return 0

    req_id = generate_request_id(prefix=f"dbg_{mode}")
    bundle, t_base_cam = _acquire_images_and_tf(
        cfg, calibration, offline_assets=offline_assets, use_live_tf=False
    )

    if mode == "stereo":
        if bundle.left_rect.shape[:2] != (
            calibration.rectification.image_size[1],
            calibration.rectification.image_size[0],
        ):
            raise RuntimeError("stereo 调试需要有效的 1280×960 left_rect / right_rect")
        res = client.request_disparity(
            bundle.left_rect, bundle.right_rect, request_id=req_id
        )
        print(
            f"[debug:stereo] request_id={res.request_id} shape={res.disparity.shape} "
            f"dtype={res.disparity.dtype} min={float(np.min(res.disparity)):.2f} "
            f"max={float(np.max(res.disparity)):.2f} timing_ms={res.timing_ms}"
        )
        if cfg["visualization"].get("save_debug", True):
            out = _resolve_path(cfg["visualization"].get("debug_dir", "debug_dumps")) / req_id
            out.mkdir(parents=True, exist_ok=True)
            np.save(out / "disparity_f16.npy", res.disparity)
            cv2.imwrite(str(out / "disparity_vis.png"), render_disparity_colormap(res.disparity))
            print(f"[debug:stereo] 已保存至 {out}")
        return 0

    if mode == "sam2":
        if not args.bbox_orig or len(args.bbox_orig) != 4:
            raise ValueError("--debug-service sam2 需要传入 --bbox-orig x1 y1 x2 y2")
        res = client.debug_sam2(
            bundle.orig_rgb,
            bbox_orig=args.bbox_orig,
            center_point=args.center_point,
            request_id=req_id,
        )
        summary = {k: v for k, v in res.items() if k not in ("target_mask_orig_png_b64", "target_mask_orig")}
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        if "target_mask_orig" in res and cfg["visualization"].get("save_debug", True):
            out = _resolve_path(cfg["visualization"].get("debug_dir", "debug_dumps")) / req_id
            out.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(out / "target_mask_orig.png"), res["target_mask_orig"])
            print(f"[debug:sam2] mask 已保存至 {out / 'target_mask_orig.png'}")
        return 0

    warp_res = _acquire_lane_warp_maybe_offline(
        bundle.orig_rgb,
        cfg,
        calibration,
        offline_assets=offline_assets,
        lane_id=args.lane_id,
        t_base_cam=t_base_cam,
    )

    if mode == "yolo":
        res = client.debug_yolo(warp_res.lane_warp_rgb, request_id=req_id)
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return 0

    if mode == "mask":
        res = client.request_target_mask(
            warp_res.lane_warp_rgb,
            bundle.orig_rgb,
            warp_res.homography_H,
            request_id=req_id,
            target_slot_id=args.target_slot,
        )
        print(
            f"[debug:mask] request_id={res.request_id} has_target={res.has_target} "
            f"slot={res.target_slot_id} yolo_mode={res.yolo_mode} timing_ms={res.timing_ms}"
        )
        if res.has_target and res.target_mask_orig is not None and cfg["visualization"].get("save_debug", True):
            out = _resolve_path(cfg["visualization"].get("debug_dir", "debug_dumps")) / req_id
            out.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(out / "target_mask_orig.png"), res.target_mask_orig)
            print(f"[debug:mask] mask 已保存至 {out / 'target_mask_orig.png'}")
        return 0

    raise ValueError(f"未知 --debug-service={mode!r}")


def _select_executor(cfg: Dict[str, Any], args: argparse.Namespace,
                     executor: Optional[ArmExecutorBase]) -> ArmExecutorBase:
    settings = cfg.get("executor", {})
    backend = getattr(args, "executor", None)
    if args.plan_only:
        if args.dry_run or backend == "dry-run":
            raise ValueError("--plan-only 和 dry-run 不能同时使用")
        backend = "moveit"
    if args.dry_run or backend == "dry-run":
        return executor if executor is not None and executor.is_dry_run else DryRunExecutor()
    if executor is None:
        backend = backend or settings.get("backend", "dry-run")
        if backend == "dry-run":
            return DryRunExecutor()
        if backend != "moveit":
            raise ValueError(f"未知 executor.backend={backend!r}，可选 dry-run 或 moveit")
        camera = cfg["camera"]
        if camera.get("base_frame", "base_link") != "base_link":
            raise ValueError("MoveIt TCP 目标要求 camera.base_frame 为 base_link")
        executor = MoveItPickExecutor(
            server=camera.get("sdk_server", "localhost:50051"),
            extra_site_packages=camera.get("sdk_extra_site_packages"),
            position_tolerance_m=float(settings.get("position_tolerance_m", 0.01)),
            orientation_tolerance_deg=float(settings.get("orientation_tolerance_deg", 5.0)),
        )
    if args.offline_dir and not (executor.is_dry_run or args.plan_only):
        raise ValueError("--offline-dir 使用历史图像，只允许 --dry-run 或 --plan-only")
    return executor


def run_pipeline(
    cfg_or_args: Dict[str, Any] | argparse.Namespace,
    *,
    args: Optional[argparse.Namespace] = None,
    executor: Optional[ArmExecutorBase] = None,
    remote_client: Optional[DualRemoteClient] = None,
) -> Dict[str, Any]:
    """执行完整端到端抓取规划流水线，返回结构化结果字典。"""
    if isinstance(cfg_or_args, argparse.Namespace):
        args = cfg_or_args
        cfg = load_pipeline_config(args.config)
    else:
        cfg = cfg_or_args
        if args is None:
            raise ValueError("调用 run_pipeline(cfg, args=...) 时必须提供 args")
    cam_cfg = cfg["camera"]
    geom_cfg = cfg["geometry"]
    grasp_cfg = cfg["grasp"]
    vis_cfg = cfg["visualization"]
    remote_cfg = cfg["remote"]

    calibration = load_head_camera_calibration(
        cam_cfg.get("calibration_file", "config/head_camera_calibration.yaml")
    )

    offline_assets: Optional[Dict[str, Any]] = None
    if args.offline_dir:
        offline_assets = _load_offline_assets(Path(args.offline_dir).resolve())

    # 允许 CLI 覆盖关键开关
    if args.manual_corners:
        cfg["lane_warp"]["manual_lane_corners"] = True
    elif args.auto_apriltag:
        cfg["lane_warp"]["manual_lane_corners"] = False

    if args.mask_url:
        remote_cfg["mask_server_url"] = args.mask_url
    if args.stereo_url:
        remote_cfg["stereo_server_url"] = args.stereo_url
    if args.dispatch:
        remote_cfg["dispatch_mode"] = args.dispatch
    if args.arm:
        grasp_cfg["arm_selection"] = args.arm

    # 单服务调试模式
    if args.debug_service:
        client = remote_client or DualRemoteClient.from_config(remote_cfg)
        try:
            code = _run_single_service_debug(
                args.debug_service, cfg, calibration, client, args, offline_assets
            )
            return {"ok": code == 0, "debug_service": args.debug_service}
        finally:
            if remote_client is None:
                client.close()

    executor = _select_executor(cfg, args, executor)
    request_id = getattr(args, "request_id", None) or generate_request_id()
    bundle, t_base_cam = _acquire_images_and_tf(
        cfg, calibration, offline_assets=offline_assets, use_live_tf=bool(args.use_live_tf)
    )

    # 判定离线目录是否已包含完整 mask + disparity（本地全离线回归模式）
    full_offline_replay = (
        offline_assets is not None
        and offline_assets.get("target_mask_orig") is not None
        and offline_assets.get("disparity") is not None
    )

    lane_warp_res: Optional[LaneWarpResult] = None
    target_slot_id: Optional[int] = args.target_slot
    target_quad_orig = None
    target_bbox_orig = None
    remote_meta: Dict[str, Any] = {}

    if full_offline_replay:
        logger.info("检测到离线目录包含 target_mask_orig 与 disparity，进入本地全离线回归模式。")
        target_mask_orig = np.where(offline_assets["target_mask_orig"] > 0, 255, 0).astype(np.uint8)
        disparity = np.asarray(offline_assets["disparity"], dtype=np.float16)
        summary = offline_assets.get("summary") or {}
        if not getattr(args, "request_id", None) and summary.get("request_id"):
            request_id = f"replay_{summary['request_id']}"
        meta_block = summary.get("meta") or {}
        target_slot_id = meta_block.get("target_slot_id", target_slot_id)
        target_quad_orig = meta_block.get("target_quad_orig")
        target_bbox_orig = meta_block.get("target_bbox_orig")
        lane_warp_rgb = offline_assets.get("lane_warp_rgb")
        homography_H = offline_assets.get("homography_H")
        remote_meta = {"mode": "offline_replay", "source_dir": str(offline_assets["dir"])}
    else:
        lane_warp_res = _acquire_lane_warp_maybe_offline(
            bundle.orig_rgb,
            cfg,
            calibration,
            offline_assets=offline_assets,
            lane_id=args.lane_id,
            t_base_cam=t_base_cam,
        )
        lane_warp_rgb = lane_warp_res.lane_warp_rgb
        homography_H = lane_warp_res.homography_H

        client = remote_client or DualRemoteClient.from_config(remote_cfg)
        try:
            pair = client.infer_pair(
                lane_warp_rgb=lane_warp_res.lane_warp_rgb,
                orig_rgb=bundle.orig_rgb,
                homography_H=lane_warp_res.homography_H,
                left_rect=bundle.left_rect,
                right_rect=bundle.right_rect,
                request_id=request_id,
                target_slot_id=args.target_slot,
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
            print(f"[run_grasp] request_id={request_id}: 当前料道为空（has_target=False），本次结束。")
            return {
                "ok": True,
                "has_target": False,
                "request_id": request_id,
                "skipped_stereo": pair.skipped_stereo,
            }

        assert mask_res.target_mask_orig is not None
        assert pair.disparity_result is not None
        target_mask_orig = mask_res.target_mask_orig
        disparity = pair.disparity_result.disparity
        target_slot_id = mask_res.target_slot_id
        target_quad_orig = mask_res.target_quad_orig
        target_bbox_orig = mask_res.target_bbox_orig

    # 本地 3D 对齐：disparity + Q -> rectified_left -> rgb -> 腐蚀 mask 筛点云
    aligned = align_disparity_to_rgb_mask(
        disparity=disparity,
        target_mask_orig=target_mask_orig,
        calibration=calibration,
        min_depth_m=float(geom_cfg.get("min_depth_m", 0.20)),
        max_depth_m=float(geom_cfg.get("max_depth_m", 2.50)),
        mask_erode_px=int(geom_cfg.get("mask_erode_px", 3)),
    )

    # 纯 NumPy+SciPy 平面拟合 + 20% 中心小方块求正面中点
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

    # 只生成一次动作列表，预览、调试记录和执行共用同一组目标。
    grasp_plan: GraspPlan = build_grasp_plan(
        center_cam=plane_fit.center_cam,
        normal_cam=plane_fit.normal_cam,
        T_base_cam=t_base_cam,
        z_offset_m=float(grasp_cfg.get("z_offset_m", 0.0)),
        normal_push_offset_m=float(grasp_cfg.get("normal_push_offset_m", 0.0)),
        gripper_open_rad=float(grasp_cfg.get("gripper_open_rad", 1.20)),
        gripper_close_rad=float(grasp_cfg.get("gripper_close_rad", 0.35)),
        arm_selection=str(grasp_cfg.get("arm_selection", "auto")),
        auto_lift_enabled=bool(grasp_cfg.get("auto_lift_enabled", False)),
    )
    path = grasp_cfg.get("path")
    if not isinstance(path, dict):
        raise ValueError("抓取配置需要 grasp.path 距离参数，请参考 config/grasp_pipeline.yaml")
    actions = pick_sequence(grasp_plan, path)

    # 2D 重投影叠加图 + 调试落盘 + 可选交互弹窗
    overlay_2d = render_2d_overlay(
        orig_rgb=bundle.orig_rgb,
        target_mask_orig=target_mask_orig,
        plane_fit=plane_fit,
        grasp_plan=grasp_plan,
        T_base_cam=t_base_cam,
        calibration=calibration,
        request_id=request_id,
        target_slot_id=target_slot_id,
        target_quad_orig=target_quad_orig,
        target_bbox_orig=target_bbox_orig,
    )

    dump_dir: Optional[Path] = None
    if bool(vis_cfg.get("save_debug", True)):
        debug_root = _resolve_path(vis_cfg.get("debug_dir", "debug_dumps"))
        dump_dir = save_debug_bundle(
            debug_root,
            request_id,
            orig_rgb=bundle.orig_rgb,
            lane_warp_rgb=lane_warp_rgb,
            left_rect=bundle.left_rect if bundle.left_rect.shape[0] > 1 else None,
            right_rect=bundle.right_rect if bundle.right_rect.shape[0] > 1 else None,
            target_mask_orig=target_mask_orig,
            disparity=disparity,
            overlay_2d=overlay_2d,
            plane_fit=plane_fit,
            grasp_plan=grasp_plan,
            actions=actions,
            T_base_cam=t_base_cam,
            homography_H=homography_H,
            extra_meta=remote_meta,
            save_3d_snapshot=True,
        )
        print(f"[run_grasp] 调试文件已落盘：{dump_dir}")

    if not args.no_gui_vis:
        if bool(vis_cfg.get("show_2d_overlay", True)):
            show_2d_overlay(overlay_2d)
        if bool(vis_cfg.get("show_3d_viewer", True)):
            show_3d_scene(
                plane_fit,
                grasp_plan,
                t_base_cam,
                actions=actions,
                viewer_backend=str(vis_cfg.get("viewer_backend", "matplotlib")),
                show=True,
                save_path=None,
                request_id=request_id,
            )

    backend = "dry-run" if executor.is_dry_run else (
        "moveit" if isinstance(executor, MoveItPickExecutor) else type(executor).__name__
    )
    print(f"[run_grasp] request_id={request_id} executor={backend} arm={grasp_plan.arm}", flush=True)
    ok = execute_pick_sequence(
        executor,
        grasp_plan,
        actions,
        plan_only=args.plan_only,
        confirm_before_move=bool(grasp_cfg.get("confirm_before_move", True))
        and not bool(args.no_confirm),
    )
    if ok:
        status = "干跑完成" if executor.is_dry_run else (
            "全部规划通过，未执行" if args.plan_only else "抓取动作已完成"
        )
        print(f"[run_grasp] request_id={request_id} executor={backend} {status}")

    return {
        "ok": ok,
        "has_target": True,
        "planned": not executor.is_dry_run,
        "executed": ok and not (executor.is_dry_run or args.plan_only),
        "executor": backend,
        "request_id": request_id,
        "debug_dir": str(dump_dir) if dump_dir is not None else None,
        "plane_fit": plane_fit,
        "grasp_plan": grasp_plan,
        "actions": actions,
    }


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="x2robot 端 grasp_box 抓取总控 CLI（对接 Ada5000 :8000 + :8001 双服务）"
    )
    parser.add_argument(
        "--config",
        default=str(PROJECT_ROOT / "config" / "grasp_pipeline.yaml"),
        help="流水线配置文件路径（默认 config/grasp_pipeline.yaml）",
    )
    parser.add_argument(
        "--arm",
        choices=("auto", "left", "right"),
        default=None,
        help="覆盖配置中的选臂策略（auto / left / right）",
    )
    parser.add_argument(
        "--executor",
        choices=("dry-run", "moveit"),
        help="选择执行后端（覆盖 executor.backend，随仓库配置默认 dry-run）",
    )
    parser.add_argument(
        "--plan-only", action="store_true",
        help="用 MoveIt 预规划所有 TCP 路径，禁止执行机械臂和夹爪动作",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="强制使用 DryRunExecutor 占位执行器（不驱动真机机械臂）",
    )
    parser.add_argument(
        "--target-slot",
        type=int,
        choices=range(1, 10),
        default=None,
        metavar="1..9",
        help="强制指定 3×3 料道槽位号（1..9）；空槽位时 :8000 返回 HTTP 422",
    )
    parser.add_argument(
        "--dispatch",
        choices=("sequential", "parallel"),
        default=None,
        help="覆盖双服务调度模式（sequential / parallel）",
    )
    parser.add_argument(
        "--no-gui-vis",
        action="store_true",
        help="关闭 2D/3D 交互弹窗（仍按配置落盘 debug_dumps）",
    )
    parser.add_argument(
        "--offline-dir",
        default=None,
        help="本地离线数据目录（含 orig_rgb.png + target_mask_orig.png + disparity_f16.npy 时全离线回归，否则作为离线输入联调远端）",
    )
    parser.add_argument(
        "--use-live-tf",
        action="store_true",
        help="在 --offline-dir 模式下仍实时查询宿主机 ROS 2 TF 树",
    )
    parser.add_argument(
        "--debug-service",
        choices=("health", "mask", "stereo", "yolo", "sam2"),
        default=None,
        help="单服务调试模式（health / mask / stereo / yolo / sam2）",
    )
    parser.add_argument("--mask-url", default=None, help="临时覆盖 :8000 服务地址")
    parser.add_argument("--stereo-url", default=None, help="临时覆盖 :8001 服务地址")
    parser.add_argument("--lane-id", default=None, help="AprilTag 自动模式指定通道（如 L1_C1）")
    parser.add_argument(
        "--bbox-orig",
        type=float,
        nargs=4,
        default=None,
        metavar=("X1", "Y1", "X2", "Y2"),
        help="仅用于 --debug-service sam2 的原图外接框",
    )
    parser.add_argument(
        "--center-point",
        type=float,
        nargs=2,
        default=None,
        metavar=("CX", "CY"),
        help="仅用于 --debug-service sam2 的正样本中心点",
    )
    mode_group = parser.add_mutually_exclusive_group()
    mode_group.add_argument(
        "--manual-corners",
        action="store_true",
        help="强制启用手动 4 角点选模式（覆盖 manual_lane_corners）",
    )
    mode_group.add_argument(
        "--auto-apriltag",
        action="store_true",
        help="强制启用 AprilTag 自动投影模式（覆盖 manual_lane_corners）",
    )
    parser.add_argument(
        "--no-confirm",
        action="store_true",
        help="跳过执行前终端确认（仅建议非交互脚本配合 --dry-run 使用）",
    )
    parser.add_argument(
        "--request-id",
        default=None,
        help="自定义本次请求的 request_id（默认自动按时间戳+随机码生成）",
    )
    parser.add_argument(
        "--log-level",
        default="INFO",
        choices=("DEBUG", "INFO", "WARNING", "ERROR"),
        help="日志级别（默认 INFO）",
    )
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )
    try:
        cfg = load_pipeline_config(args.config)
        result = run_pipeline(cfg, args=args)
        if not result["ok"]:
            return 130
        return 0
    except UserCancelledError as exc:
        print(f"[run_grasp] 已取消：{exc}")
        return 130
    except SlotNotOccupiedError as exc:
        print(f"[run_grasp] 指定槽位未占用 (HTTP 422)：{exc}", file=sys.stderr)
        return 2
    except RemoteServiceError as exc:
        print(f"[run_grasp] 远程 Ada5000 服务错误：{exc}", file=sys.stderr)
        return 3
    except Exception as exc:
        logger.exception("流水线运行失败：%s", exc)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
