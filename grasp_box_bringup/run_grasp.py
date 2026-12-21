#!/usr/bin/env python3
"""grasp_box CLI 兼容入口：保留单服务调试，主流程全部转发至同级 seu_task_manager 状态机。

支持场景：
1. 在线联调 / 干跑验证：
   python3 -m grasp_box_bringup.run_grasp --dry-run
2. 并发调度 / 指定槽位：
   python3 -m grasp_box_bringup.run_grasp --dry-run --dispatch parallel --target-slot 7
3. 本地离线全链路回归（不依赖相机与 Ada5000，直接复现 debug_dumps/<id> 或离线目录）：
   python3 -m grasp_box_bringup.run_grasp --offline-dir debug_dumps/<request_id> --dry-run --no-gui-vis
4. 单服务调试（健康检查 / 单独调 :8000 / 单独调 :8001 / debug yolo / debug sam2）：
   python3 -m grasp_box_bringup.run_grasp --debug-service health
5. MoveIt 仅规划（支持首选臂失败自动换另一只手，加 --no-switch-arm 可禁止换手）：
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
from typing import Any, Dict, Optional

import cv2
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))
# 直接从工作区源码运行时，自动发现同级 seu_moveit_bringup 与 seu_task_manager。
CONTROL_ROOT = PROJECT_ROOT.parent / "seu_moveit_bringup"
if (CONTROL_ROOT / "seu_moveit_bringup" / "__init__.py").is_file() and str(CONTROL_ROOT) not in sys.path:
    sys.path.append(str(CONTROL_ROOT))
TASK_MANAGER_ROOT = PROJECT_ROOT.parent / "seu_task_manager"
if (TASK_MANAGER_ROOT / "seu_task_manager" / "__init__.py").is_file() and str(TASK_MANAGER_ROOT) not in sys.path:
    sys.path.append(str(TASK_MANAGER_ROOT))

from grasp_box_bringup.pipeline_api import (
    acquire_images_and_tf,
    acquire_lane_warp_maybe_offline,
    load_offline_assets,
    load_pipeline_config,
    resolve_project_path,
)
from grasp_box_geometry.visualizer import render_disparity_colormap
from grasp_box_remote.client import (
    DualRemoteClient,
    RemoteServiceError,
    SlotNotOccupiedError,
    generate_request_id,
)
from grasp_box_vision.camera_capture import load_head_camera_calibration
from grasp_box_vision.lane_warper import UserCancelledError
from seu_task_manager.run_task import (
    add_common_task_arguments,
    apply_cli_overrides,
    run_task_from_args,
)

logger = logging.getLogger("grasp_box.run_grasp")


def _run_single_service_debug(
    mode: str,
    cfg: Dict[str, Any],
    args: argparse.Namespace,
    remote_client: Optional[DualRemoteClient] = None,
) -> int:
    """单服务诊断模式：health / mask / stereo / yolo / sam2。"""
    merged_cfg = apply_cli_overrides(cfg, args)
    calibration = load_head_camera_calibration(
        merged_cfg["camera"].get("calibration_file", "config/head_camera_calibration.yaml")
    )
    offline_assets = (
        load_offline_assets(Path(args.offline_dir).resolve()) if args.offline_dir else None
    )

    client = remote_client or DualRemoteClient.from_config(merged_cfg["remote"])
    try:
        if mode == "health":
            print("检查 Ada5000 服务一 (:8000 选盒分割)...")
            print(json.dumps(client.check_mask_health(), ensure_ascii=False, indent=2))
            print("检查 Ada5000 服务二 (:8001 双目视差)...")
            print(json.dumps(client.check_stereo_health(), ensure_ascii=False, indent=2))
            return 0

        req_id = generate_request_id(prefix=f"dbg_{mode}")
        bundle, t_base_cam = acquire_images_and_tf(
            merged_cfg, calibration, offline_assets=offline_assets, use_live_tf=False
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
            if merged_cfg["visualization"].get("save_debug", True):
                out = resolve_project_path(
                    merged_cfg["visualization"].get("debug_dir", "debug_dumps")
                ) / req_id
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
            summary = {
                k: v
                for k, v in res.items()
                if k not in ("target_mask_orig_png_b64", "target_mask_orig")
            }
            print(json.dumps(summary, ensure_ascii=False, indent=2))
            if "target_mask_orig" in res and merged_cfg["visualization"].get("save_debug", True):
                out = resolve_project_path(
                    merged_cfg["visualization"].get("debug_dir", "debug_dumps")
                ) / req_id
                out.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(out / "target_mask_orig.png"), res["target_mask_orig"])
                print(f"[debug:sam2] mask 已保存至 {out / 'target_mask_orig.png'}")
            return 0

        warp_res = acquire_lane_warp_maybe_offline(
            bundle.orig_rgb,
            merged_cfg,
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
            if (
                res.has_target
                and res.target_mask_orig is not None
                and merged_cfg["visualization"].get("save_debug", True)
            ):
                out = resolve_project_path(
                    merged_cfg["visualization"].get("debug_dir", "debug_dumps")
                ) / req_id
                out.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(out / "target_mask_orig.png"), res.target_mask_orig)
                print(f"[debug:mask] mask 已保存至 {out / 'target_mask_orig.png'}")
            return 0

        raise ValueError(f"未知 --debug-service={mode!r}")
    finally:
        if remote_client is None:
            client.close()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="x2robot 端 grasp_box 抓取 CLI（主流程由 seu_task_manager 状态机驱动）"
    )
    add_common_task_arguments(parser, default_config=PROJECT_ROOT / "config" / "grasp_pipeline.yaml")
    parser.add_argument(
        "--debug-service",
        choices=("health", "mask", "stereo", "yolo", "sam2"),
        default=None,
        help="单服务调试模式（health / mask / stereo / yolo / sam2）",
    )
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
        if args.debug_service:
            return _run_single_service_debug(args.debug_service, cfg, args)
        result = run_task_from_args(cfg, args)
        if not result["ok"]:
            return 130 if result.get("error") == "user_cancelled" else 1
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
