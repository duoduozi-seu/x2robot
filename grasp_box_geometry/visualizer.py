"""2D 重投影叠加图、3D 交互点云/平面/抓姿可视化与调试数据落盘模块。"""

from __future__ import annotations

import json
import logging
from pathlib import Path
from typing import Any, Dict, Optional, Sequence

import cv2
import numpy as np

from grasp_box_vision.camera_capture import HeadCameraCalibration

from .plane_fitting import PlaneFitResult
from .pose_builder import GraspPlan, Pose6D

logger = logging.getLogger(__name__)


def _invert_se3(mat: np.ndarray) -> np.ndarray:
    inv = np.eye(4, dtype=np.float64)
    rt = mat[:3, :3].T
    inv[:3, :3] = rt
    inv[:3, 3] = -(rt @ mat[:3, 3])
    return inv


def _project_cam_points(
    points_cam: np.ndarray, calibration: HeadCameraCalibration
) -> np.ndarray:
    pts = np.asarray(points_cam, dtype=np.float64).reshape(-1, 1, 3)
    uv, _ = cv2.projectPoints(
        pts,
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        calibration.rgb.camera_matrix,
        calibration.rgb.distortion_coefficients,
    )
    return uv.reshape(-1, 2)


def render_disparity_colormap(disparity: np.ndarray) -> np.ndarray:
    """将视差图渲染为伪彩 BGR 图用于落盘检查。"""
    disp = np.asarray(disparity, dtype=np.float32)
    valid = np.isfinite(disp) & (disp > 0.0)
    vis = np.zeros((*disp.shape, 3), dtype=np.uint8)
    if not np.any(valid):
        return vis
    lo = float(np.percentile(disp[valid], 2))
    hi = float(np.percentile(disp[valid], 98))
    if hi <= lo:
        hi = lo + 1.0
    norm = np.clip((disp - lo) / (hi - lo), 0.0, 1.0)
    u8 = (norm * 255.0).astype(np.uint8)
    cm = getattr(cv2, "COLORMAP_TURBO", cv2.COLORMAP_JET)
    colored = cv2.applyColorMap(u8, cm)
    vis[valid] = colored[valid]
    return vis


def render_2d_overlay(
    orig_rgb: np.ndarray,
    target_mask_orig: np.ndarray,
    plane_fit: PlaneFitResult,
    grasp_plan: GraspPlan,
    T_base_cam: np.ndarray,
    calibration: HeadCameraCalibration,
    *,
    request_id: str = "",
    target_slot_id: Optional[int] = None,
    target_quad_orig: Optional[Sequence[Sequence[float]]] = None,
    target_bbox_orig: Optional[Sequence[float]] = None,
    axis_length_m: float = 0.06,
) -> np.ndarray:
    """在 orig_rgb 上渲染 2D 重投影验收叠加图（mask、框、正面深度点云、中心小方块、法线、TCP 三轴与指标）。"""
    canvas = orig_rgb.copy()
    h, w = canvas.shape[:2]

    # 1. SAM2 mask 半透明叠加与轮廓
    mask_bin = (target_mask_orig > 0).astype(np.uint8)
    if np.any(mask_bin):
        tinted = canvas.copy()
        tinted[mask_bin > 0] = (0, 210, 80)
        cv2.addWeighted(tinted, 0.25, canvas, 0.75, 0.0, canvas)
        contours, _ = cv2.findContours(mask_bin, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(canvas, contours, -1, (0, 255, 100), 2, cv2.LINE_AA)

    # 2. 还原四边形 / 外接框
    if target_bbox_orig is not None and len(target_bbox_orig) == 4:
        bx1, by1, bx2, by2 = [int(round(float(v))) for v in target_bbox_orig]
        cv2.rectangle(canvas, (bx1, by1), (bx2, by2), (0, 230, 255), 1, cv2.LINE_AA)
    if target_quad_orig is not None and len(target_quad_orig) == 4:
        quad = np.rint(np.asarray(target_quad_orig, dtype=np.float64)).astype(np.int32)
        cv2.polylines(canvas, [quad], isClosed=True, color=(255, 220, 0), thickness=2, lineType=cv2.LINE_AA)

    # 3. 正面 3D 内点按深度伪彩叠加
    inlier_pts = plane_fit.inlier_points_cam
    inlier_uv = plane_fit.inlier_pixels_uv
    if inlier_pts.shape[0] > 0:
        z_vals = inlier_pts[:, 2]
        z_lo = float(np.percentile(z_vals, 5))
        z_hi = float(np.percentile(z_vals, 95))
        if z_hi <= z_lo + 1e-6:
            z_hi = z_lo + 0.05
        z_norm = np.clip((z_vals - z_lo) / (z_hi - z_lo), 0.0, 1.0)
        z_u8 = (z_norm * 255.0).astype(np.uint8).reshape(-1, 1)
        cm = getattr(cv2, "COLORMAP_TURBO", cv2.COLORMAP_JET)
        colors = cv2.applyColorMap(z_u8, cm).reshape(-1, 3)

        # 适度下采样防止大目标点云遮满视野
        step = max(1, inlier_pts.shape[0] // 2500)
        uv_sub = np.rint(inlier_uv[::step]).astype(np.int32)
        col_sub = colors[::step]
        for (px, py), bgr in zip(uv_sub, col_sub):
            if 0 <= px < w and 0 <= py < h:
                cv2.circle(canvas, (int(px), int(py)), 1, (int(bgr[0]), int(bgr[1]), int(bgr[2])), -1)

    # 4. 中心小方块
    px1, py1, px2, py2 = [int(round(v)) for v in plane_fit.center_patch_xyxy]
    cv2.rectangle(canvas, (px1, py1), (px2, py2), (255, 0, 255), 2, cv2.LINE_AA)

    # 5. 正面中点与法线箭头（相机系投影）
    c_cam = plane_fit.center_cam
    n_end_cam = c_cam + 0.08 * plane_fit.normal_cam
    if c_cam[2] > 0.05 and n_end_cam[2] > 0.05:
        pts2d = _project_cam_points(np.vstack([c_cam, n_end_cam]), calibration)
        p0 = (int(round(pts2d[0, 0])), int(round(pts2d[0, 1])))
        p1 = (int(round(pts2d[1, 0])), int(round(pts2d[1, 1])))
        cv2.arrowedLine(canvas, p0, p1, (0, 165, 255), 2, cv2.LINE_AA, tipLength=0.25)
        cv2.drawMarker(canvas, p0, (255, 255, 255), cv2.MARKER_CROSS, 12, 2, cv2.LINE_AA)

    # 6. grasp_pose 三色 TCP 坐标轴（+X 红 / +Y 绿 / +Z 蓝）
    t_cam_base = _invert_se3(np.asarray(T_base_cam, dtype=np.float64))
    t_cam_grasp = t_cam_base @ grasp_plan.grasp_pose.to_matrix()
    origin_cam = t_cam_grasp[:3, 3]
    axes_cam = np.vstack(
        [
            origin_cam,
            origin_cam + axis_length_m * t_cam_grasp[:3, 0],  # +X
            origin_cam + axis_length_m * t_cam_grasp[:3, 1],  # +Y
            origin_cam + axis_length_m * t_cam_grasp[:3, 2],  # +Z
        ]
    )
    if np.all(axes_cam[:, 2] > 0.05):
        ax2d = _project_cam_points(axes_cam, calibration)
        o_pt = (int(round(ax2d[0, 0])), int(round(ax2d[0, 1])))
        axis_specs = (
            (1, (0, 0, 255), "X"),    # BGR Red
            (2, (0, 255, 0), "Y"),    # BGR Green
            (3, (255, 0, 0), "Z"),    # BGR Blue
        )
        for idx, color, label in axis_specs:
            end_pt = (int(round(ax2d[idx, 0])), int(round(ax2d[idx, 1])))
            cv2.arrowedLine(canvas, o_pt, end_pt, color, 2, cv2.LINE_AA, tipLength=0.22)
            cv2.putText(
                canvas, label, (end_pt[0] + 4, end_pt[1] + 4),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA,
            )

    # 7. 左上角半透明信息面板
    gp = grasp_plan.grasp_pose
    pf = grasp_plan.p_front_base
    lines = [
        f"req={request_id or 'offline'}  slot={target_slot_id if target_slot_id is not None else '-'}  arm={grasp_plan.arm}",
        f"Z_cam={c_cam[2]:.3f}m | inliers={plane_fit.inlier_count}/{plane_fit.total_points} ({plane_fit.inlier_ratio * 100:.1f}%) | RMS={plane_fit.rms_residual_m * 1000:.2f}mm",
        f"front(base)=({pf[0]:.4f}, {pf[1]:.4f}, {pf[2]:.4f})m | patch={plane_fit.effective_patch_ratio * 100:.0f}% ({plane_fit.patch_point_count}pts)",
        f"grasp(base)=({gp.x:.4f}, {gp.y:.4f}, {gp.z:.4f})m | off(z={grasp_plan.z_offset_m:+.3f}, n={grasp_plan.normal_push_offset_m:+.3f})",
    ]
    panel_h = 22 * len(lines) + 14
    panel_w = min(w - 16, 760)
    hud = canvas.copy()
    cv2.rectangle(hud, (8, 8), (8 + panel_w, 8 + panel_h), (18, 18, 18), -1)
    cv2.addWeighted(hud, 0.70, canvas, 0.30, 0.0, canvas)
    for i, text in enumerate(lines):
        cv2.putText(
            canvas,
            text,
            (16, 30 + i * 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (235, 245, 240),
            1,
            cv2.LINE_AA,
        )

    return canvas


def show_2d_overlay(
    overlay_bgr: np.ndarray, window_name: str = "Grasp 2D Reprojection Overlay (Press any key)"
) -> None:
    """弹出 OpenCV 可缩放窗口展示 2D 重投影叠加图。"""
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window_name, min(1280, overlay_bgr.shape[1]), min(720, overlay_bgr.shape[0]))
    try:
        cv2.imshow(window_name, overlay_bgr)
        while cv2.getWindowProperty(window_name, cv2.WND_PROP_VISIBLE) >= 1:
            if cv2.waitKey(50) != -1:
                break
    finally:
        cv2.destroyWindow(window_name)
        cv2.waitKey(1)


def _populate_matplotlib_3d_axes(
    ax,
    plane_fit: PlaneFitResult,
    grasp_plan: GraspPlan,
    T_base_cam: np.ndarray,
    waypoints: Sequence[tuple[str, Pose6D]],
    request_id: str = "",
) -> None:
    r_bc = T_base_cam[:3, :3]
    t_bc = T_base_cam[:3, 3]

    inliers_base = plane_fit.inlier_points_cam @ r_bc.T + t_bc
    outliers_base = (
        plane_fit.outlier_points_cam @ r_bc.T + t_bc
        if plane_fit.outlier_points_cam.shape[0] > 0
        else np.empty((0, 3), dtype=np.float64)
    )

    # 下采样保证 3D 窗口交互流畅
    step_in = max(1, inliers_base.shape[0] // 3000)
    in_sub = inliers_base[::step_in]
    ax.scatter(
        in_sub[:, 0], in_sub[:, 1], in_sub[:, 2],
        c="#2ca02c", s=3, alpha=0.65, label=f"Inliers ({plane_fit.inlier_count})",
    )
    if outliers_base.shape[0] > 0:
        step_out = max(1, outliers_base.shape[0] // 1500)
        out_sub = outliers_base[::step_out]
        ax.scatter(
            out_sub[:, 0], out_sub[:, 1], out_sub[:, 2],
            c="#d62728", s=4, alpha=0.35, label=f"Outliers ({outliers_base.shape[0]})",
        )

    # 拟合平面网格
    p_front = grasp_plan.p_front_base
    rot = grasp_plan.rotation_base
    t1 = rot[:, 1]  # TCP +Y（水平切向）
    t2 = rot[:, 2]  # TCP +Z（竖直切向）
    rel = inliers_base - p_front
    u_span = float(np.clip(np.percentile(np.abs(rel @ t1), 95), 0.02, 0.15))
    v_span = float(np.clip(np.percentile(np.abs(rel @ t2), 95), 0.02, 0.15))
    uu, vv = np.meshgrid(np.linspace(-u_span, u_span, 5), np.linspace(-v_span, v_span, 5))
    grid = p_front[None, None, :] + uu[:, :, None] * t1[None, None, :] + vv[:, :, None] * t2[None, None, :]
    ax.plot_surface(
        grid[:, :, 0], grid[:, :, 1], grid[:, :, 2],
        color="#1f77b4", alpha=0.22, linewidth=0.4, edgecolor="#1f77b4",
    )

    # 正面中点与法线箭头
    ax.scatter([p_front[0]], [p_front[1]], [p_front[2]], c="black", s=45, label="Front center")
    n_in = grasp_plan.n_in_base
    ax.quiver(
        p_front[0], p_front[1], p_front[2],
        n_in[0], n_in[1], n_in[2],
        length=0.08, color="#ff7f0e", linewidth=2.0, arrow_length_ratio=0.25, label="Normal (+into box)",
    )

    # 只画目标点示意，重合点（例如伸入和抬回）共用一个标签。
    wp_pts = np.array([pose.position for _, pose in waypoints]).reshape(-1, 3)
    if waypoints:
        ax.plot(
            *wp_pts.T, "-o", color="#9467bd", linewidth=2.0, markersize=6,
            label=f"TCP targets ({len(waypoints)})",
        )
        labels = {}
        for index, ((name, _), pt) in enumerate(zip(waypoints, wp_pts), 1):
            labels.setdefault(tuple(pt.round(6)), []).append(f"{index} {name}")
        for (x, y, z), names in labels.items():
            ax.text(x, y, z + 0.008, " / ".join(names), fontsize=8, color="#333333")

    # grasp_pose 三色 TCP 坐标轴
    gp = grasp_plan.grasp_pose.position
    for axis_idx, col, lbl in ((0, "r", "TCP +X"), (1, "g", "TCP +Y"), (2, "b", "TCP +Z")):
        v = rot[:, axis_idx]
        ax.quiver(
            gp[0], gp[1], gp[2], v[0], v[1], v[2],
            length=0.06, color=col, linewidth=2.2, arrow_length_ratio=0.25, label=lbl,
        )

    # 等比例坐标范围（避免旋转畸变）
    all_pts = np.vstack([in_sub, wp_pts, p_front[None, :]])
    center = 0.5 * (all_pts.min(axis=0) + all_pts.max(axis=0))
    half_extent = max(0.12, 0.55 * float(np.max(all_pts.max(axis=0) - all_pts.min(axis=0))))
    ax.set_xlim(center[0] - half_extent, center[0] + half_extent)
    ax.set_ylim(center[1] - half_extent, center[1] + half_extent)
    ax.set_zlim(center[2] - half_extent, center[2] + half_extent)
    try:
        ax.set_box_aspect((1.0, 1.0, 1.0))
    except Exception:
        pass

    ax.set_xlabel("base_link X (m)")
    ax.set_ylabel("base_link Y (m)")
    ax.set_zlabel("base_link Z (m)")
    ax.set_title(
        f"3D Grasp Verification [{request_id or 'offline'}] | arm={grasp_plan.arm} | "
        f"RMS={plane_fit.rms_residual_m * 1000:.2f} mm"
    )
    ax.legend(loc="upper right", fontsize=7)


def _show_3d_open3d(
    plane_fit: PlaneFitResult,
    grasp_plan: GraspPlan,
    T_base_cam: np.ndarray,
    waypoints: Sequence[tuple[str, Pose6D]],
) -> bool:
    """尝试使用 Open3D 展示交互式 3D 点云与抓姿；未安装时返回 False 回退 Matplotlib。"""
    try:
        import open3d as o3d  # type: ignore
    except ImportError:
        logger.warning("未安装 open3d，自动回退至 matplotlib 3D 可视化。")
        return False

    r_bc = T_base_cam[:3, :3]
    t_bc = T_base_cam[:3, 3]
    geoms = []

    pcd_in = o3d.geometry.PointCloud()
    pcd_in.points = o3d.utility.Vector3dVector(plane_fit.inlier_points_cam @ r_bc.T + t_bc)
    pcd_in.paint_uniform_color([0.15, 0.75, 0.25])
    geoms.append(pcd_in)

    if plane_fit.outlier_points_cam.shape[0] > 0:
        pcd_out = o3d.geometry.PointCloud()
        pcd_out.points = o3d.utility.Vector3dVector(plane_fit.outlier_points_cam @ r_bc.T + t_bc)
        pcd_out.paint_uniform_color([0.85, 0.2, 0.2])
        geoms.append(pcd_out)

    # TCP 坐标架（grasp_pose）
    tcp_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.07)
    tcp_frame.transform(grasp_plan.grasp_pose.to_matrix())
    geoms.append(tcp_frame)

    wp_pts = [pose.position for _, pose in waypoints]
    if wp_pts:
        targets = o3d.geometry.PointCloud()
        targets.points = o3d.utility.Vector3dVector(wp_pts)
        targets.paint_uniform_color([0.55, 0.25, 0.85])
        geoms.append(targets)
    if len(wp_pts) > 1:
        line_set = o3d.geometry.LineSet(
            points=o3d.utility.Vector3dVector(wp_pts),
            lines=o3d.utility.Vector2iVector([[i - 1, i] for i in range(1, len(wp_pts))]),
        )
        line_set.paint_uniform_color([0.55, 0.25, 0.85])
        geoms.append(line_set)

    o3d.visualization.draw_geometries(geoms, window_name="Grasp 3D Scene (base_link)")
    return True


def show_3d_scene(
    plane_fit: PlaneFitResult,
    grasp_plan: GraspPlan,
    T_base_cam: np.ndarray,
    *,
    actions: Sequence[tuple[str, str, Pose6D | float]] = (),
    viewer_backend: str = "matplotlib",
    show: bool = True,
    save_path: Optional[str | Path] = None,
    request_id: str = "",
) -> None:
    """展示 base_link 下的点云、拟合平面、法线和动作列表中的 TCP 目标。"""
    backend = str(viewer_backend).lower().strip()
    waypoints = [(name, goal) for _, name, goal in actions if isinstance(goal, Pose6D)]

    # 若要求落盘静态 3D 截图，使用无头 FigureCanvasAgg 安全渲染保存（不依赖 $DISPLAY）
    if save_path is not None:
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.figure import Figure

        fig = Figure(figsize=(8.5, 7.0), dpi=130)
        FigureCanvasAgg(fig)
        ax = fig.add_subplot(111, projection="3d")
        _populate_matplotlib_3d_axes(ax, plane_fit, grasp_plan, T_base_cam, waypoints, request_id=request_id)
        out = Path(save_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        fig.tight_layout()
        fig.savefig(out)

    if not show:
        return

    if backend == "open3d":
        if _show_3d_open3d(plane_fit, grasp_plan, T_base_cam, waypoints):
            return

    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(9.0, 7.2))
    ax = fig.add_subplot(111, projection="3d")
    _populate_matplotlib_3d_axes(ax, plane_fit, grasp_plan, T_base_cam, waypoints, request_id=request_id)
    fig.tight_layout()
    plt.show()


def save_debug_bundle(
    debug_dir: str | Path,
    request_id: str,
    *,
    orig_rgb: Optional[np.ndarray] = None,
    lane_warp_rgb: Optional[np.ndarray] = None,
    left_rect: Optional[np.ndarray] = None,
    right_rect: Optional[np.ndarray] = None,
    target_mask_orig: Optional[np.ndarray] = None,
    disparity: Optional[np.ndarray] = None,
    overlay_2d: Optional[np.ndarray] = None,
    plane_fit: Optional[PlaneFitResult] = None,
    grasp_plan: Optional[GraspPlan] = None,
    actions: Sequence[tuple[str, str, Pose6D | float]] = (),
    T_base_cam: Optional[np.ndarray] = None,
    homography_H: Optional[np.ndarray] = None,
    extra_meta: Optional[Dict[str, Any]] = None,
    save_3d_snapshot: bool = True,
) -> Path:
    """将本次抓取全部中间图像、视差数组、2D/3D 验收图与元数据落盘至 debug_dumps/<request_id>/。"""
    out_dir = Path(debug_dir) / request_id
    out_dir.mkdir(parents=True, exist_ok=True)

    if orig_rgb is not None:
        cv2.imwrite(str(out_dir / "orig_rgb.png"), orig_rgb)
    if lane_warp_rgb is not None:
        cv2.imwrite(str(out_dir / "lane_warp_rgb.png"), lane_warp_rgb)
    if left_rect is not None:
        cv2.imwrite(str(out_dir / "left_rect.png"), left_rect)
    if right_rect is not None:
        cv2.imwrite(str(out_dir / "right_rect.png"), right_rect)
    if target_mask_orig is not None:
        cv2.imwrite(str(out_dir / "target_mask_orig.png"), target_mask_orig)
    if disparity is not None:
        np.save(out_dir / "disparity_f16.npy", np.asarray(disparity, dtype=np.float16))
        cv2.imwrite(str(out_dir / "disparity_vis.png"), render_disparity_colormap(disparity))
    if overlay_2d is not None:
        cv2.imwrite(str(out_dir / "overlay_2d.png"), overlay_2d)

    if save_3d_snapshot and plane_fit is not None and grasp_plan is not None and T_base_cam is not None:
        show_3d_scene(
            plane_fit,
            grasp_plan,
            T_base_cam,
            actions=actions,
            show=False,
            save_path=out_dir / "scene_3d.png",
            request_id=request_id,
        )

    summary: Dict[str, Any] = {"request_id": request_id}
    if homography_H is not None:
        summary["homography_H"] = np.asarray(homography_H, dtype=np.float64).tolist()
    if T_base_cam is not None:
        summary["T_base_cam"] = np.asarray(T_base_cam, dtype=np.float64).tolist()
    if plane_fit is not None:
        summary["plane_fit"] = {
            "center_cam": plane_fit.center_cam.tolist(),
            "normal_cam": plane_fit.normal_cam.tolist(),
            "plane_d": plane_fit.plane_d,
            "inlier_count": plane_fit.inlier_count,
            "total_points": plane_fit.total_points,
            "inlier_ratio": plane_fit.inlier_ratio,
            "rms_residual_m": plane_fit.rms_residual_m,
            "mask_centroid_uv": list(plane_fit.mask_centroid_uv),
            "mask_bbox_xyxy": list(plane_fit.mask_bbox_xyxy),
            "center_patch_xyxy": list(plane_fit.center_patch_xyxy),
            "effective_patch_ratio": plane_fit.effective_patch_ratio,
            "patch_point_count": plane_fit.patch_point_count,
            "patch_expanded": plane_fit.patch_expanded,
            "quality_ok": plane_fit.quality_ok,
            "warnings": list(plane_fit.warnings),
        }
    if grasp_plan is not None:
        summary["grasp_plan"] = grasp_plan.to_dict()
        summary["grasp_plan"]["waypoints"] = {
            name: goal.to_dict() for _, name, goal in actions if isinstance(goal, Pose6D)
        }
        summary["grasp_plan"]["actions"] = [
            {"mode": mode, "name": name, "target": goal.to_dict() if isinstance(goal, Pose6D) else goal}
            for mode, name, goal in actions
        ]
    if extra_meta:
        summary["meta"] = extra_meta

    with (out_dir / "result_summary.json").open("w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    return out_dir
