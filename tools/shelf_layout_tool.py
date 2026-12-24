#!/usr/bin/env python3
"""货架实测标注工具（v2.0）。运行 python3 tools/shelf_layout_tool.py 启动离线网页。

在 X–Z 正视图中由通用开口、板厚与可选边距推导各通道左下内角。
平贴 AprilTag 按码族和 ID 显示实际码图，选择贴法后生成定位器使用的刚体变换。
在 X–Y 俯视图中拖出三个放置点的朝向，手动填写共用放手高度。
只有在网页中确认写入后才备份原文件并保存。
可用 --file 指定 YAML 文件，用 --host、--port 设置监听地址。
"""

from __future__ import annotations

import argparse
import copy
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import shutil
import sys
import threading
import webbrowser
from typing import Any, Dict, List, Tuple
from urllib.parse import parse_qs, urlsplit

import yaml


DEFAULT_LAYOUT_PATH = (
    Path(__file__).resolve().parent.parent / "config" / "coffee_shelf_layout.yaml"
)
# 默认定位参数（v2.0 front_bottom_left 原点约定，单位 m）。
DEFAULT_GRID_CENTER = [-0.0525, 0.0, -0.140]
DEFAULT_FIRST_LANE = [-0.4445, 0.0, -0.620]
DEFAULT_LAST_LANE = [0.3395, 0.0, 0.340]


# ==============================================================================
# 刚体 SE(3) 数学工具（标准 XYZ 固定角 / ZYX 欧拉角: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)）
# ==============================================================================

def rpy_deg_to_mat(rpy_deg: List[float]) -> List[List[float]]:
    r, p, y = (math.radians(float(a)) for a in rpy_deg)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def mat_to_rpy_deg(R: List[List[float]]) -> List[float]:
    sy = -R[2][0]
    sy_clamped = max(-1.0, min(1.0, sy))
    pitch = math.asin(sy_clamped)
    if abs(abs(sy_clamped) - 1.0) < 1e-7:
        roll = 0.0
        yaw = math.atan2(-R[0][1], R[1][1])
    else:
        roll = math.atan2(R[2][1], R[2][2])
        yaw = math.atan2(R[1][0], R[0][0])
    return [
        round(math.degrees(roll), 4),
        round(math.degrees(pitch), 4),
        round(math.degrees(yaw), 4),
    ]


def invert_pose(xyz_m: List[float], rpy_deg: List[float]) -> Dict[str, List[float]]:
    """计算刚体变换 T = (xyz, rpy) 的精确逆变换 T^{-1}。"""
    R = rpy_deg_to_mat(rpy_deg)
    # R^T
    Rt = [[R[j][i] for j in range(3)] for i in range(3)]
    t = [float(v) for v in xyz_m]
    t_inv = [
        -(Rt[0][0] * t[0] + Rt[0][1] * t[1] + Rt[0][2] * t[2]),
        -(Rt[1][0] * t[0] + Rt[1][1] * t[1] + Rt[1][2] * t[2]),
        -(Rt[2][0] * t[0] + Rt[2][1] * t[1] + Rt[2][2] * t[2]),
    ]
    return {
        "xyz_m": [round(v, 6) for v in t_inv],
        "rpy_deg": mat_to_rpy_deg(Rt),
    }


def _round_list(vals: List[float], digits: int = 6) -> List[float]:
    return [round(float(v), digits) for v in vals]


# ==============================================================================
# 货架与通道几何
# ==============================================================================

def resolve_lanes(layout: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    shelf = layout["shelf"]
    num_layers = int(shelf.get("num_layers", 4))
    num_lanes = int(shelf.get("num_lanes_per_layer", 8))
    ll = shelf["lane_layout"]
    mode = ll.get("mode", "uniform_center")
    layer_ov = ll.get("layer_overrides") or {}
    lane_ov = ll.get("lane_overrides") or {}

    uc = ll.get("uniform_center") or {}
    pitch_x = float(uc.get("pitch_x_m", 0.112))
    pitch_z = float(uc.get("pitch_z_m", 0.320))
    front_y = float(uc.get("front_y_m", 0.0))
    c_off = [float(v) for v in uc.get("center_offset_m", DEFAULT_GRID_CENTER)]

    tp = ll.get("two_point_anchors") or {}
    p0 = [float(v) for v in tp.get("first_lane_L1_C1_xyz_m", DEFAULT_FIRST_LANE)]
    p1 = [float(v) for v in tp.get("last_lane_L4_C8_xyz_m", DEFAULT_LAST_LANE)]

    geometry_overrides = shelf.get("lane_geometry_overrides_m", {})
    resolved: Dict[str, Dict[str, Any]] = {}
    for layer in range(1, num_layers + 1):
        lov = layer_ov.get(f"L{layer}") or {}
        for lane in range(1, num_lanes + 1):
            key = f"L{layer}_C{lane}"
            cov = lane_ov.get(key) or {}
            if mode == "two_point_anchors":
                u = (lane - 1) / float(num_lanes - 1) if num_lanes > 1 else 0.0
                v = (layer - 1) / float(num_layers - 1) if num_layers > 1 else 0.0
                bx = p0[0] + u * (p1[0] - p0[0])
                by = p0[1] + 0.5 * (u + v) * (p1[1] - p0[1])
                bz = p0[2] + v * (p1[2] - p0[2])
            else:
                bx = c_off[0] + (lane - (num_lanes + 1) / 2.0) * pitch_x
                by = c_off[1] + front_y
                bz = c_off[2] + (layer - (num_layers + 1) / 2.0) * pitch_z

            x = bx + float(lov.get("dx", 0.0)) + float(cov.get("dx", 0.0))
            y = by + float(lov.get("dy", 0.0)) + float(cov.get("dy", 0.0))
            z = bz + float(lov.get("dz", 0.0)) + float(cov.get("dz", 0.0))
            r = float(lov.get("droll", 0.0)) + float(cov.get("droll", 0.0))
            p = float(lov.get("dpitch", 0.0)) + float(cov.get("dpitch", 0.0))
            yw = float(lov.get("dyaw", 0.0)) + float(cov.get("dyaw", 0.0))

            resolved[key] = {
                "layer": layer,
                "lane": lane,
                "geometry_m": {**shelf["lane_geometry_m"], **geometry_overrides.get(key, {})},
                "pose_in_shelf_base": {
                    "xyz_m": _round_list([x, y, z]),
                    "rpy_deg": _round_list([r, p, yw], 4),
                },
            }
    return resolved


def positive_length(value: Any, name: str) -> float:
    length = float(value)
    if not math.isfinite(length) or length <= 0:
        raise ValueError(f"{name} 必须是大于零的有限数值")
    return length


def infer_front_grid(shelf: dict) -> Tuple[dict, bool]:
    """从旧布局反推板厚、边距。返回 False 表示套用规则网格会改变已有测量。"""
    ll = shelf["lane_layout"]
    uc = ll["uniform_center"]
    n, m = shelf["num_lanes_per_layer"], shelf["num_layers"]
    w, h = (shelf["lane_geometry_m"][k] for k in ("width_x", "height_z"))
    width, height = (shelf["outer_size_m"][k] for k in ("width_x", "height_z"))
    px, pz = uc["pitch_x_m"], uc["pitch_z_m"]
    cx, cy, cz = uc["center_offset_m"]
    x, z = cx - (n-1)*px/2, cz - (m-1)*pz/2
    flat = abs(cy + uc["front_y_m"]) < 1e-9
    if ll["mode"] == "two_point_anchors":
        first = ll["two_point_anchors"]["first_lane_L1_C1_xyz_m"]
        last = ll["two_point_anchors"]["last_lane_L4_C8_xyz_m"]
        x, y, z = first
        flat = abs(y) < 1e-9 and (n == m == 1 or abs(last[1]) < 1e-9)
        if n > 1:
            px = (last[0] - x) / (n-1)
        if m > 1:
            pz = (last[2] - z) / (m-1)
    values = {
        "gap_x": px - w, "gap_z": pz - h,
        "left": width/2 + x, "right": width/2 - (x + (n-1)*px + w),
        "bottom": height/2 + z, "top": height/2 - (z + (m-1)*pz + h),
    }
    regular = (flat and min(values.values()) >= -1e-9 and not ll["layer_overrides"]
               and not ll["lane_overrides"] and not shelf["lane_geometry_overrides_m"])
    # 重叠或越界的旧布局只能给出初值，交由用户显式转换。
    return {k: round(max(v, 0.0), 9) for k, v in values.items()}, regular


def apply_front_grid(shelf: dict) -> None:
    """由二维尺寸生成兼容旧读取器的外框、间距及左下内角网格。"""
    ll = shelf["lane_layout"]
    grid = ll["front_grid_m"]
    for key, value in grid.items():
        if key not in ("gap_x", "gap_z", "left", "right", "bottom", "top"):
            raise ValueError(f"未知的正面尺寸 {key}")
        grid[key] = float(value)
        if not math.isfinite(grid[key]) or grid[key] < 0:
            raise ValueError(f"{key} 必须是非负的有限数值")
    gx, gz = grid["gap_x"], grid["gap_z"]
    left, right = grid.get("left", gx), grid.get("right", gx)
    bottom, top = grid.get("bottom", gz), grid.get("top", gz)
    n, m = shelf["num_lanes_per_layer"], shelf["num_layers"]
    w = positive_length(shelf["lane_geometry_m"]["width_x"], "净宽")
    h = positive_length(shelf["lane_geometry_m"]["height_z"], "净高")
    px, pz = w + gx, h + gz
    width = left + n*w + (n-1)*gx + right
    height = bottom + m*h + (m-1)*gz + top
    shelf.setdefault("outer_size_m", {}).update(width_x=round(width, 9), height_z=round(height, 9))
    x, z = left - width/2, bottom - height/2
    ll["mode"] = "uniform_center"
    ll["uniform_center"] = {
        "pitch_x_m": round(px, 9), "pitch_z_m": round(pz, 9), "front_y_m": 0.0,
        "center_offset_m": _round_list([(left-right-w)/2, 0, (bottom-top-h)/2], 9),
    }
    ll["two_point_anchors"] = {
        "first_lane_L1_C1_xyz_m": _round_list([x, 0, z], 9),
        "last_lane_L4_C8_xyz_m": _round_list([x+(n-1)*px, 0, z+(m-1)*pz], 9),
    }
    ll["layer_overrides"], ll["lane_overrides"] = {}, {}
    shelf["lane_geometry_overrides_m"] = {}


def tag_count(data: dict) -> int:
    tags = data["apriltags"]
    return len(tags["items"]) + len(tags.get("planar_items", []))


def locator_detector() -> str:
    """与 shelf_locator 中的 detect_apriltags 使用相同的后端选择顺序。"""
    try:
        from pupil_apriltags import Detector
    except ImportError:
        return "OpenCV"
    return "pupil_apriltags"


def marker_png(family: str, tag_id: int) -> bytes:
    """生成定位器 OpenCV 字典中正向的黑框与编码，不含外侧白边。"""
    try:
        from cv2 import aruco, imencode
    except ImportError as exc:
        raise RuntimeError("显示实际码图需要带 aruco 模块的 OpenCV") from exc
    if family not in ("tag16h5", "tag25h9", "tag36h10", "tag36h11"):
        raise ValueError(f"不支持的 AprilTag 码族 {family}")
    if family == "tag36h10" and locator_detector() == "pupil_apriltags":
        raise ValueError("当前定位后端 pupil_apriltags 不支持 tag36h10")
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, "DICT_APRILTAG_" + family[3:]))
    count = dictionary.bytesList.shape[0]
    if not 0 <= tag_id < count:
        raise ValueError(f"{family} 的 ID 范围是 0 到 {count-1}")
    pixels = (dictionary.markerSize + 2) * 16
    if hasattr(aruco, "generateImageMarker"):
        marker = aruco.generateImageMarker(dictionary, tag_id, pixels)
    else:
        marker = aruco.drawMarker(dictionary, tag_id, pixels)
    ok, encoded = imencode(".png", marker)
    if not ok:
        raise RuntimeError("生成 AprilTag 码图失败")
    return encoded.tobytes()


def normalize_and_resolve(raw_layout: Dict[str, Any]) -> Tuple[Dict[str, Any], List[str]]:
    """同步 AprilTag 双向变换，并为每个通道生成左下角位姿与净尺寸。"""
    data = copy.deepcopy(raw_layout)
    warnings: List[str] = []
    if data.get("table") is not None:
        positive_length(data["table"].get("height_m") or 0, "放手高度")

    # 1. 同步每个 AprilTag 的 tag_to_shelf_base 与 tag_in_shelf_base，确保绝对一致
    tags_block = data.setdefault("apriltags", {})
    tags_block.setdefault("fusion", {}).setdefault("strategy", "multi_tag_pnp")
    raw_items = tags_block.get("items") or []
    seen_ids = set()
    cleaned_items: List[Dict[str, Any]] = []
    for item in raw_items:
        tid = int(item["id"])
        family = str(item.get("family", tags_block.get("default_family", "tag36h11")))
        if family == "tag36h10" and locator_detector() == "pupil_apriltags":
            warnings.append(f"Tag #{tid} 使用 tag36h10，需在 OpenCV 定位环境中保存并使用。")
        if (family, tid) in seen_ids:
            warnings.append(f"已知位姿标签 {family} 的 ID={tid} 重复，请核对。")
        seen_ids.add((family, tid))
        size_m = positive_length(item.get("size_m", tags_block.get("default_size_m", 0.05)), "黑框边长")
        if size_m <= 0.005 or size_m > 0.5:
            warnings.append(f"Tag #{tid} 尺寸 {size_m * 1000:.1f} mm 超出常规范围 (5~500 mm)。")

        t2s = item.get("tag_to_shelf_base")
        t_in_s = item.get("tag_in_shelf_base")
        if "front_rotation_cw_deg" in item:
            angle = item["front_rotation_cw_deg"]
            if isinstance(angle, bool) or angle not in (0, 90, 180, 270):
                raise ValueError(f"Tag #{tid} 的正面顺时针角度必须为 0、90、180 或 270")
            x, y, z = map(float, t_in_s["xyz_m"])
            if not all(map(math.isfinite, (x, z))) or y != 0:
                raise ValueError(f"Tag #{tid} 的中心必须位于货架 X–Z 正面")
            detector = locator_detector()
            if item.get("pose_detector", detector) != detector:
                warnings.append(f"Tag #{tid} 已按当前定位后端 {detector} 重新换算朝向。")
            item["pose_detector"] = detector
            # 同一张 OpenCV 原图，定位器的 OpenCV 分支从左上角开始，
            # pupil 分支经其现有角点重排后从右下角开始。
            pitch = (angle + (180 if detector == "pupil_apriltags" else 0)) % 360
            t_in_s_clean = {"xyz_m": _round_list([x, 0, z]), "rpy_deg": [90, pitch, 0]}
            t2s_clean = invert_pose(t_in_s_clean["xyz_m"], t_in_s_clean["rpy_deg"])
        elif t2s and "xyz_m" in t2s and "rpy_deg" in t2s:
            t2s_clean = {
                "xyz_m": _round_list(t2s["xyz_m"]),
                "rpy_deg": _round_list(t2s["rpy_deg"], 4),
            }
            t_in_s_clean = invert_pose(t2s_clean["xyz_m"], t2s_clean["rpy_deg"])
        elif t_in_s and "xyz_m" in t_in_s and "rpy_deg" in t_in_s:
            t_in_s_clean = {
                "xyz_m": _round_list(t_in_s["xyz_m"]),
                "rpy_deg": _round_list(t_in_s["rpy_deg"], 4),
            }
            t2s_clean = invert_pose(t_in_s_clean["xyz_m"], t_in_s_clean["rpy_deg"])
        else:
            raise ValueError(f"AprilTag #{tid} 缺少 tag_to_shelf_base 或 tag_in_shelf_base 字段")

        cleaned_items.append({
            **item,
            "id": tid,
            "label": str(item.get("label", f"Tag_{tid}")),
            "family": family,
            "size_m": round(size_m, 6),
            "tag_to_shelf_base": t2s_clean,
            "tag_in_shelf_base": t_in_s_clean,
        })
    cleaned_items.sort(key=lambda x: x["id"])
    tags_block["items"] = cleaned_items

    # 老定位器把 items 中每一项都当作已知刚体变换。未知编码朝向不可写入那里。
    planar = tags_block.setdefault("planar_items", [])
    for item in planar:
        tid = item["id"]
        if type(tid) is not int or tid < 0:
            raise ValueError("AprilTag ID 必须是非负整数")
        family = str(item.get("family", tags_block.get("default_family", "tag36h11")))
        item["family"] = family
        if (family, tid) in seen_ids:
            raise ValueError(f"{family} 的 AprilTag ID={tid} 重复")
        seen_ids.add((family, tid))
        item["size_m"] = positive_length(item["size_m"], "黑框边长")
        x, z = map(float, item["center_xz_m"])
        if not all(map(math.isfinite, (x, z))):
            raise ValueError(f"Tag #{tid} 的 X、Z 必须是有限数值")
        item["center_xz_m"] = _round_list([x, z])
    planar.sort(key=lambda item: (item["family"], item["id"]))
    if planar:
        tags_block["planar_mount"] = {
            "frame": "shelf_base", "plane_y_m": 0.0, "outward_normal_xyz": [0, -1, 0],
            "upright_xyz": [0, 0, 1], "allowed_in_plane_rotations_deg": [0, 90, 180, 270],
        }
    else:
        tags_block.pop("planar_mount", None)

    # 2. 校验行列数、原点约定并清理无效/越界的稀疏微调
    shelf = data["shelf"]
    ll = shelf["lane_layout"]
    for key, default in (("num_layers", 4), ("num_lanes_per_layer", 8)):
        count = float(shelf.get(key, default))
        if not count.is_integer() or count < 1:
            raise ValueError("货架的层数、列数必须是正整数")
        shelf[key] = int(count)
    origin = ll.get("origin", "front_bottom_left")
    if origin != "front_bottom_left":
        raise ValueError(f"仅支持 v2.0 front_bottom_left 通道原点约定，当前为 {origin!r}")
    ll["origin"] = "front_bottom_left"
    if "front_grid_m" in ll:
        apply_front_grid(shelf)

    valid_layers = {f"L{layer}" for layer in range(1, shelf["num_layers"] + 1)}
    valid_lanes = {
        f"L{layer}_C{lane}"
        for layer in range(1, shelf["num_layers"] + 1)
        for lane in range(1, shelf["num_lanes_per_layer"] + 1)
    }
    for ov_key, allowed in (("layer_overrides", valid_layers), ("lane_overrides", valid_lanes)):
        raw_ov = ll.get(ov_key) or {}
        cleaned_ov = {}
        for k, v in raw_ov.items():
            if str(k) not in allowed or not isinstance(v, dict):
                continue
            vals = {fk: round(float(fv), 6) for fk, fv in v.items() if abs(float(fv)) > 1e-7}
            if vals:
                cleaned_ov[str(k)] = vals
        ll[ov_key] = cleaned_ov

    for block in ("outer_size_m", "lane_geometry_m"):
        axes = ["width_x", "height_z"]
        if "depth_y" in shelf[block]:
            axes.append("depth_y")
        for axis in axes:
            shelf[block][axis] = positive_length(shelf[block][axis], f"{block}.{axis}")
    ll.setdefault("mode", "uniform_center")
    if ll["mode"] not in ("uniform_center", "two_point_anchors"):
        raise ValueError(f"未知的通道定位方式 {ll['mode']}")
    uniform = ll.setdefault("uniform_center", {})
    uniform["front_y_m"] = float(uniform.get("front_y_m", 0.0))
    for key, default in (("pitch_x_m", 0.112), ("pitch_z_m", 0.320)):
        uniform[key] = positive_length(uniform.get(key, default), key)
    anchors = ll.setdefault("two_point_anchors", {})
    for block, key, default_xyz in (
        (uniform, "center_offset_m", DEFAULT_GRID_CENTER),
        (anchors, "first_lane_L1_C1_xyz_m", DEFAULT_FIRST_LANE),
        (anchors, "last_lane_L4_C8_xyz_m", DEFAULT_LAST_LANE),
    ):
        block[key] = [float(v) for v in block.get(key, default_xyz)]
    raw_size_ov = shelf.get("lane_geometry_overrides_m") or {}
    size_overrides: Dict[str, Dict[str, float]] = {}
    for key, dims in raw_size_ov.items():
        if str(key) not in valid_lanes or not isinstance(dims, dict):
            continue
        cleaned_dims: Dict[str, float] = {}
        for axis in dims:
            if axis not in ("width_x", "height_z"):
                raise ValueError(f"{key} 不支持尺寸 {axis}")
            cleaned_dims[axis] = positive_length(dims[axis], f"{key}.{axis}")
        if cleaned_dims:
            size_overrides[str(key)] = cleaned_dims
    shelf["lane_geometry_overrides_m"] = size_overrides

    convention = data.setdefault("coordinate_convention", {})
    convention.setdefault("shelf_base", "货架正面外框几何中心：+X 向右，+Y 向里，+Z 向上")
    convention["lane_frame"] = "通道开口前沿左下内角：+X 向右，+Y 向里，+Z 向上"
    data["schema_version"] = "2.0"
    lanes = resolve_lanes(data)
    data.setdefault("resolved", {})["lanes"] = lanes

    outer = shelf["outer_size_m"]
    for key, lane in lanes.items():
        pose = lane["pose_in_shelf_base"]
        x, _, z = pose["xyz_m"]
        rotation = rpy_deg_to_mat(pose["rpy_deg"])
        geom = lane["geometry_m"]
        corners = [(w, h) for w in (0, geom["width_x"]) for h in (0, geom["height_z"])]
        if any(abs(x + rotation[0][0]*w + rotation[0][2]*h) > outer["width_x"]/2 + 1e-4
               or abs(z + rotation[2][0]*w + rotation[2][2]*h) > outer["height_z"]/2 + 1e-4
               for w, h in corners):
            warnings.append(f"通道 {key} 超出货架外框，请核对净尺寸、原点或间距。")
            break

    return data, warnings


def dump_layout_yaml(data: Dict[str, Any]) -> str:
    header = (
        "# ==============================================================================\n"
        "# 货架正面实测标注（单位 m）\n"
        "# front_grid_m 给出开口间的板厚与可选边距，resolved.lanes 为生成的通道坐标。\n"
        "# apriltags.items 保存已确定贴法的标签位姿，供 ShelfLocator 读取。\n"
        "# front_rotation_cw_deg 是面对货架时，相对 OpenCV 正向码图的顺时针角度。\n"
        "# planar_items 中的旧标注可在编辑器内补选朝向。\n"
        "# table 原点为桌面近侧左角，相对货架中心。放置点相对桌面，height_m 为 TCP 离桌面的高度。\n"
        "# ==============================================================================\n\n"
    )
    body = yaml.safe_dump(
        data,
        allow_unicode=True,
        sort_keys=False,
        default_flow_style=None,
        width=110,
    )
    return header + body


def read_layout(path: Path) -> Tuple[Dict[str, Any], List[str]]:
    with path.open("r", encoding="utf-8") as f:
        return normalize_and_resolve(yaml.safe_load(f) or {})


def load_layout_file(path: Path) -> Dict[str, Any]:
    data, _ = read_layout(path)
    return data


def save_layout_file(path: Path, raw_layout: Dict[str, Any]) -> Tuple[Dict[str, Any], List[str], str]:
    data, warnings = normalize_and_resolve(raw_layout)
    yaml_text = dump_layout_yaml(data)
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        backup_path = path.with_suffix(path.suffix + ".bak")
        shutil.copy2(path, backup_path)
    tmp_path = path.with_suffix(path.suffix + ".tmp")
    with tmp_path.open("w", encoding="utf-8") as f:
        f.write(yaml_text)
    os.replace(tmp_path, path)
    return data, warnings, yaml_text


# ==============================================================================
# 内嵌纯离线 HTML / CSS / SVG / JS 可视化标注应用（无任何外网依赖）
# ==============================================================================

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>货架实测标注</title>
<style>
  :root { --bg:#f4f6f6; --panel:#fff; --border:#d7dede; --text:#202e32; --muted:#52646b; --accent:#066f65; --ok:#08695e; --tag:#89581c; --warn:#805515; }
  * { box-sizing:border-box; }
  body { margin:0; background:var(--bg); color:var(--text); font:14px/1.5 "Noto Sans CJK SC","Microsoft YaHei",sans-serif; }
  header, .actions, .brand, .card-title, .toolbar, .tag-head, .modal-head, .modal-foot, .legend { display:flex; align-items:center; gap:12px; }
  header { justify-content:space-between; padding:12px clamp(14px,3vw,46px); background:white; border-bottom:1px solid var(--border); }
  h1, h2, h3, p { margin:0; }
  h1 { font-size:19px; letter-spacing:.02em; }
  h2 { font-size:17px; }
  h3, .card-title { font-size:14px; font-weight:650; }
  .brand { min-width:0; }
  .filepath { max-width:30vw; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; }
  .filepath, .hint, .units, .badge { color:var(--muted); font-size:12px; }
  .badge.dirty { color:var(--warn); }
  button, input, select { font:inherit; color:inherit; }
  button, select, input { border:1px solid #b9c7c7; border-radius:5px; background:white; }
  button, select { cursor:pointer; }
  button { padding:6px 11px; }
  button:hover, select:hover { border-color:var(--accent); color:var(--accent); }
  button.primary, button.success { background:var(--accent); color:white; border-color:var(--accent); }
  button.danger { color:#944335; }
  button.sm, select { font-size:12px; }
  :focus-visible { outline:2px solid var(--accent); outline-offset:2px; }
  .workspace { max-width:1560px; margin:22px auto; padding:0 clamp(14px,3vw,46px); display:grid; grid-template-columns:minmax(0,1fr) minmax(300px,355px); gap:18px; align-items:start; }
  .sheet, .sidebar { background:white; border:1px solid var(--border); border-radius:8px; min-width:0; }
  .toolbar, .card-title, .tag-head, .modal-head { justify-content:space-between; }
  .toolbar { padding:17px 20px; border-bottom:1px solid var(--border); flex-wrap:wrap; }
  .view-controls { display:flex; align-items:center; gap:12px; }
  .view-controls details { position:relative; font-size:12px; }
  .view-controls summary { padding:4px; }
  .view-controls .layers { position:absolute; z-index:1; right:0; padding:8px 12px; background:white; border:1px solid var(--border); border-radius:5px; white-space:nowrap; }
  .layers label { display:block; cursor:pointer; }
  select { padding:5px 7px; }
  .main-svg { display:block; width:100%; height:clamp(320px,53vh,640px); }
  #svg-table { touch-action:none; user-select:none; }
  #table-plane { cursor:crosshair; }
  #place-points input[type=number] { width:100%; padding:5px; }
  #place-points label { white-space:nowrap; cursor:pointer; }
  #place-points tr:has(:checked) { background:#e4f4ee; }
  #place-points input[type=radio] { accent-color:var(--accent); }
  #tab-table input:invalid:not(:focus) { border-color:#b9c7c7; }
  svg text { font-family:"Noto Sans CJK SC",sans-serif; }
  .legend { padding:8px 20px 14px; flex-wrap:wrap; font-size:12px; color:var(--muted); gap:4px 16px; }
  .legend b { color:var(--accent); }
  .selection { border-top:1px solid var(--border); padding:15px 20px; display:flex; flex-wrap:wrap; align-items:center; justify-content:space-between; gap:12px; }
  #opening { display:block; width:178px; height:100px; }
  .coords { font-variant-numeric:tabular-nums; }
  .tabs { display:flex; border-bottom:1px solid var(--border); }
  .tab { flex:1; border:0; border-bottom:2px solid transparent; padding:12px 4px; border-radius:0; color:var(--muted); background:none; }
  .tab.active { color:var(--accent); font-weight:700; border-bottom-color:var(--accent); }
  .tab-body { padding:0 16px; }
  .card { padding:14px 0; display:grid; gap:8px; }
  .card + .card, .tab-body details { border-top:1px solid var(--border); }
  summary { padding:10px 0; cursor:pointer; font-weight:600; }
  details > .card { padding-top:2px; }
  .field, .tag-list, .modal-body { display:flex; flex-direction:column; gap:5px; }
  .field { min-width:0; font-size:12px; color:var(--muted); }
  .field input, .field select { width:100%; padding:6px 8px; font-size:14px; color:var(--text); font-variant-numeric:tabular-nums; }
  input:invalid { border-color:#ac4d32; }
  fieldset { border:0; padding:0; margin:0; min-width:0; }
  .grid2 { display:grid; gap:8px; }
  .grid2 { grid-template-columns:repeat(2,minmax(0,1fr)); }
  .tag-item { border:1px solid var(--border); border-radius:5px; padding:8px; }
  .tag-head { flex-wrap:wrap; gap:4px; }
  .tag-item p { overflow-wrap:anywhere; }
  .tag-angles { display:grid; grid-template-columns:repeat(4,minmax(0,1fr)); gap:6px; }
  .tag-angle { display:grid; justify-items:center; gap:5px; padding:8px 4px; border:2px solid var(--border); border-radius:6px; cursor:pointer; }
  .tag-angle:has(input:checked) { border-color:var(--accent); background:#eef7f5; }
  .tag-angle img { width:100%; max-width:74px; background:white; padding:4px; image-rendering:pixelated; }
  .tag-angle span { display:flex; align-items:center; gap:3px; font-size:12px; }
  .main-svg [data-lane] { cursor:pointer; }
  .main-svg.placing, .main-svg.placing [data-lane] { cursor:crosshair; }
  .warn-banner { display:none; background:#fff4dc; color:#714b12; font-size:13px; padding:7px 16px; }
  .warn-banner.show { display:block; }
  .modal-mask { display:none; position:fixed; inset:0; background:#172a3066; z-index:10; padding:15px; align-items:center; justify-content:center; }
  .modal-mask.show { display:flex; }
  .modal { background:white; border-radius:8px; width:100%; max-width:680px; max-height:90vh; display:flex; flex-direction:column; }
  .modal-head, .modal-foot { padding:12px 16px; }
  .modal-head { border-bottom:1px solid var(--border); font-weight:650; }
  .modal-foot { border-top:1px solid var(--border); justify-content:flex-end; }
  .modal-body { padding:14px 16px; gap:12px; overflow:auto; }
  .modal-body .card { padding:4px 0; }
  pre { background:var(--bg); padding:10px; overflow:auto; font-size:12px; }
  table { width:100%; border-collapse:collapse; font-size:12px; font-variant-numeric:tabular-nums; }
  td, th { text-align:right; padding:5px; border-bottom:1px solid var(--border); }
  td:first-child, th:first-child { text-align:left; }
  .toast { display:none; position:fixed; bottom:18px; left:50%; transform:translateX(-50%); background:#204e48; color:white; padding:8px 15px; border-radius:5px; z-index:20; }
  .toast.err { background:#894033; }
  .hidden { display:none !important; }
  @media(max-width:850px) {
    .workspace { grid-template-columns:minmax(0,1fr); margin:12px auto; gap:12px; }
    .filepath { display:none; }
    .main-svg { height:auto; min-height:215px; max-height:440px; }
  }
  @media(max-width:520px) {
    header { flex-wrap:wrap; gap:8px; }
    .toolbar,.selection { padding:10px 12px; }
    .legend { padding:6px 12px; }
    #opening { width:142px; }
    .actions { gap:6px; }
  }
</style>
</head>
<body>
  <header>
    <div class="brand"><h1>货架实测标注</h1><span id="hdr-filepath" class="filepath"></span></div>
    <div class="actions">
      <span id="hdr-dirty" class="badge" role="status"></span>
      <button id="btn-reload">重新读取</button>
      <button id="btn-save" class="success">预览并保存</button>
    </div>
  </header>
  <div id="warn-banner" class="warn-banner" role="status"></div>
  <div class="workspace">
    <main class="sheet">
      <div class="toolbar">
        <h2 id="view-title">货架正视图 <small class="units">X–Z · mm</small></h2>
        <div class="view-controls">
          <button id="switch-view" class="sm">桌面俯视图</button>
          <details id="front-layers"><summary>图层</summary><div class="layers">
            <label><input id="show-pitch" type="checkbox"> 间距标尺</label>
            <label><input id="show-grid" type="checkbox"> 100 mm 网格</label>
          </div></details>

        </div>
      </div>
      <div id="top-view" class="hidden">
        <svg id="svg-table" class="main-svg" aria-label="桌面俯视图，按下设置放置点，拖动设置朝向"></svg>
        <div class="legend"><b>桌面原点</b> 近侧左角　<span>沿 +X 为 0°，逆时针为正</span></div>
      </div>
      <div id="front-view">
      <svg id="svg-shelf" class="main-svg" aria-label="货架正面，点击开口选择通道，AprilTag 页可点选标签中心"></svg>
      <div class="legend">
        <span><b>lane_base</b>　选中通道前沿左下内角</span>
        <span><strong>shelf_base</strong>　货架正面几何中心</span>
        <span>+X 向右，+Z 向上，⊗ +Y 向里</span><span id="tag-legend" class="hidden">点击标签可编辑贴法</span>
      </div>
      <section class="selection">
        <div><h3 id="selected-key"></h3><p class="hint">左下内角相对货架中心 · mm</p><p id="detail-readout" class="coords"></p></div>
        <svg id="opening" viewBox="0 0 180 100" aria-label="选中通道的开口净宽和净高测量端点"></svg>
      </section>
      </div>
    </main>
    <aside class="sidebar">
      <div class="tabs">
        <button class="tab active" data-tab="shelf">实测尺寸</button>
        <button class="tab" data-tab="tags">AprilTag</button>
        <button class="tab" data-tab="table">桌面放置</button>
        <button class="tab" data-tab="summary">坐标表</button>
      </div>
      <div id="tab-shelf" class="tab-body">
        <div id="legacy-grid" class="card hidden">
          <p>原文件含单格微调、非共面通道或相互冲突的尺寸。当前图保留原测量。</p>
          <button id="convert-grid">用通用净尺寸重建规则网格</button>
        </div>
        <fieldset id="grid-fields">
          <section class="card">
            <h3>规则网格</h3>
            <div class="grid2">
              <label class="field">层数<input id="in-num-layers" type="number" step="1" min="1" max="20" required></label>
              <label class="field">每层列数<input id="in-num-lanes" type="number" step="1" min="1" max="30" required></label>
              <label class="field">通道净宽 · mm<input id="in-lane-w" type="number" step="any" min="0.001" required></label>
              <label class="field">通道净高 · mm<input id="in-lane-h" type="number" step="any" min="0.001" required></label>
              <label class="field">列间隔板厚 · mm<input id="in-gap-x" type="number" step="any" min="0" required></label>
              <label class="field">层间板厚 · mm<input id="in-gap-z" type="number" step="any" min="0" required></label>
            </div>
            <p class="hint">净宽、净高量开口内沿。板厚量相邻开口两条内沿之间的距离。</p>
          </section>
          <details id="margins"><summary>外框边距 · 可选</summary><div class="card">
            <p class="hint">从货架外沿量到最近开口内沿。留空时，左右沿用列间隔板厚，上下沿用层间板厚。</p>
            <div class="grid2">
              <label class="field">左 · mm<input id="edge-left" type="number" step="any" min="0"></label>
              <label class="field">右 · mm<input id="edge-right" type="number" step="any" min="0"></label>
              <label class="field">下 · mm<input id="edge-bottom" type="number" step="any" min="0"></label>
              <label class="field">上 · mm<input id="edge-top" type="number" step="any" min="0"></label>
            </div>
          </div></details>
        </fieldset>
        <section class="card">
          <h3>货架外框</h3><p id="outer-readout" class="coords"></p>
          <label class="field">查看通道<select id="lane-select"></select></label>
        </section>
      </div>
      <div id="tab-tags" class="tab-body hidden">
        <section class="card">
          <div class="card-title"><h3>AprilTag（<span id="tag-count">0</span>）</h3>
            <button id="btn-add-tag">＋ 添加</button></div>
          <p class="hint">在正视图点选黑框中心，或输入实测 X、Z，再选择与实物一致的码图。</p>
          <div id="tag-list" class="tag-list"></div>
          <p class="hint" id="locator-detector"></p>
        </section>
      </div>
      <div id="tab-table" class="tab-body hidden">
        <section class="card" id="table-frame">
          <h3>桌面坐标系</h3>
          <p class="hint">以桌面近侧左角为原点，输入相对货架中心的位置。桌面与货架同向时 yaw 为 0°。</p>
          <div class="grid2">
            <label class="field">原点 X · mm<input id="table-x" type="number" step="any" required></label>
            <label class="field">原点 Y · mm<input id="table-y" type="number" step="any" required></label>
            <label class="field">原点 Z · mm<input id="table-z" type="number" step="any" required></label>
            <label class="field">桌面 yaw · °<input id="table-yaw" type="number" step="any" required></label>
            <label class="field">宽度 X · mm<input id="table-width" type="number" step="any" min="0.001" required></label>
            <label class="field">深度 Y · mm<input id="table-depth" type="number" step="any" min="0.001" required></label>
          </div>
        </section>
        <section class="card">
          <h3>放置点</h3>
          <p class="hint">在俯视图按下确定位置，拖动箭头确定盒子朝向。选中编号可重新标注。</p>
          <table><thead><tr><th>点</th><th>X · mm</th><th>Y · mm</th><th>yaw · °</th></tr></thead>
            <tbody id="place-points"></tbody></table>
          <label class="field">放手高度 height · mm（必填，三点共用）<input id="table-height" type="number" step="any" min="0.001" required></label>
          <p class="hint">从桌面竖直向上量到放手时的 TCP。</p>
        </section>
      </div>
      <div id="tab-summary" class="tab-body hidden">
        <section class="card"><h3>通道左下内角 · mm</h3>
          <table><thead><tr><th>通道</th><th>X 向右</th><th>Z 向上</th></tr></thead><tbody id="tbl-lanes"></tbody></table>
        </section>
      </div>
    </aside>
  </div>

  <div id="modal-tag" class="modal-mask">
    <form id="tag-form" class="modal" style="max-width:460px">
      <div class="modal-head"><span id="modal-tag-title"></span>
        <button type="button" id="btn-close-tag-modal" aria-label="关闭">✕</button></div>
      <div class="modal-body">
        <div class="grid2">
          <label class="field">码族<select id="mt-family">
            <option>tag36h11</option><option>tag25h9</option><option>tag16h5</option><option value="tag36h10">tag36h10</option>
          </select></label>
          <label class="field">Tag ID<input id="mt-id" type="number" min="0" step="1" required></label>
        </div>
        <fieldset><legend>面对货架，选择与实物一致的图案</legend>
          <div id="tag-angles" class="tag-angles"></div>
          <p id="tag-edit-note" class="hint" role="status"></p>
        </fieldset>
        <div class="grid2">
          <label class="field">黑框边长 · mm<input id="mt-size" type="number" min="0.001" step="any" required></label>
          <label class="field">位置备注<input id="mt-label" type="text" placeholder="例如：左上横梁"></label>
        </div>
        <h3>黑框中心相对货架中心</h3>
        <div class="grid2">
          <label class="field">X 向右 · mm<input id="mt-x" type="number" step="any" required></label>
          <label class="field">Z 向上 · mm<input id="mt-z" type="number" step="any" required></label>
        </div>
      </div>
      <div class="modal-foot"><button type="button" id="btn-cancel-tag">取消</button>
        <button type="submit" class="primary" id="btn-confirm-tag">保存标注</button></div>
    </form>
  </div>

  <!-- Modal 2: Confirm Save to YAML File -->
  <div id="modal-save" class="modal-mask">
    <div class="modal">
      <div class="modal-head">
        <span>确认保存标注</span>
        <button id="btn-close-save-modal" class="sm">✕</button>
      </div>
      <div class="modal-body">
        <div id="ms-summary" class="hint" style="color:var(--text);"></div>
        <div id="ms-warnings" class="warn-banner" style="border-radius:8px; border:1px solid rgba(251,191,36,.45);"></div>
        <div class="hint">确认写入前会将磁盘上的原文件备份为 <code>.bak</code>。</div>
        <pre id="ms-yaml" class="yaml-preview"></pre>
      </div>
      <div class="modal-foot">
        <button id="btn-cancel-save">取消，继续调整</button>
        <button id="btn-confirm-save" class="success">确认写入文件</button>
      </div>
    </div>
  </div>

  <div id="toast" class="toast"></div>

<script>
// 服务端统一计算正视图、坐标表与 YAML 使用的几何。
const $ = id => document.getElementById(id);
const mm = m => +(m * 1000).toFixed(3);
const metres = input => +(input.valueAsNumber / 1000).toFixed(9);
const edges = ["left", "right", "bottom", "top"];
let layout, grid, view, filePath, detector, dirty = false;
let selectedLane = "L1_C1", tab = "shelf", editingTag = null;
let table, topView = false;
const slots = [1, 2, 3];
let angleRequest = 0, previewImageUrl;
let revision = 0, timer;
let previewBody;

function setDirty(value) {
  dirty = value;
  $("hdr-dirty").textContent = dirty ? "有未保存修改" : "已同步";
  $("hdr-dirty").classList.toggle("dirty", dirty);
}

function showToast(message, error = false) {
  const toast = $("toast");
  toast.textContent = message;
  toast.classList.toggle("err", error);
  toast.style.display = "block";
  clearTimeout(toast.timer);
  toast.timer = setTimeout(() => toast.style.display = "none", 3600);
}

function banner(message) {
  $("warn-banner").textContent = message;
  $("warn-banner").classList.toggle("show", Boolean(message));
}

async function api(path, body) {
  const response = await fetch(path, body === undefined ? {} : {
    method: "POST", headers: {"Content-Type": "application/json"}, body
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || response.statusText);
  return result;
}

function showTab(name) {
  tab = name;
  document.querySelectorAll(".tab").forEach(button => {
    const active = button.dataset.tab === name;
    button.classList.toggle("active", active);
    $("tab-" + button.dataset.tab).classList.toggle("hidden", !active);
  });
  $("svg-shelf").classList.toggle("placing", name === "tags");
  if (name !== "table" && topView) switchView(false);
}

function switchView(top) {
  topView = top;
  if (top) showTab("table");
  $("top-view").classList.toggle("hidden", !top);
  $("front-view").classList.toggle("hidden", top);
  $("front-layers").classList.toggle("hidden", top);
  $("switch-view").textContent = top ? "货架正视图" : "桌面俯视图";
  $("view-title").innerHTML = top ? '桌面俯视图 <small class="units">X–Y · mm</small>'
                                  : '货架正视图 <small class="units">X–Z · mm</small>';
  renderView();
}

function loadTable(data) {
  table = data;
  const [x,y,z] = data?.origin_xyz_m || [];
  for (const [key,value] of Object.entries({x,y,z, width:data?.width_m, depth:data?.depth_m, height:data?.height_m})) {
    $("table-" + key).value = value == null ? "" : mm(value);
  }
  $("table-yaw").value = data?.yaw_deg ?? 0;
  $("place-points").innerHTML = slots.map(n => {
    const p = data?.points[n-1];
    return `<tr><td><label><input type="radio" name="slot" value="${n}" ${n===1 ? "checked" : ""}> ${n}</label></td>
      <td><input aria-label="点 ${n} X" id="x-${n}" type="number" step="any" required value="${p ? mm(p.x_m) : ""}"></td>
      <td><input aria-label="点 ${n} Y" id="y-${n}" type="number" step="any" required value="${p ? mm(p.y_m) : ""}"></td>
      <td><input aria-label="点 ${n} yaw" id="yaw-${n}" type="number" step="any" required value="${p ? p.yaw_deg : ""}"></td></tr>`;
  }).join("");
}

function updateTable() {
  table = {
    origin_xyz_m: ["x","y","z"].map(axis => metres($("table-" + axis))),
    yaw_deg: $("table-yaw").valueAsNumber,
    width_m: metres($("table-width")), depth_m: metres($("table-depth")),
    height_m: metres($("table-height")),
    points: slots.map(n => ({
      x_m: metres($("x-" + n)), y_m: metres($("y-" + n)), yaw_deg: $("yaw-" + n).valueAsNumber
    }))
  };
  setDirty(true);
  renderView();
}

function edgeDefaults() {
  for (const edge of edges) {
    $("edge-" + edge).placeholder = mm(grid[edge === "left" || edge === "right" ? "gap_x" : "gap_z"]);
  }
}

function acceptLayout(result) {
  ++revision;
  clearTimeout(timer);
  layout = result.layout;
  loadTable(layout.table);
  detector = result.tag_detector;
  $("locator-detector").textContent = "当前定位后端 · " + detector;
  $("mt-family").querySelector('option[value="tag36h10"]').disabled = detector === "pupil_apriltags";
  const sh = layout.shelf;
  const model = sh.lane_layout.front_grid_m;
  grid = model || result.grid;
  const regular = Boolean(model) || result.regular;
  $("legacy-grid").classList.toggle("hidden", regular);
  $("grid-fields").disabled = !regular;
  $("in-num-layers").value = sh.num_layers;
  $("in-num-lanes").value = sh.num_lanes_per_layer;
  $("in-lane-w").value = mm(sh.lane_geometry_m.width_x);
  $("in-lane-h").value = mm(sh.lane_geometry_m.height_z);
  $("in-gap-x").value = mm(grid.gap_x);
  $("in-gap-z").value = mm(grid.gap_z);
  for (const edge of edges) $("edge-" + edge).value = grid[edge] == null ? "" : mm(grid[edge]);
  edgeDefaults();
  filePath = result.file_path;
  $("hdr-filepath").textContent = filePath.split("/").pop();
  $("hdr-filepath").title = filePath;
  const lanes = layout.resolved.lanes;
  delete layout.resolved.lanes;
  acceptGeometry(sh, lanes);
  renderTagList();
  banner((result.warnings || []).join("　"));
  setDirty(false);
}

function acceptGeometry(shelf, lanes) {
  view = {shelf, lanes};
  if (!lanes[selectedLane]) selectedLane = "L1_C1";
  $("lane-select").replaceChildren(...Object.keys(lanes).map(key => new Option(key, key)));
  $("lane-select").value = selectedLane;
  $("outer-readout").textContent = `宽 ${mm(shelf.outer_size_m.width_x)} mm　高 ${mm(shelf.outer_size_m.height_z)} mm`;
  $("tbl-lanes").innerHTML = Object.entries(lanes).map(([key, lane]) => {
    const [x,,z] = lane.pose_in_shelf_base.xyz_m;
    return `<tr><td>${key}</td><td>${mm(x)}</td><td>${mm(z)}</td></tr>`;
  }).join("");
  renderView();
}

function scheduleGeometry() {
  setDirty(true);
  const requested = ++revision;
  clearTimeout(timer);
  if ($("grid-fields").querySelector("input:invalid")) return;
  layout.shelf.lane_layout.front_grid_m = grid;
  timer = setTimeout(async () => {
    try {
      const result = await api("/api/resolve", JSON.stringify(layout));
      if (revision !== requested) return;
      acceptGeometry(result.shelf, result.lanes);
      banner(result.warnings.join("　"));
    } catch (e) {
      if (revision === requested) banner(e.message);
    }
  }, 50);
}

const allTags = () => [...layout.apriltags.planar_items, ...layout.apriltags.items];
const tagCenter = item => item.center_xz_m || [item.tag_in_shelf_base.xyz_m[0], item.tag_in_shelf_base.xyz_m[2]];
const markerUrl = (family, id) => "/api/marker?" + new URLSearchParams({family, id});

function mountedAngle(item) {
  if (item?.front_rotation_cw_deg != null) return item.front_rotation_cw_deg;
  const pose = item?.tag_in_shelf_base;
  if (!pose || Math.abs(pose.xyz_m[1]) > 1e-6) return null;
  const R = rpyDegToMat(pose.rpy_deg);
  if (Math.hypot(R[0][2], R[1][2]+1, R[2][2]) > 1e-5) return null;
  const degrees = Math.atan2(-R[2][0], R[0][0]) * 180 / Math.PI;
  const quarter = Math.round(degrees / 90) * 90;
  const offset = detector === "pupil_apriltags" ? 180 : 0;
  return Math.abs(degrees-quarter) < .001 ? (quarter+offset+360)%360 : null;
}

async function refreshAngles() {
  const request = ++angleRequest;
  const family = $("mt-family").value, id = $("mt-id").valueAsNumber;
  const choices = $("tag-angles"), note = $("tag-edit-note");
  choices.replaceChildren();
  if (previewImageUrl) URL.revokeObjectURL(previewImageUrl);
  $("btn-confirm-tag").disabled = true;
  if (!$("mt-id").validity.valid) {
    note.textContent = "请输入有效的标签 ID。";
    return;
  }
  note.textContent = "正在读取码图…";
  try {
    const response = await fetch(markerUrl(family, id));
    if (!response.ok) throw new Error((await response.json()).error);
    const blob = await response.blob();
    if (request !== angleRequest) return;
    previewImageUrl = URL.createObjectURL(blob);
    const previous = editingTag?.family === family && editingTag.id === id ? mountedAngle(editingTag) : null;
    for (const angle of [0, 90, 180, 270]) {
      const label = document.createElement("label");
      label.className = "tag-angle";
      label.innerHTML = `<img alt=""><span><input type="radio" name="angle" value="${angle}" required>${angle}°</span>`;
      const image = label.querySelector("img");
      image.src = previewImageUrl;
      image.style.transform = `rotate(${angle}deg)`;
      label.querySelector("input").checked = angle === previous;
      choices.append(label);
    }
    note.textContent = editingTag?.tag_in_shelf_base && mountedAngle(editingTag) === null
      ? "此标签已有三维位姿。选择图案并确认后会按货架正面平贴保存。" : "角度从左图开始，按顺时针计。";
    $("btn-confirm-tag").disabled = false;
  } catch (e) {
    if (request === angleRequest) note.textContent = e.message || "未能读取码图";
  }
}

function renderTagList() {
  const items = allTags();
  $("tag-count").textContent = items.length;
  const list = $("tag-list");
  list.replaceChildren();
  for (const item of items) {
    const card = document.createElement("div");
    card.className = "tag-item";
    card.innerHTML = '<div class="tag-head"><strong></strong><button class="sm edit">编辑</button><button class="sm danger">删除</button></div><p></p><small></small>';
    card.querySelector("strong").textContent = `${item.family} #${item.id}`;
    const [x,z] = tagCenter(item).map(mm);
    card.querySelector("p").textContent = `X ${x}　Z ${z}　边长 ${mm(item.size_m)} mm`;
    const angle = mountedAngle(item);
    const orientation = angle !== null ? `平贴 · 顺时针 ${angle}°` : (item.center_xz_m ? "待选朝向" : "已有三维位姿");
    card.querySelector("small").textContent = [item.label, orientation].filter(Boolean).join(" · ");
    card.querySelector(".edit").onclick = () => openTag(item);
    card.querySelector(".danger").onclick = () => {
      removeTag(item);
      setDirty(true);
      renderTagList();
      renderView();
    };
    list.append(card);
  }
}

function removeTag(item) {
  const tags = layout.apriltags;
  const list = item.center_xz_m ? tags.planar_items : tags.items;
  list.splice(list.indexOf(item), 1);
}

function openTag(item = null, point = null) {
  editingTag = item;
  const tags = layout.apriltags;
  const family = item?.family || tags.default_family || "tag36h11";
  let next = 0;
  const used = new Set(allTags().filter(t => t.family === family).map(t => t.id));
  while (used.has(next)) ++next;
  $("modal-tag-title").textContent = item ? `编辑 Tag #${item.id}` : "添加 AprilTag";
  $("mt-id").value = item?.id ?? next;
  const select = $("mt-family");
  if (![...select.options].some(option => option.value === family)) select.add(new Option(family, family));
  select.value = family;
  $("mt-size").value = mm(item?.size_m ?? tags.default_size_m ?? 0.05);
  $("mt-label").value = item?.label || "";
  const center = point || (item && tagCenter(item));
  $("mt-x").value = center ? mm(center[0]) : "";
  $("mt-z").value = center ? mm(center[1]) : "";
  $("modal-tag").classList.add("show");
  refreshAngles();
}

function confirmTag(event) {
  event.preventDefault();
  const family = $("mt-family").value, id = $("mt-id").valueAsNumber;
  if (allTags().some(t => t !== editingTag && t.family === family && t.id === id)) {
    showToast(`${family} 中已有 ID ${id}`, true);
    return;
  }
  const choice = $("tag-angles").querySelector("input:checked");
  if (!choice) { showToast("请选择与实物一致的图案", true); return; }
  const item = {
    ...editingTag, family, id, size_m: metres($("mt-size")), label: $("mt-label").value.trim(),
    front_rotation_cw_deg: Number(choice.value),
    tag_in_shelf_base: {xyz_m: [metres($("mt-x")), 0, metres($("mt-z"))]}
  };
  delete item.center_xz_m;
  delete item.tag_to_shelf_base;  // 服务端从本次所选位姿重新计算逆变换。
  if (editingTag) removeTag(editingTag);
  layout.apriltags.items.push(item);
  $("modal-tag").classList.remove("show");
  setDirty(true);
  renderTagList();
  renderView();
}
function rpyDegToMat(rpy) {
  const [r, p, y] = rpy.map(a => Number(a) * Math.PI / 180);
  const cr = Math.cos(r), sr = Math.sin(r);
  const cp = Math.cos(p), sp = Math.sin(p);
  const cy = Math.cos(y), sy = Math.sin(y);
  return [
    [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
    [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
    [-sp,   cp*sr,            cp*cr]
  ];
}

function frontPoint(pose, R, dx, dy, dz) {
  const [x,,z] = pose.xyz_m;
  return [x + R[0][0]*dx + R[0][1]*dy + R[0][2]*dz,
          z + R[2][0]*dx + R[2][1]*dy + R[2][2]*dz];
}

function corners(pose, width, height, tag = false) {
  const R = rpyDegToMat(pose.rpy_deg);
  return [[0,0],[1,0],[1,1],[0,1]].map(([u,v]) => tag
    ? frontPoint(pose,R,(u-.5)*width,(v-.5)*height,0)
    : frontPoint(pose,R,u*width,0,v*height));
}

function line(x1,y1,x2,y2,attrs="") {
  return `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" ${attrs}/>`;
}

function svgText(x,y,value,attrs="") {
  return `<text x="${x}" y="${y}" text-anchor="middle" ${attrs}>${value}</text>`;
}

function frame(x,y,rpy,color,scaleX,scaleZ,name="") {
  const R = rpyDegToMat(rpy);
  const parts = [];
  let normal = "";
  ["X","Y","Z"].forEach((axis,i) => {
    const dx = R[0][i]*scaleX, dy = -R[2][i]*scaleZ;
    if (Math.hypot(R[0][i], R[2][i]) < .05) {
      normal = R[1][i] > 0 ? "⊗" : "⊙";
      return;
    }
    const norm = Math.hypot(dx,dy), ux = dx/norm, uy = dy/norm;
    const ex = x+23*ux, ey = y+23*uy;
    parts.push(line(x,y,ex,ey,`stroke="${color}" stroke-width="2"`));
    parts.push(`<path d="M${ex},${ey} l${-6*ux+3*uy},${-6*uy-3*ux} l${-6*uy},${6*ux} Z" fill="${color}"/>`);
    parts.push(svgText(ex+8*ux,ey+8*uy+4,axis,`fill="${color}" stroke="white" stroke-width="3" paint-order="stroke" font-size="12"`));
  });
  parts.push(`<circle cx="${x}" cy="${y}" r="4.5" fill="white" stroke="${color}" stroke-width="1.6"/>`);
  if (normal === "⊗") parts.push(`<path d="M${x-3},${y-3}l6,6m0,-6l-6,6" stroke="${color}"/>`);
  if (normal === "⊙") parts.push(`<circle cx="${x}" cy="${y}" r="1.8" fill="${color}"/>`);
  if (name) {
    const isShelf = name === "shelf_base";
    parts.push(svgText(isShelf ? x-7 : x+7, isShelf ? y+15 : y-8, name,
      `style="text-anchor:${isShelf ? "end" : "start"}" font-size="12" fill="${color}" stroke="white" stroke-width="3" paint-order="stroke"`));
  }
  return `<g pointer-events="none">${parts.join("")}</g>`;
}

// 桌面四角投影到货架 X–Y 平面，正视图和俯视图共用。
function tableCorners() {
  if (!table || $("table-frame").querySelector("input:invalid")) return null;
  const [x,y] = table.origin_xyz_m, w = table.width_m, d = table.depth_m;
  const a = table.yaw_deg * Math.PI/180, c = Math.cos(a), s = Math.sin(a);
  return [[0,0],[w,0],[w,d],[0,d]].map(([u,v]) => [x+c*u-s*v, y+s*u+c*v]);
}

function renderTableSVG() {
  const svg = $("svg-table"), corners = tableCorners();
  if (!corners) {
    svg.setAttribute("viewBox", "0 0 600 320");
    svg.innerHTML = svgText(300,160,"请在侧栏填写桌面原点、宽度和深度",'fill="#52646b"');
    return;
  }
  const shelf = view.shelf.outer_size_m, half = shelf.width_x/2, depth = shelf.depth_y || 0;
  const xs = corners.map(p => p[0]), ys = corners.map(p => p[1]);
  const left = Math.min(-half,...xs), right = Math.max(half,...xs);
  const bottom = Math.min(0,...ys), top = Math.max(depth,...ys);
  const s = Math.min(760/(right-left),400/(top-bottom));
  svg.setAttribute("viewBox", `${left*s-55} ${-top*s-55} ${(right-left)*s+110} ${(top-bottom)*s+110}`);
  svg.dataset.scale = s;
  const [x,y] = table.origin_xyz_m, w = table.width_m*s, d = table.depth_m*s;
  const active = +$("place-points").querySelector(":checked").value;
  const parts = [
    `<rect x="${-half*s}" y="${-depth*s}" width="${2*half*s}" height="${depth*s}" fill="#e1e7e6" stroke="#738784"/>`,
    line(-half*s,0,half*s,0,'stroke="#738784" stroke-width="3"'),
    svgText(0,-depth*s/2+5,"货架",'font-size="14" fill="#52646b"'),
    `<g id="table-plane" transform="translate(${x*s} ${-y*s}) rotate(${-table.yaw_deg})">
      <rect y="${-d}" width="${w}" height="${d}" fill="#eef7f5" stroke="#066f65" stroke-width="2"/>
      <path d="M0 0H32m-6 -4l6 4 -6 4 M0 0V-32m-4 6l4 -6 4 6" fill="none" stroke="#066f65" stroke-width="2"/>
      <circle r="4" fill="#066f65"/>
      <g font-size="13" fill="#066f65"><text x="36" y="16">+X</text><text x="-27" y="-34">+Y</text>
        ${svgText(w/2,30,mm(table.width_m)+" mm")}
        <text x="${w+9}" y="${-d/2}">${mm(table.depth_m)} mm</text></g>`
  ];
  table.points.forEach(({x_m,y_m,yaw_deg},i) => {
    if (![x_m,y_m,yaw_deg].every(Number.isFinite)) return;
    const color = active === i+1 ? "#066f65" : "#48616a";
    parts.push(`<g transform="translate(${x_m*s} ${-y_m*s})" fill="${color}">
      <path transform="rotate(${-yaw_deg})" d="M0 -2H31V-7L43 0 31 7V2H0Z"/>
      <circle r="12"/>${svgText(0,5,i+1,'font-size="14" fill="white"')}</g>`);
  });
  svg.innerHTML = parts.join("") + "</g>";
}

function renderShelfSVG(lanes) {
  const sh = view.shelf, outer = sh.outer_size_m;
  const sx = Math.min(760/outer.width_x, 400/outer.height_z), sz = sx;
  const halfW = outer.width_x*sx/2, halfH = outer.height_z*sz/2;
  let left=-halfW, right=halfW, top=-halfH, bottom=halfH;
  function points(world) {
    return world.map(([x,z]) => {
      x *= sx; const y = -z*sz;
      left = Math.min(left,x); right = Math.max(right,x);
      top = Math.min(top,y); bottom = Math.max(bottom,y);
      return `${x},${y}`;
    }).join(" ");
  }
  const parts = [`<rect x="${-halfW}" y="${-halfH}" width="${2*halfW}" height="${2*halfH}" fill="#e1e7e6" stroke="#738784" stroke-width="2"/>`];
  const selected = lanes[selectedLane];
  for (const [key,lane] of Object.entries(lanes)) {
    const geom = lane.geometry_m;
    const opening = corners(lane.pose_in_shelf_base, geom.width_x, geom.height_z);
    const active = lane === selected;
    parts.push(`<polygon data-lane="${key}" points="${points(opening)}" fill="${active ? "#d6eee7" : "white"}" stroke="${active ? "#066f65" : "#97a9a6"}" stroke-width="${active ? 2.3 : 1}"><title>${key} · ${mm(geom.width_x)} × ${mm(geom.height_z)} mm</title></polygon>`);
  }
  if ($("show-grid").checked) {
    const w = sx/10, h = sz/10;
    parts.push(`<defs><pattern id="shelf-grid" width="${w}" height="${h}" patternUnits="userSpaceOnUse">
      <path d="M${w} 0H0V${h}" fill="none" stroke="#b8c9c6"/></pattern></defs>
      <rect x="${-halfW}" y="${-halfH}" width="${2*halfW}" height="${2*halfH}" fill="url(#shelf-grid)" pointer-events="none"/>`);
  }
  const tags = allTags();
  $("tag-legend").classList.toggle("hidden", !tags.length);
  tags.forEach((tag, index) => {
    const [x,z] = tagCenter(tag);
    const h = tag.size_m/2;
    const outline = tag.center_xz_m || tag.front_rotation_cw_deg != null
      ? [[x-h,z-h],[x+h,z-h],[x+h,z+h],[x-h,z+h]]
      : corners(tag.tag_in_shelf_base,tag.size_m,tag.size_m,true);
    parts.push(`<g data-tid="${index}" style="cursor:pointer"><polygon points="${points(outline)}" fill="#f4e4bd" stroke="#89581c" stroke-width="1.5"/>`);
    const angle = mountedAngle(tag);
    if (angle !== null) {
      const url = markerUrl(tag.family, tag.id).replace("&", "&amp;");
      parts.push(`<image href="${url}" x="${(x-h)*sx}" y="${-(z+h)*sz}" width="${2*h*sx}" height="${2*h*sz}" transform="rotate(${angle} ${x*sx} ${-z*sz})" style="image-rendering:pixelated"/>`);
    }
    parts.push(svgText(x*sx, -(z+h)*sz-3, "#"+tag.id, 'font-size="12" fill="#674719" stroke="white" stroke-width="2" paint-order="stroke"'));
    parts.push("</g>");
  });
  function origin(key) {
    const [x,,z] = lanes[key].pose_in_shelf_base.xyz_m;
    return [x*sx, -z*sz];
  }
  const [x0,y0] = origin("L1_C1");
  const guides = 'stroke="#758985" stroke-width="1" stroke-dasharray="3 3"';
  const rule = 'stroke="#425c57" stroke-width="1.3"';
  const mark = (x,y) => `<circle cx="${x}" cy="${y}" r="2.4" fill="#425c57"/>`;
  parts.push('<g pointer-events="none" font-size="13" fill="#334c47">');
  const showPitch = $("show-pitch").checked;
  if (showPitch && lanes.L1_C2) {
    const [x1,y1] = origin("L1_C2"), y = bottom+17;
    parts.push(line(x0,y0,x0,y+4,guides), line(x1,y1,x1,y+4,guides), mark(x1,y1),
      line(x0,y,x1,y,rule),line(x0,y-4,x0,y+4,rule),line(x1,y-4,x1,y+4,rule),
      svgText((x0+x1)/2,y+19,`横距 ${mm((x1-x0)/sx)}`));
  }
  if (showPitch && lanes.L2_C1) {
    const [x1,y1] = origin("L2_C1"), x = left-17, yc=(y0+y1)/2;
    parts.push(line(x0,y0,x-4,y0,guides),line(x1,y1,x-4,y1,guides), mark(x1,y1),
      line(x,y0,x,y1,rule),line(x-4,y0,x+4,y0,rule),line(x-4,y1,x+4,y1,rule),
      svgText(x-8,yc,`层距 ${mm((y0-y1)/sz)}`,`transform="rotate(-90 ${x-8} ${yc})"`));
  }
  const colStep = Math.max(1, Math.ceil(32*sh.num_lanes_per_layer/(2*halfW)));
  const rowStep = Math.max(1, Math.ceil(18*sh.num_layers/(2*halfH)));
  for (const lane of Object.values(lanes)) {
    const key = `L${lane.layer}_C${lane.lane}`;
    const [x,y] = origin(key);
    if (lane.layer === sh.num_layers && (lane.lane-1)%colStep === 0) parts.push(svgText(x+lane.geometry_m.width_x*sx/2,top-10,"C"+lane.lane));
    if (lane.lane === sh.num_lanes_per_layer && (lane.layer-1)%rowStep === 0) parts.push(svgText(right+19,y-lane.geometry_m.height_z*sz/2+4,"L"+lane.layer));
  }
  parts.push("</g>", frame(0,0,[0,0,0],"#25383e",sx,sz,"shelf_base"));
  parts.push(frame(...origin(selectedLane),selected.pose_in_shelf_base.rpy_deg,"#066f65",sx,sz,"lane_base"));
  const tableXY = tableCorners();
  if (tableXY) {
    const [x,,z] = table.origin_xyz_m;
    parts.push(`<g pointer-events="none" fill="#066f65">
      <polyline points="${points(tableXY.map(([u]) => [u,z]))}" stroke="#066f65" stroke-width="5"/>
      <circle cx="${x*sx}" cy="${-z*sz}" r="5"/>
      ${svgText(x*sx,-z*sz-9,"桌面原点",'font-size="13" stroke="white" stroke-width="3" paint-order="stroke"')}</g>`);
  }
  const svg = $("svg-shelf");
  svg.dataset.scale = sx;
  svg.setAttribute("viewBox", `${left-56} ${top-49} ${right-left+112} ${bottom-top+106}`);
  svg.innerHTML = parts.join("");
}

function renderView() {
  if (!view) return;
  if (topView) return renderTableSVG();
  renderShelfSVG(view.lanes);
  const lane = view.lanes[selectedLane], g = lane.geometry_m;
  const [x,,z] = lane.pose_in_shelf_base.xyz_m.map(mm);
  $("selected-key").textContent = selectedLane;
  $("detail-readout").textContent = `X  ${x}　 Z  ${z}`;
  const scale = Math.min(92/g.width_x, 57/g.height_z);
  const w = g.width_x*scale, h = g.height_z*scale, x0 = 65, y0 = 69, x1 = x0+w, y1 = y0-h;
  const dx=x0-10, dy=y0+8;
  $("opening").innerHTML = `<rect x="${x0}" y="${y1}" width="${w}" height="${h}" fill="#eff7f4" stroke="#38877b"/>
    <g stroke="#536b65">${line(x0,dy,x1,dy)}${line(x0,dy-3,x0,dy+3)}${line(x1,dy-3,x1,dy+3)}
    ${line(dx,y0,dx,y1)}${line(dx-3,y0,dx+3,y0)}${line(dx-3,y1,dx+3,y1)}</g>
    <g font-size="11" fill="#33574e">${svgText((x0+x1)/2,dy+15,"净宽 "+mm(g.width_x))}
    ${svgText(dx-4,(y0+y1)/2+3,"净高 "+mm(g.height_z),'style="text-anchor:end"')}</g>`;
}

function bindEvents() {
  document.querySelectorAll(".tab").forEach(b => b.onclick = () => showTab(b.dataset.tab));
  $("switch-view").onclick = () => switchView(!topView);
  $("tab-table").oninput = e => {
    if (e.target.type === "radio") renderView();
    else updateTable();
  };
  const topSvg = $("svg-table");
  // 在桌面局部坐标中读鼠标位置，消去页面缩放和桌面自身的 yaw。
  const tablePoint = e => new DOMPoint(e.clientX, e.clientY)
    .matrixTransform($("table-plane").getScreenCTM().inverse());
  let start, slot;
  topSvg.onpointerdown = e => {
    if (e.button !== 0 || !e.target.closest("#table-plane")) return;
    start = tablePoint(e);
    const scale = topSvg.dataset.scale;
    if (start.x < 0 || start.y > 0 || start.x > table.width_m*scale || -start.y > table.depth_m*scale) return;
    topSvg.setPointerCapture(e.pointerId);
    slot = $("place-points").querySelector(":checked").value;
    $("x-" + slot).value = Math.round(1000*start.x/scale);
    $("y-" + slot).value = Math.round(-1000*start.y/scale);
    $("yaw-" + slot).value = 0;
    updateTable();
  };
  topSvg.onpointermove = topSvg.onpointerup = e => {
    if (!topSvg.hasPointerCapture(e.pointerId)) return;
    const p = tablePoint(e);
    const yaw = Math.atan2(start.y-p.y, p.x-start.x) * 180/Math.PI;
    $("yaw-" + slot).value = +yaw.toFixed(1);
    if (e.type === "pointerup") {
      const next = $("place-points").querySelector("tr:has(input:invalid) input[type=radio]");
      if (next) next.checked = true;
    }
    updateTable();
  };
  for (const id of ["show-pitch", "show-grid"]) $(id).onchange = renderView;
  $("lane-select").onchange = e => {
    selectedLane = e.target.value;
    renderView();
  };
  $("svg-shelf").onclick = e => {
    if (!view) return;
    const tag = e.target.closest("[data-tid]");
    if (tag) {
      showTab("tags");
      openTag(allTags()[Number(tag.dataset.tid)]);
    } else if (tab === "tags") {
      // 先消除浏览器对 viewBox 的缩放、居中与页面偏移，再还原为米。
      const svg = $("svg-shelf");
      const p = new DOMPoint(e.clientX, e.clientY).matrixTransform(svg.getScreenCTM().inverse());
      openTag(null, [p.x / svg.dataset.scale, -p.y / svg.dataset.scale]);
    } else {
      const lane = e.target.closest("[data-lane]");
      if (lane) {
        selectedLane = lane.dataset.lane;
        $("lane-select").value = selectedLane;
        renderView();
      }
    }
  };

  const fields = {
    "in-num-layers": input => layout.shelf.num_layers = input.valueAsNumber,
    "in-num-lanes": input => layout.shelf.num_lanes_per_layer = input.valueAsNumber,
    "in-lane-w": input => layout.shelf.lane_geometry_m.width_x = metres(input),
    "in-lane-h": input => layout.shelf.lane_geometry_m.height_z = metres(input),
    "in-gap-x": input => grid.gap_x = metres(input),
    "in-gap-z": input => grid.gap_z = metres(input)
  };
  for (const edge of edges) fields["edge-" + edge] = input => {
    if (input.value === "") delete grid[edge];
    else grid[edge] = metres(input);
  };
  for (const [id, update] of Object.entries(fields)) $(id).oninput = e => {
    const input = e.target;
    if (input.validity.valid) update(input);
    edgeDefaults();
    scheduleGeometry();
  };
  $("convert-grid").onclick = () => {
    $("legacy-grid").classList.add("hidden");
    $("grid-fields").disabled = false;
    scheduleGeometry();
  };
  $("btn-add-tag").onclick = () => openTag();
  $("mt-family").onchange = $("mt-id").oninput = refreshAngles;
  $("btn-close-tag-modal").onclick = $("btn-cancel-tag").onclick = () => $("modal-tag").classList.remove("show");
  $("tag-form").onsubmit = confirmTag;
  $("btn-reload").onclick = async () => {
    if (dirty && !confirm("放弃未保存修改，重新读取文件？")) return;
    try { acceptLayout(await api("/api/layout")); } catch (e) { showToast(e.message, true); }
  };
  $("btn-save").onclick = async () => {
    const invalid = $("grid-fields").querySelector("input:invalid");
    if (invalid) {
      showTab("shelf");
      if (invalid.closest("details")) invalid.closest("details").open = true;
      invalid.reportValidity();
      return;
    }
    if (table) {
      const missing = $("tab-table").querySelector("input:invalid");
      if (missing) {
        showTab("table");
        missing.reportValidity();
        return;
      }
      layout.table = table;
    }
    // 确认写入的必须是用户刚刚预览的那份草稿。
    const body = JSON.stringify(layout);
    try {
      const result = await api("/api/preview", body);
      if (body !== JSON.stringify(layout)) return;
      previewBody = body;
      const tags = result.layout.apriltags;
      $("ms-summary").textContent = `${filePath} · ${Object.keys(result.layout.resolved.lanes).length} 个通道 · ${tags.items.length} 张可定位标签`
        + (tags.planar_items.length ? ` · ${tags.planar_items.length} 张待选朝向` : "")
        + (table ? ` · 3 个放置点 · 放手高度 ${mm(table.height_m)} mm` : "");
      $("ms-warnings").textContent = result.warnings.join("　");
      $("ms-warnings").classList.toggle("show", Boolean(result.warnings.length));
      $("ms-yaml").textContent = result.yaml;
      $("modal-save").classList.add("show");
    } catch (e) { showToast(e.message, true); }
  };
  const closeSave = () => $("modal-save").classList.remove("show");
  $("btn-close-save-modal").onclick = $("btn-cancel-save").onclick = closeSave;
  $("btn-confirm-save").onclick = async () => {
    const buttons = $("modal-save").querySelectorAll("button");
    buttons.forEach(button => button.disabled = true);
    try {
      acceptLayout(await api("/api/layout", previewBody));
      closeSave();
      showToast("已写入 " + filePath);
    } catch (e) { showToast(e.message, true); }
    finally { buttons.forEach(button => button.disabled = false); }
  };
}

api("/api/layout").then(result => {
  acceptLayout(result);
  bindEvents();
}).catch(e => banner("读取配置失败：" + e.message));
</script>
</body>
</html>
"""


# ==============================================================================
# 本地 HTTP 服务（读取 / 预览 / 确认写入 YAML）
# ==============================================================================

def make_handler(layout_path: Path):
    file_lock = threading.Lock()

    def editor_payload(data, warnings):
        grid, regular = infer_front_grid(data["shelf"])
        return {"file_path": str(layout_path), "layout": data, "grid": grid, "tag_detector": locator_detector(),
                "regular": regular, "warnings": warnings}

    class ShelfLayoutHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            # 保持终端输出清爽，仅在异常时打印
            pass

        def _send_json(self, status: int, payload: Dict[str, Any]) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _read_json_body(self) -> Dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            return json.loads(raw.decode("utf-8"))

        def do_GET(self) -> None:
            url = urlsplit(self.path)
            if url.path == "/api/marker":
                try:
                    params = parse_qs(url.query)
                    body = marker_png(params["family"][0], int(params["id"][0]))
                except (KeyError, ValueError) as exc:
                    self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
                    return
                except Exception as exc:
                    self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": str(exc)})
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/png")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "private, max-age=86400")
                self.end_headers()
                self.wfile.write(body)
                return

            if self.path in ("/", "/index.html"):
                body = HTML_PAGE.encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return

            if self.path == "/api/layout":
                try:
                    with file_lock:
                        data, warnings = read_layout(layout_path)
                    self._send_json(HTTPStatus.OK, editor_payload(data, warnings))
                except Exception as exc:
                    self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": str(exc)})
                return

            self.send_error(HTTPStatus.NOT_FOUND, "Not Found")

        def do_POST(self) -> None:
            if self.path in ("/api/preview", "/api/resolve"):
                try:
                    payload = self._read_json_body()
                    data, warnings = normalize_and_resolve(payload)
                    if self.path == "/api/resolve":
                        result = {"shelf": data["shelf"], "lanes": data["resolved"]["lanes"], "warnings": warnings}
                    else:
                        result = {"file_path": str(layout_path), "layout": data, "warnings": warnings,
                                  "yaml": dump_layout_yaml(data)}
                    self._send_json(HTTPStatus.OK, result)
                except Exception as exc:
                    self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
                return

            if self.path == "/api/layout":
                try:
                    payload = self._read_json_body()
                    with file_lock:
                        data, warnings, yaml_text = save_layout_file(layout_path, payload)
                    print(f"[SAVED] 已写入 {layout_path}（AprilTag={tag_count(data)} 个）", flush=True)
                    self._send_json(HTTPStatus.OK, {**editor_payload(data, warnings), "yaml": yaml_text})
                except Exception as exc:
                    self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
                return

            self.send_error(HTTPStatus.NOT_FOUND, "Not Found")

    return ShelfLayoutHandler


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="货架实测标注工具（AprilTag 与通道几何）"
    )
    parser.add_argument(
        "--file",
        type=Path,
        default=DEFAULT_LAYOUT_PATH,
        help=f"相对位姿 YAML 文件路径（默认：{DEFAULT_LAYOUT_PATH}）",
    )
    parser.add_argument("--host", type=str, default="0.0.0.0", help="监听地址（默认 0.0.0.0，支持本机与局域网访问）")
    parser.add_argument("--port", type=int, default=8788, help="监听端口（默认 8788）")
    parser.add_argument("--no-browser", action="store_true", help="启动时不自动打开浏览器")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    layout_path = args.file.resolve()
    if not layout_path.exists():
        print(f"[ERROR] 配置文件不存在: {layout_path}", file=sys.stderr)
        return 1

    # 启动前先校验一次现有文件可读
    try:
        initial = load_layout_file(layout_path)
    except Exception as exc:
        print(f"[ERROR] 解析配置文件失败: {exc}", file=sys.stderr)
        return 1

    server = ThreadingHTTPServer((args.host, args.port), make_handler(layout_path))
    local_url = f"http://127.0.0.1:{args.port}"
    print("=" * 70)
    print("EX001 咖啡架相对位姿可视化标注工具已启动")
    print(f"  配置文件 : {layout_path}")
    print(f"  已载入   : {tag_count(initial)} 个 AprilTag | "
          f"{len(initial['resolved']['lanes'])} 个通道")
    print(f"  访问地址 : {local_url}  （局域网可用 http://<机器人IP>:{args.port}）")
    print("  退出方式 : Ctrl+C")
    print("=" * 70, flush=True)

    if not args.no_browser and os.environ.get("DISPLAY"):
        threading.Timer(0.6, lambda: webbrowser.open(local_url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n已安全退出可视化标注工具。")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
