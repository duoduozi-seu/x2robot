#!/usr/bin/env python3
"""货架实测标注工具。运行 python3 tools/shelf_layout_tool.py 启动离线网页。

以货架正面中心为参考，标注 AprilTag、通道前沿左下角、开口净尺寸和相邻原点间距。
旧配置在内存中换算，只有在网页中确认写入后才备份原文件并保存。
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

import yaml


DEFAULT_LAYOUT_PATH = (
    Path(__file__).resolve().parent.parent / "config" / "coffee_shelf_layout.yaml"
)
# 旧版配置省略定位参数时使用的中点坐标（m）。
LEGACY_GRID_CENTER = [0.0, 0.0, -0.140]
LEGACY_FIRST_LANE = [-0.392, 0.0, -0.620]
LEGACY_LAST_LANE = [0.392, 0.0, 0.340]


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
    c_off = [float(v) for v in uc.get("center_offset_m", LEGACY_GRID_CENTER)]

    tp = ll.get("two_point_anchors") or {}
    p0 = [float(v) for v in tp.get("first_lane_L1_C1_xyz_m", LEGACY_FIRST_LANE)]
    p1 = [float(v) for v in tp.get("last_lane_L4_C8_xyz_m", LEGACY_LAST_LANE)]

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


def migrate_lane_origins(data: Dict[str, Any]) -> None:
    """旧配置以底板前沿中点为原点。沿各通道自身的 -X 平移半个净宽。"""
    shelf = data["shelf"]
    ll = shelf["lane_layout"]
    origin = ll.get("origin", "front_bottom_center")
    if origin == "front_bottom_left":
        return
    if origin != "front_bottom_center":
        raise ValueError(f"未知的通道原点约定 {origin}")

    half_width = float(shelf["lane_geometry_m"]["width_x"]) / 2
    old_lanes = resolve_lanes(data)
    refs = [
        (ll["uniform_center"], "center_offset_m"),
        (ll["two_point_anchors"], "first_lane_L1_C1_xyz_m"),
        (ll["two_point_anchors"], "last_lane_L4_C8_xyz_m"),
    ]
    for block, key in refs:
        block[key][0] = round(block[key][0] - half_width, 6)
    # 有旋转微调时，局部 -X 在货架系里也可能包含 Y、Z 分量。
    for key, lane in old_lanes.items():
        rotation = rpy_deg_to_mat(lane["pose_in_shelf_base"]["rpy_deg"])
        for i, axis in enumerate(("dx", "dy", "dz")):
            correction = half_width * ((1 if i == 0 else 0) - rotation[i][0])
            if abs(correction) > 1e-7:
                override = ll["lane_overrides"].setdefault(key, {})
                override[axis] = round(override.get(axis, 0) + correction, 6)
    ll["origin"] = "front_bottom_left"


def positive_length(value: Any, name: str) -> float:
    length = float(value)
    if not math.isfinite(length) or length <= 0:
        raise ValueError(f"{name} 必须是大于零的有限数值")
    return length


def normalize_and_resolve(raw_layout: Dict[str, Any]) -> Tuple[Dict[str, Any], List[str]]:
    """同步 AprilTag 双向变换，并为每个通道生成左下角位姿与净尺寸。"""
    data = copy.deepcopy(raw_layout)
    warnings: List[str] = []

    # 1. 同步每个 AprilTag 的 tag_to_shelf_base 与 tag_in_shelf_base，确保绝对一致
    tags_block = data.setdefault("apriltags", {})
    tags_block.setdefault("fusion", {}).setdefault("strategy", "multi_tag_pnp")
    raw_items = tags_block.get("items") or []
    seen_ids = set()
    cleaned_items: List[Dict[str, Any]] = []
    for item in raw_items:
        tid = int(item["id"])
        if tid in seen_ids:
            warnings.append(f"存在重复的 AprilTag ID={tid}，请确保每个 Tag ID 唯一。")
        seen_ids.add(tid)
        size_m = float(item.get("size_m", tags_block.get("default_size_m", 0.05)))
        if size_m <= 0.005 or size_m > 0.5:
            warnings.append(f"Tag #{tid} 尺寸 {size_m * 1000:.1f} mm 超出常规范围 (5~500 mm)。")

        t2s = item.get("tag_to_shelf_base")
        t_in_s = item.get("tag_in_shelf_base")
        if t2s and "xyz_m" in t2s and "rpy_deg" in t2s:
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
            "id": tid,
            "label": str(item.get("label", f"Tag_{tid}")),
            "family": str(item.get("family", tags_block.get("default_family", "tag36h11"))),
            "size_m": round(size_m, 6),
            "tag_to_shelf_base": t2s_clean,
            "tag_in_shelf_base": t_in_s_clean,
        })
    cleaned_items.sort(key=lambda x: x["id"])
    tags_block["items"] = cleaned_items

    # 2. 清理值为全 0 的稀疏微调，保持文件整洁
    ll = data["shelf"]["lane_layout"]
    for ov_key in ("layer_overrides", "lane_overrides"):
        raw_ov = ll.get(ov_key) or {}
        cleaned_ov = {}
        for k, v in raw_ov.items():
            if not isinstance(v, dict):
                continue
            vals = {fk: round(float(fv), 6) for fk, fv in v.items() if abs(float(fv)) > 1e-7}
            if vals:
                cleaned_ov[str(k)] = vals
        ll[ov_key] = cleaned_ov

    shelf = data["shelf"]
    for key, default in (("num_layers", 4), ("num_lanes_per_layer", 8)):
        shelf[key] = int(shelf.get(key, default))
        if shelf[key] < 1:
            raise ValueError("货架至少需要一层、一列通道")
    for block in ("outer_size_m", "lane_geometry_m"):
        for axis in ("width_x", "depth_y", "height_z"):
            shelf[block][axis] = positive_length(shelf[block][axis], f"{block}.{axis}")
    ll.setdefault("mode", "uniform_center")
    if ll["mode"] not in ("uniform_center", "two_point_anchors"):
        raise ValueError(f"未知的通道定位方式 {ll['mode']}")
    uniform = ll.setdefault("uniform_center", {})
    uniform.setdefault("front_y_m", 0.0)
    for key, default in (("pitch_x_m", 0.112), ("pitch_z_m", 0.320)):
        uniform[key] = positive_length(uniform.get(key, default), key)
    anchors = ll.setdefault("two_point_anchors", {})
    # 新旧文件都可以省略非活动模式。补齐时使用该文件自己的原点约定。
    default_shift = shelf["lane_geometry_m"]["width_x"] / 2 if ll.get("origin") == "front_bottom_left" else 0
    for block, key, (x, y, z) in (
        (uniform, "center_offset_m", LEGACY_GRID_CENTER),
        (anchors, "first_lane_L1_C1_xyz_m", LEGACY_FIRST_LANE),
        (anchors, "last_lane_L4_C8_xyz_m", LEGACY_LAST_LANE),
    ):
        block[key] = [float(v) for v in block.get(key, [x - default_shift, y, z])]
    size_overrides = shelf.setdefault("lane_geometry_overrides_m", {})
    for key, dims in size_overrides.items():
        for axis in dims:
            if axis not in ("width_x", "height_z"):
                raise ValueError(f"{key} 不支持尺寸 {axis}")
            dims[axis] = positive_length(dims[axis], f"{key}.{axis}")

    migrate_lane_origins(data)
    convention = data.setdefault("coordinate_convention", {})
    convention["lane_frame"] = "通道开口前沿左下内角：+X 向右，+Y 向里，+Z 向上"
    convention.pop("box_frame", None)
    data.pop("box_slots", None)
    if data.get("description") == "EX001 4层×8通道×宽3高1-3(9格)咖啡盒货架相对位姿配置":
        data["description"] = "EX001 货架、通道与 AprilTag 实测标注"
    if data.get("schema_version") == "1.0":
        data["schema_version"] = "2.0"
    lanes = resolve_lanes(data)
    data.setdefault("resolved", {}).pop("box_slots", None)
    data["resolved"]["lanes"] = lanes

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
        "# EX001 货架实测标注文件（coffee_shelf_layout.yaml）\n"
        "# 由 shelf_layout_tool.py 校验并写入；resolved 段为自动展开结果，请勿与上方参数手工改偏。\n"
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


def load_layout_file(path: Path) -> Dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        raw = yaml.safe_load(f) or {}
    data, _ = normalize_and_resolve(raw)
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
  .grid2, .grid3, .mode-switch { display:grid; gap:8px; }
  .grid2, .mode-switch { grid-template-columns:repeat(2,minmax(0,1fr)); }
  .grid3 { grid-template-columns:repeat(3,minmax(0,1fr)); }
  .mode-btn { padding:6px; border:1px solid var(--border); border-radius:5px; cursor:pointer; font-size:12px; }
  .mode-btn.active, .tag-item.selected { border-color:var(--accent); background:#eef6f4; }
  .tag-item { border:1px solid var(--border); border-radius:5px; padding:8px; cursor:pointer; }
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
        <h2>货架正视图 <small class="units">X–Z · mm</small></h2>
        <div class="view-controls">
          <details><summary>图层</summary><div class="layers">
            <label><input id="show-pitch" type="checkbox" checked> 间距标尺</label>
            <label><input id="show-grid" type="checkbox"> 100 mm 网格</label>
          </div></details>
          <select id="view-scale" aria-label="货架显示比例">
            <option value="diagram">横向示意图</option><option value="measured">实测比例</option>
          </select>
        </div>
      </div>
      <svg id="svg-shelf" class="main-svg" aria-label="货架正面，点击开口选择通道"></svg>
      <div class="legend">
        <span><b>lane_base</b>　选中通道前沿左下内角</span>
        <span><strong>shelf_base</strong>　货架正面几何中心</span>
        <span>+X 向右，+Z 向上，⊗ +Y 向里</span><span id="tag-legend" class="hidden">棕色为所选 Tag 坐标系，⊙ 朝外</span>
      </div>
      <section class="selection">
        <div><h3 id="selected-key"></h3><p class="hint">左下内角相对货架中心 · mm</p><p id="detail-readout" class="coords"></p></div>
        <svg id="opening" viewBox="0 0 180 100" aria-label="选中通道的开口净宽和净高测量端点"></svg>
      </section>
    </main>
    <aside class="sidebar">
      <div class="tabs">
        <button class="tab active" data-tab="shelf">实测尺寸</button>
        <button class="tab" data-tab="tags">AprilTag</button>
        <button class="tab" data-tab="summary">坐标表</button>
      </div>
      <div id="tab-shelf" class="tab-body">
        <section class="card">
          <div class="card-title"><h3>通道开口</h3><select id="lane-select" aria-label="选择测量通道"></select></div>
          <p class="hint">在前沿量两内壁间的净宽、底板到顶板的净高。留空沿用通用值。</p>
          <div class="grid2">
            <label class="field">净宽 X · mm<input id="in-current-w" type="number" step="any" min="0.001"></label>
            <label class="field">净高 Z · mm<input id="in-current-h" type="number" step="any" min="0.001"></label>
          </div>
          <button id="reset-size" class="sm">使用通用净尺寸</button>
        </section>
        <section class="card">
          <div class="card-title"><h3>通道 base 间距</h3>
            <select id="layout-mode" aria-label="通道定位方式"><option value="uniform_center">按相邻间距</option><option value="two_point_anchors">按首尾原点</option></select>
          </div>
          <div id="pane-uniform">
            <p class="hint">横向量同一层相邻两列的左下内角，竖向量同一列相邻两层的左下内角。每个方向填一次。</p>
            <div class="grid2">
              <label class="field">相邻列横距 X · mm<input id="in-pitch-x" type="number" step="any" min="0.001"></label>
              <label class="field">相邻层竖距 Z · mm<input id="in-pitch-z" type="number" step="any" min="0.001"></label>
            </div>
          </div>
          <p id="pane-anchors" class="hint hidden">填写首尾两个通道的原点，中间各列、各层按等距推算。</p>
          <span class="hint">L1_C1 左下内角相对货架中心 · mm（微调前）</span>
          <div class="grid3">
            <label class="field">X 向右<input id="in-p0-x" type="number" step="any"></label>
            <label class="field">Y 向里<input id="in-p0-y" type="number" step="any"></label>
            <label class="field">Z 向上<input id="in-p0-z" type="number" step="any"></label>
          </div>
          <div id="last-anchor" class="hidden"><span id="last-label" class="hint"></span>
            <div class="grid3">
              <label class="field">X 向右<input id="in-p1-x" type="number" step="any"></label>
              <label class="field">Y 向里<input id="in-p1-y" type="number" step="any"></label>
              <label class="field">Z 向上<input id="in-p1-z" type="number" step="any"></label>
            </div>
            <button id="sync-anchors" class="sm">从间距模式带入首尾原点</button>
          </div>
        </section>
        <details><summary>通用净尺寸与货架外框</summary><div class="card">
          <p class="hint">通用净尺寸用于尚未单独填写的通道。所有尺寸均为 mm。</p>
          <div class="grid3">
            <label class="field">通道净宽 X<input id="in-lane-w" type="number" step="any" min="0.001"></label>
            <label class="field">通道深 Y<input id="in-lane-d" type="number" step="any" min="0.001"></label>
            <label class="field">通道净高 Z<input id="in-lane-h" type="number" step="any" min="0.001"></label>
          </div>
          <div class="grid3">
            <label class="field">货架长 X<input id="in-outer-w" type="number" step="any" min="0.001"></label>
            <label class="field">货架深 Y<input id="in-outer-d" type="number" step="any" min="0.001"></label>
            <label class="field">货架高 Z<input id="in-outer-h" type="number" step="any" min="0.001"></label>
          </div>
          <button id="center-grid" class="sm">按通用净高将各层上下居中</button>
        </div></details>
        <details><summary>层与通道位置微调</summary><div class="card">
          <p class="hint">整层 <span id="ov-layer-label"></span> 的偏移 · mm</p>
          <div class="grid3"><label class="field">ΔX<input id="in-lov-x" type="number" step="any"></label> <label class="field">ΔY<input id="in-lov-y" type="number" step="any"></label> <label class="field">ΔZ<input id="in-lov-z" type="number" step="any"></label></div>
          <p class="hint">单通道 <span id="ov-lane-label"></span> 的偏移 · mm</p>
          <div class="grid3"><label class="field">ΔX<input id="in-cov-x" type="number" step="any"></label> <label class="field">ΔY<input id="in-cov-y" type="number" step="any"></label> <label class="field">ΔZ<input id="in-cov-z" type="number" step="any"></label></div>
          <button id="btn-clear-lane-ov" class="sm">清除当前层和通道的微调</button>
        </div></details>
      </div>
            <div id="tab-tags" class="tab-body hidden">
        <div class="card">
          <div class="card-title">
            <span>已标注（<span id="tag-count">0</span> 个）</span>
            <button id="btn-add-tag" class="primary sm">+ 添加 AprilTag</button>
          </div>
          <div class="hint">
            从货架正面中心量到标签黑框中心，输入 X、Y、Z 和贴放角度。
          </div>
          <div id="tag-list" class="tag-list"></div>
        </div>

        <div class="card">
          <div class="card-title">多 Tag 融合策略</div>
          <div class="grid2">
            <div class="field">
              <label>默认码族 Family</label>
              <select id="in-tag-family">
                <option value="tag36h11">tag36h11（推荐）</option>
                <option value="tag25h9">tag25h9</option>
                <option value="tag16h5">tag16h5</option>
              </select>
            </div>
            <div class="field">
              <label>默认黑框边长 (mm)</label>
              <input id="in-tag-default-size" type="number" min="0.001" step="any" />
            </div>
          </div>
          <div class="field">
            <label>多 Tag 同框融合算法</label>
            <select id="in-fusion-strategy">
              <option value="multi_tag_pnp">multi_tag_pnp（多Tag角点联合PnP，精度最高）</option>
              <option value="weighted_se3_average">weighted_se3_average（按像素面积加权SE3融合）</option>
            </select>
          </div>
        </div>
      </div>


      <div id="tab-summary" class="tab-body hidden">
        <section class="card"><h3>通道原点相对货架中心 · mm</h3>
          <table><thead><tr><th>通道</th><th>X 向右</th><th>Y 向里</th><th>Z 向上</th></tr></thead><tbody id="tbl-lanes"></tbody></table>
        </section>
      </div>
    </aside>
  </div>

  <!-- Modal 1: Add / Edit AprilTag -->
  <div id="modal-tag" class="modal-mask">
    <div class="modal" style="max-width:560px;">
      <div class="modal-head">
        <span id="modal-tag-title">添加 AprilTag 并标注到货架</span>
        <button id="btn-close-tag-modal" class="sm">✕</button>
      </div>
      <div class="modal-body">
        <div class="grid2">
          <div class="field"><label>AprilTag ID (整数)</label><input id="mt-id" type="number" step="1" min="0" /></div>
          <div class="field"><label>位置备注名称</label><input id="mt-label" type="text" placeholder="如：左上横梁 / 右下立柱" /></div>
          <div class="field">
            <label>码族 Family</label>
            <select id="mt-family">
              <option value="tag36h11">tag36h11</option>
              <option value="tag25h9">tag25h9</option>
              <option value="tag16h5">tag16h5</option>
            </select>
          </div>
          <div class="field"><label>黑框边长 size (mm)</label><input id="mt-size" type="number" step="1" min="10" /></div>
        </div>

        <div class="card">
          <div class="card-title">测量参考系</div>
          <div class="mode-switch">
            <div class="mode-btn active" data-tinput="shelf_to_tag">Tag 相对货架</div>
            <div class="mode-btn" data-tinput="tag_to_shelf">货架相对 Tag</div>
          </div>

          <div id="mt-preset-row" style="display:flex; gap:6px; flex-wrap:wrap; align-items:center;">
            <span class="hint">贴法预设：</span>
            <button type="button" class="sm" data-preset="front_upright">平贴货架正面(正立)</button>
            <button type="button" class="sm" data-preset="front_cw90">正面顺时针90°</button>
            <button type="button" class="sm" data-preset="front_ccw90">正面逆时针90°</button>
            <button type="button" class="sm" data-preset="front_180">正面倒贴180°</button>
          </div>

          <div id="mt-input-hint" class="hint"></div>
          <div class="grid3">
            <div class="field"><label id="mt-lx">X (mm)</label><input id="mt-x" type="number" step="1" /></div>
            <div class="field"><label id="mt-ly">Y (mm)</label><input id="mt-y" type="number" step="1" /></div>
            <div class="field"><label id="mt-lz">Z (mm)</label><input id="mt-z" type="number" step="1" /></div>
          </div>
          <div class="grid3">
            <div class="field"><label>Roll (°)</label><input id="mt-r" type="number" step="0.5" /></div>
            <div class="field"><label>Pitch (°)</label><input id="mt-p" type="number" step="0.5" /></div>
            <div class="field"><label>Yaw (°)</label><input id="mt-yw" type="number" step="0.5" /></div>
          </div>
        </div>

        <div class="card">
          <div class="card-title">双向位姿</div>
          <div id="mt-preview" class="mono" style="font-size:11.5px; line-height:1.6;"></div>
        </div>
      </div>
      <div class="modal-foot">
        <button id="btn-cancel-tag">取消</button>
        <button id="btn-confirm-tag" class="primary">确认标注到货架</button>
      </div>
    </div>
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
        <div class="hint">每次写入前备份上一版为 <code>.bak</code>。首次转换旧文件时，旧咖啡盒槽位随原文件备份，新版保存货架、通道与 AprilTag。</div>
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
// ============================================================================
// 状态与精确 SE(3) 数学（与 Python 后端 100% 一致）
// ============================================================================
let layout = null;
let targetFilePath = "";
let isDirty = false;
let selLayer = 1;
let selLane = 1;
let selTagId = null;

// Tag modal state
let editingOldTagId = null;
let tagInputMode = "shelf_to_tag"; // "shelf_to_tag" | "tag_to_shelf"

const $ = (id) => document.getElementById(id);
const mm = (m) => +(Number(m) * 1000).toFixed(3);
const toM = (valMm) => +(Number(valMm || 0) / 1000).toFixed(6);
const fmtMm = (m) => `${(Number(m) * 1000).toFixed(1)}`;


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

function matToRpyDeg(R) {
  const sy = Math.max(-1, Math.min(1, -R[2][0]));
  const pitch = Math.asin(sy);
  let roll, yaw;
  if (Math.abs(Math.abs(sy) - 1) < 1e-7) {
    roll = 0;
    yaw = Math.atan2(-R[0][1], R[1][1]);
  } else {
    roll = Math.atan2(R[2][1], R[2][2]);
    yaw = Math.atan2(R[1][0], R[0][0]);
  }
  return [roll, pitch, yaw].map(v => +(v * 180 / Math.PI).toFixed(3));
}

function invertPose(xyz, rpy) {
  const R = rpyDegToMat(rpy);
  const Rt = [0,1,2].map(i => [0,1,2].map(j => R[j][i]));
  const t = xyz.map(Number);
  const tinv = [0,1,2].map(i => -(Rt[i][0]*t[0] + Rt[i][1]*t[1] + Rt[i][2]*t[2]));
  return {
    xyz_m: tinv.map(v => +v.toFixed(6)),
    rpy_deg: matToRpyDeg(Rt)
  };
}

function showToast(msg, isErr = false) {
  const t = $("toast");
  t.textContent = msg;
  t.className = isErr ? "toast err" : "toast";
  t.style.display = "block";
  clearTimeout(window._toastTimer);
  window._toastTimer = setTimeout(() => { t.style.display = "none"; }, 3200);
}

function setDirty(flag) {
  isDirty = flag;
  const b = $("hdr-dirty");
  if (flag) {
    b.textContent = "有未保存修改";
    b.className = "badge dirty";
  } else {
    b.textContent = "已同步";
    b.className = "badge clean";
  }
}

// ============================================================================
// 客户端通道位姿，与 Python 相同的网格和微调约定
// ============================================================================
function computeLanes(cfg) {
  const sh = cfg.shelf;
  const nL = sh.num_layers || 4;
  const nC = sh.num_lanes_per_layer || 8;
  const ll = sh.lane_layout;
  const mode = ll.mode || "uniform_center";
  const uc = ll.uniform_center;
  const tp = ll.two_point_anchors;
  const lOv = ll.layer_overrides || {};
  const cOv = ll.lane_overrides || {};

  const out = {};
  for (let l = 1; l <= nL; l++) {
    const lov = lOv[`L${l}`] || {};
    for (let c = 1; c <= nC; c++) {
      const key = `L${l}_C${c}`;
      const cov = cOv[key] || {};
      let bx, by, bz;
      if (mode === "two_point_anchors") {
        const u = nC > 1 ? (c - 1) / (nC - 1) : 0;
        const v = nL > 1 ? (l - 1) / (nL - 1) : 0;
        const p0 = tp.first_lane_L1_C1_xyz_m;
        const p1 = tp.last_lane_L4_C8_xyz_m;
        bx = p0[0] + u * (p1[0] - p0[0]);
        by = p0[1] + 0.5 * (u + v) * (p1[1] - p0[1]);
        bz = p0[2] + v * (p1[2] - p0[2]);
      } else {
        bx = uc.center_offset_m[0] + (c - (nC + 1) / 2) * uc.pitch_x_m;
        by = uc.center_offset_m[1] + uc.front_y_m;
        bz = uc.center_offset_m[2] + (l - (nL + 1) / 2) * uc.pitch_z_m;
      }
      const x = bx + (lov.dx || 0) + (cov.dx || 0);
      const y = by + (lov.dy || 0) + (cov.dy || 0);
      const z = bz + (lov.dz || 0) + (cov.dz || 0);
      out[key] = {
        layer: l, lane: c,
        geometry_m: {...sh.lane_geometry_m, ...sh.lane_geometry_overrides_m[key]},
        pose_in_shelf_base: {
          xyz_m: [x,y,z].map(v => +v.toFixed(6)),
          rpy_deg: ["droll","dpitch","dyaw"].map(k => +((lov[k] || 0) + (cov[k] || 0)).toFixed(4))
        }
      };
    }
  }
  return out;
}

function renderTagList() {
  const items = layout.apriltags.items || [];
  $("tag-count").textContent = items.length;
  const container = $("tag-list");
  if (items.length === 0) {
    container.innerHTML = `<div class="hint" style="padding:10px; text-align:center; border:1px dashed var(--border); border-radius:8px;">
      还没有标注的 AprilTag。
    </div>`;
    return;
  }
  container.innerHTML = items.map(it => {
    const t2s = it.tag_to_shelf_base;
    const tis = it.tag_in_shelf_base;
    const isSel = it.id === selTagId;
    return `
      <div class="tag-item ${isSel ? "selected" : ""}" data-select-tag="${it.id}">
        <div class="tag-head">
          <span class="mono" style="font-weight:700; color:var(--tag);">Tag #${it.id} · <span class="tag-label"></span> (${fmtMm(it.size_m)}mm)</span>
          <div style="display:flex; gap:4px;">
            <button class="sm" data-edit-tag="${it.id}">编辑</button>
            <button class="sm danger" data-del-tag="${it.id}">删除</button>
          </div>
        </div>
        <div class="mono" style="font-size:11px; color:var(--text);">
          T_tag→shelf: [${t2s.xyz_m.map(fmtMm).join(", ")}] mm | rpy [${t2s.rpy_deg.join(", ")}]°
        </div>
        <div class="mono" style="font-size:11px; color:var(--muted);">
          货架上位置:  [${tis.xyz_m.map(fmtMm).join(", ")}] mm | rpy [${tis.rpy_deg.join(", ")}]°
        </div>
      </div>
    `;
  }).join("");

  container.querySelectorAll(".tag-label").forEach((el, i) => { el.textContent = items[i].label; });
  container.querySelectorAll("[data-select-tag]").forEach(el => {
    el.addEventListener("click", (e) => {
      if (e.target.closest("button")) return;
      selTagId = Number(el.dataset.selectTag);
      renderAll();
    });
  });
  container.querySelectorAll("[data-edit-tag]").forEach(btn => {
    btn.addEventListener("click", () => openTagModal(Number(btn.dataset.editTag)));
  });
  container.querySelectorAll("[data-del-tag]").forEach(btn => {
    btn.addEventListener("click", () => {
      const id = Number(btn.dataset.delTag);
      layout.apriltags.items = layout.apriltags.items.filter(x => x.id !== id);
      if (selTagId === id) selTagId = layout.apriltags.items[0]?.id ?? null;
      setDirty(true);
      renderAll();
      showToast(`已从草稿移除 Tag #${id}（点击“预览并保存”生效）`);
    });
  });
}

// ============================================================================
const selectedKey = () => `L${selLayer}_C${selLane}`;

function showTab(name) {
  document.querySelectorAll(".tab").forEach(tab => {
    const active = tab.dataset.tab === name;
    tab.classList.toggle("active", active);
    $("tab-" + tab.dataset.tab).classList.toggle("hidden", !active);
  });
}

function syncSelection() {
  const sh = layout.shelf;
  const key = selectedKey();
  const sizes = sh.lane_geometry_overrides_m[key] || {};
  for (const [id, axis] of [["in-current-w","width_x"], ["in-current-h","height_z"]]) {
    $(id).value = sizes[axis] == null ? "" : mm(sizes[axis]);
    $(id).placeholder = mm(sh.lane_geometry_m[axis]);
    $(id).title = "留空时使用通用净尺寸";
  }
  $("lane-select").value = key;
  $("ov-layer-label").textContent = `L${selLayer}`;
  $("ov-lane-label").textContent = key;
  for (const [prefix, map, entry] of [
    ["lov", "layer_overrides", `L${selLayer}`], ["cov", "lane_overrides", key]
  ]) {
    const delta = sh.lane_layout[map][entry] || {};
    for (const axis of ["x","y","z"]) $("in-" + prefix + "-" + axis).value = mm(delta["d" + axis] || 0);
  }
}

function selectLane(key) {
  const [,layer,lane] = key.match(/^L(\d+)_C(\d+)$/);
  selLayer = Number(layer);
  selLane = Number(lane);
  showTab("shelf");
  syncSelection();
  renderAll();
}

// 界面直接输入首通道左下角，保留 YAML 中的网格中心参数。
function uniformFirst(sh) {
  const uc = sh.lane_layout.uniform_center;
  return [
    uc.center_offset_m[0] - (sh.num_lanes_per_layer-1)*uc.pitch_x_m/2,
    uc.center_offset_m[1] + uc.front_y_m,
    uc.center_offset_m[2] - (sh.num_layers-1)*uc.pitch_z_m/2
  ];
}

function setUniformFirst(sh, first) {
  const uc = sh.lane_layout.uniform_center;
  uc.center_offset_m = [
    first[0] + (sh.num_lanes_per_layer-1)*uc.pitch_x_m/2,
    first[1] - uc.front_y_m,
    first[2] + (sh.num_layers-1)*uc.pitch_z_m/2
  ].map(v => +v.toFixed(9));
}

function populateInputs() {
  const sh = layout.shelf, ll = sh.lane_layout;
  const uniform = ll.mode === "uniform_center";
  $("layout-mode").value = ll.mode;
  $("pane-uniform").classList.toggle("hidden", !uniform);
  $("pane-anchors").classList.toggle("hidden", uniform);
  $("last-anchor").classList.toggle("hidden", uniform);
  $("center-grid").classList.toggle("hidden", !uniform);
  $("last-label").textContent = `L${sh.num_layers}_C${sh.num_lanes_per_layer} 左下内角相对货架中心 · mm（微调前）`;
  const tp = ll.two_point_anchors;
  const first = uniform ? uniformFirst(sh) : tp.first_lane_L1_C1_xyz_m;
  ["x","y","z"].forEach((axis, i) => {
    $("in-p0-" + axis).value = mm(first[i]);
    $("in-p1-" + axis).value = mm(tp.last_lane_L4_C8_xyz_m[i]);
  });
  $("in-pitch-x").value = mm(ll.uniform_center.pitch_x_m);
  $("in-pitch-z").value = mm(ll.uniform_center.pitch_z_m);
  for (const [prefix, dims] of [["outer",sh.outer_size_m], ["lane",sh.lane_geometry_m]]) {
    $("in-" + prefix + "-w").value = mm(dims.width_x);
    $("in-" + prefix + "-d").value = mm(dims.depth_y);
    $("in-" + prefix + "-h").value = mm(dims.height_z);
  }
  $("in-tag-family").value = layout.apriltags.default_family || "tag36h11";
  $("in-tag-default-size").value = mm(layout.apriltags.default_size_m || 0.05);
  $("in-fusion-strategy").value = layout.apriltags.fusion.strategy;
  $("lane-select").replaceChildren(...Object.keys(computeLanes(layout)).map(key => new Option(key, key)));
  if (!$("lane-select").querySelector(`option[value="${selectedKey()}"]`)) {
    selLayer = 1; selLane = 1;
  }
  syncSelection();
}

// 包含局部旋转的正投影，先在货架系算出 X、Z，再映射到屏幕。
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

function renderShelfSVG(lanes) {
  const sh = layout.shelf, outer = sh.outer_size_m;
  const uniformScale = Math.min(760/outer.width_x, 360/outer.height_z);
  const measured = $("view-scale").value === "measured";
  const sx = measured ? uniformScale : 760/outer.width_x;
  const sz = measured ? uniformScale : 360/outer.height_z;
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
  const selected = lanes[selectedKey()];
  for (const [key,lane] of Object.entries(lanes)) {
    const geom = lane.geometry_m;
    const opening = corners(lane.pose_in_shelf_base, geom.width_x, geom.height_z);
    const active = lane === selected;
    parts.push(`<polygon data-lane="${key}" points="${points(opening)}" fill="${active ? "#d6eee7" : "white"}" stroke="${active ? "#066f65" : "#97a9a6"}" stroke-width="${active ? 2.3 : 1}" style="cursor:pointer"><title>${key} · ${mm(geom.width_x)} × ${mm(geom.height_z)} mm</title></polygon>`);
  }
  if ($("show-grid").checked) {
    const w = sx/10, h = sz/10;
    parts.push(`<defs><pattern id="shelf-grid" width="${w}" height="${h}" patternUnits="userSpaceOnUse">
      <path d="M${w} 0H0V${h}" fill="none" stroke="#b8c9c6"/></pattern></defs>
      <rect x="${-halfW}" y="${-halfH}" width="${2*halfW}" height="${2*halfH}" fill="url(#shelf-grid)" pointer-events="none"/>`);
  }
  const tags = layout.apriltags.items;
  $("tag-legend").classList.toggle("hidden", !tags.length);
  const tagId = selTagId ?? tags[0]?.id;
  for (const tag of tags) {
    const pose = tag.tag_in_shelf_base;
    const x = pose.xyz_m[0]*sx, y = -pose.xyz_m[2]*sz;
    parts.push(`<g data-tid="${tag.id}" style="cursor:pointer"><polygon points="${points(corners(pose,tag.size_m,tag.size_m,true))}" fill="#f4e4bd" stroke="#89581c" stroke-width="2"/>`);
    parts.push(svgText(x,y-8,"#"+tag.id,'font-size="13" fill="#674719" stroke="white" stroke-width="3" paint-order="stroke"'));
    if (tag.id === tagId) parts.push(frame(x,y,pose.rpy_deg,"#89581c",sx,sz));
    parts.push("</g>");
  }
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
  for (const lane of Object.values(lanes)) {
    const key = `L${lane.layer}_C${lane.lane}`;
    const [x,y] = origin(key);
    if (lane.layer === sh.num_layers) parts.push(svgText(x+lane.geometry_m.width_x*sx/2,top-10,"C"+lane.lane));
    if (lane.lane === sh.num_lanes_per_layer) parts.push(svgText(right+19,y-lane.geometry_m.height_z*sz/2+4,"L"+lane.layer));
  }
  parts.push("</g>", frame(0,0,[0,0,0],"#25383e",sx,sz,"shelf_base"));
  parts.push(frame(...origin(selectedKey()),selected.pose_in_shelf_base.rpy_deg,"#066f65",sx,sz,"lane_base"));
  const svg = $("svg-shelf");
  svg.setAttribute("viewBox", `${left-56} ${top-49} ${right-left+112} ${bottom-top+106}`);
  svg.innerHTML = parts.join("");
}

function renderAll() {
  if (!layout) return;
  const lanes = computeLanes(layout);
  renderTagList();
  renderShelfSVG(lanes);
  const key = selectedKey(), lane = lanes[key], g = lane.geometry_m;
  const [x,y,z] = lane.pose_in_shelf_base.xyz_m.map(mm);
  $("selected-key").textContent = key;
  $("detail-readout").textContent = `X  ${x}　 Y  ${y}　 Z  ${z}`;
  const scale = Math.min(92/g.width_x, 57/g.height_z);
  const w = g.width_x*scale, h = g.height_z*scale, x0 = 65, y0 = 69, x1 = x0+w, y1 = y0-h;
  const dx=x0-10, dy=y0+8;
  $("opening").innerHTML = `<rect x="${x0}" y="${y1}" width="${w}" height="${h}" fill="#eff7f4" stroke="#38877b"/>
    <g stroke="#536b65">${line(x0,dy,x1,dy)}${line(x0,dy-3,x0,dy+3)}${line(x1,dy-3,x1,dy+3)}
    ${line(dx,y0,dx,y1)}${line(dx-3,y0,dx+3,y0)}${line(dx-3,y1,dx+3,y1)}</g>
    <g font-size="11" fill="#33574e">${svgText((x0+x1)/2,dy+15,"净宽 "+mm(g.width_x))}
    ${svgText(dx-4,(y0+y1)/2+3,"净高 "+mm(g.height_z),'style="text-anchor:end"')}</g>`;
  $("tbl-lanes").innerHTML = Object.entries(lanes).map(([k,v]) =>
    `<tr><td>${k}</td>${v.pose_in_shelf_base.xyz_m.map(n => `<td>${mm(n)}</td>`).join("")}</tr>`
  ).join("");
  const outer = layout.shelf.outer_size_m;
  const outside = Object.entries(lanes).find(([,l]) =>
    corners(l.pose_in_shelf_base,l.geometry_m.width_x,l.geometry_m.height_z)
      .some(([x,z]) => Math.abs(x)>outer.width_x/2+.0001 || Math.abs(z)>outer.height_z/2+.0001));
  $("warn-banner").textContent = outside ? `通道 ${outside[0]} 超出货架外框，请核对净尺寸、原点或间距。` : "";
  $("warn-banner").classList.toggle("show", Boolean(outside));
}

function updateTagModalUI() {
  document.querySelectorAll("[data-tinput]").forEach(b => {
    b.classList.toggle("active", b.dataset.tinput === tagInputMode);
  });
  if (tagInputMode === "shelf_to_tag") {
    $("mt-input-hint").textContent = "以咖啡架中心 shelf_base 为原点，输入该 AprilTag 中心的位置（+X向右，+Y进槽向里，+Z向上）：";
    $("mt-lx").textContent = "Tag X_右 (mm)";
    $("mt-ly").textContent = "Tag Y_里 (mm)";
    $("mt-lz").textContent = "Tag Z_上 (mm)";
    $("mt-preset-row").style.display = "flex";
  } else {
    $("mt-input-hint").textContent = "以该 AprilTag 自身为原点（+X右，+Y上，+Z垂直向外），直接输入货架中心 shelf_base 的偏移（T_tag_shelf）：";
    $("mt-lx").textContent = "Shelf X_tag (mm)";
    $("mt-ly").textContent = "Shelf Y_tag (mm)";
    $("mt-lz").textContent = "Shelf Z_tag (mm)";
    $("mt-preset-row").style.display = "none";
  }
  updateTagModalPreview();
}

function getTagModalTransforms() {
  const xyz = [toM($("mt-x").value), toM($("mt-y").value), toM($("mt-z").value)];
  const rpy = [Number($("mt-r").value || 0), Number($("mt-p").value || 0), Number($("mt-yw").value || 0)];
  if (tagInputMode === "shelf_to_tag") {
    const tagInShelf = { xyz_m: xyz, rpy_deg: rpy };
    const tagToShelf = invertPose(xyz, rpy);
    return { tagToShelf, tagInShelf };
  } else {
    const tagToShelf = { xyz_m: xyz, rpy_deg: rpy };
    const tagInShelf = invertPose(xyz, rpy);
    return { tagToShelf, tagInShelf };
  }
}

function updateTagModalPreview() {
  const { tagToShelf, tagInShelf } = getTagModalTransforms();
  $("mt-preview").innerHTML = `
    <div style="color:var(--ok);"> tag_to_shelf_base (T_tag→shelf):</div>
    <div>&nbsp;&nbsp;xyz = [${tagToShelf.xyz_m.map(fmtMm).join(", ")}] mm  |  rpy = [${tagToShelf.rpy_deg.join(", ")}]°</div>
    <div style="color:var(--accent); margin-top:4px;">货架上位置 tag_in_shelf_base (T_shelf→tag):</div>
    <div>&nbsp;&nbsp;xyz = [${tagInShelf.xyz_m.map(fmtMm).join(", ")}] mm  |  rpy = [${tagInShelf.rpy_deg.join(", ")}]°</div>
  `;
}

function openTagModal(editId = null) {
  editingOldTagId = editId;
  tagInputMode = "shelf_to_tag";
  const items = layout.apriltags.items || [];
  if (editId !== null) {
    const it = items.find(x => x.id === editId);
    $("modal-tag-title").textContent = `编辑 AprilTag #${editId}`;
    $("mt-id").value = it.id;
    $("mt-label").value = it.label || "";
    $("mt-family").value = it.family || "tag36h11";
    $("mt-size").value = mm(it.size_m);
    $("mt-x").value = mm(it.tag_in_shelf_base.xyz_m[0]);
    $("mt-y").value = mm(it.tag_in_shelf_base.xyz_m[1]);
    $("mt-z").value = mm(it.tag_in_shelf_base.xyz_m[2]);
    $("mt-r").value = it.tag_in_shelf_base.rpy_deg[0];
    $("mt-p").value = it.tag_in_shelf_base.rpy_deg[1];
    $("mt-yw").value = it.tag_in_shelf_base.rpy_deg[2];
  } else {
    const used = new Set(items.map(x => x.id));
    let nextId = 0; while (used.has(nextId)) nextId++;
    $("modal-tag-title").textContent = "添加 AprilTag 并标注到货架";
    $("mt-id").value = nextId;
    $("mt-label").value = nextId === 0 ? "左上横梁" : (nextId === 1 ? "右上横梁" : `Tag_${nextId}`);
    $("mt-family").value = layout.apriltags.default_family || "tag36h11";
    $("mt-size").value = mm(layout.apriltags.default_size_m || 0.05);
    // 默认贴在货架左上前缘便于直观看到
    const defX = nextId % 2 === 0 ? -layout.shelf.outer_size_m.width_x * 0.42 : layout.shelf.outer_size_m.width_x * 0.42;
    const defZ = layout.shelf.outer_size_m.height_z * 0.46;
    $("mt-x").value = mm(defX);
    $("mt-y").value = 0;
    $("mt-z").value = mm(defZ);
    $("mt-r").value = 90;
    $("mt-p").value = 0;
    $("mt-yw").value = 0;
  }
  updateTagModalUI();
  $("modal-tag").classList.add("show");
}

function closeTagModal() {
  $("modal-tag").classList.remove("show");
}

// ============================================================================
// 事件绑定
// ============================================================================
function bindAllEvents() {
  document.querySelectorAll(".tab").forEach(t => t.addEventListener("click", () => showTab(t.dataset.tab)));
  for (const id of ["view-scale","show-pitch","show-grid"]) $(id).addEventListener("change", renderAll);
  $("lane-select").addEventListener("change", e => selectLane(e.target.value));
  $("svg-shelf").addEventListener("click", e => {
    const tag = e.target.closest("[data-tid]"), lane = e.target.closest("[data-lane]");
    if (tag) {
      selTagId = Number(tag.dataset.tid);
      showTab("tags");
      renderAll();
    } else if (lane) selectLane(lane.dataset.lane);
  });
  $("layout-mode").addEventListener("change", e => {
    layout.shelf.lane_layout.mode = e.target.value;
    populateInputs(); setDirty(true); renderAll();
  });
  $("sync-anchors").addEventListener("click", () => {
    const sh = layout.shelf, ll = sh.lane_layout;
    const [x,y,z] = uniformFirst(sh);
    ll.two_point_anchors.first_lane_L1_C1_xyz_m = [x,y,z];
    ll.two_point_anchors.last_lane_L4_C8_xyz_m = [
      x + (sh.num_lanes_per_layer-1)*ll.uniform_center.pitch_x_m, y,
      z + (sh.num_layers-1)*ll.uniform_center.pitch_z_m
    ];
    populateInputs(); setDirty(true); renderAll();
  });
  $("center-grid").addEventListener("click", () => {
    const sh = layout.shelf;
    sh.lane_layout.uniform_center.center_offset_m[2] = -sh.lane_geometry_m.height_z/2;
    populateInputs(); setDirty(true); renderAll();
  });

  function bindNum(id, setter, optional=false) {
    const input = $(id);
    input.required = !optional;
    input.addEventListener("input", () => {
      if (!input.validity.valid) return;
      setter(input.value === "" ? null : input.valueAsNumber);
      setDirty(true);
      renderAll();
    });
  }

  for (const [id,axis] of [["in-current-w","width_x"],["in-current-h","height_z"]]) {
    bindNum(id, v => {
      const overrides = layout.shelf.lane_geometry_overrides_m;
      const key = selectedKey();
      const dims = overrides[key] || {};
      if (v === null) delete dims[axis];
      else dims[axis] = toM(v);
      if (Object.keys(dims).length) overrides[key] = dims;
      else delete overrides[key];
    }, true);
  }
  $("reset-size").addEventListener("click", () => {
    delete layout.shelf.lane_geometry_overrides_m[selectedKey()];
    syncSelection(); setDirty(true); renderAll();
  });
  for (const [prefix,block] of [["outer","outer_size_m"],["lane","lane_geometry_m"]]) {
    for (const [letter,axis] of [["w","width_x"],["d","depth_y"],["h","height_z"]]) {
      bindNum(`in-${prefix}-${letter}`, v => {
        layout.shelf[block][axis] = toM(v);
        if (prefix === "lane") syncSelection();
      });
    }
  }
  for (const axis of ["x","z"]) {
    bindNum("in-pitch-" + axis, v => {
      const sh = layout.shelf;
      const first = uniformFirst(sh);
      sh.lane_layout.uniform_center[`pitch_${axis}_m`] = toM(v);
      setUniformFirst(sh, first);
    });
  }
  for (const [i,axis] of ["x","y","z"].entries()) {
    bindNum("in-p0-" + axis, v => {
      const sh = layout.shelf, ll = sh.lane_layout;
      if (ll.mode === "uniform_center") {
        const first = uniformFirst(sh);
        first[i] = toM(v);
        setUniformFirst(sh, first);
      } else ll.two_point_anchors.first_lane_L1_C1_xyz_m[i] = toM(v);
    });
    bindNum("in-p1-" + axis, v => {
      layout.shelf.lane_layout.two_point_anchors.last_lane_L4_C8_xyz_m[i] = toM(v);
    });
    for (const [prefix,map] of [["lov","layer_overrides"],["cov","lane_overrides"]]) {
      bindNum(`in-${prefix}-${axis}`, v => {
        const overrides = layout.shelf.lane_layout[map];
        const key = prefix === "lov" ? `L${selLayer}` : selectedKey();
        overrides[key] = overrides[key] || {};
        overrides[key]["d"+axis] = toM(v);
      });
    }
  }
  $("btn-clear-lane-ov").addEventListener("click", () => {
    delete layout.shelf.lane_layout.layer_overrides[`L${selLayer}`];
    delete layout.shelf.lane_layout.lane_overrides[selectedKey()];
    syncSelection(); setDirty(true); renderAll();
  });
  $("in-tag-family").addEventListener("change", e => { layout.apriltags.default_family = e.target.value; setDirty(true); });
  $("in-fusion-strategy").addEventListener("change", e => { layout.apriltags.fusion.strategy = e.target.value; setDirty(true); });
  bindNum("in-tag-default-size", v => { layout.apriltags.default_size_m = toM(v); });

  // AprilTag modal events
  $("btn-add-tag").addEventListener("click", () => openTagModal(null));
  $("btn-close-tag-modal").addEventListener("click", closeTagModal);
  $("btn-cancel-tag").addEventListener("click", closeTagModal);

  document.querySelectorAll("[data-tinput]").forEach(btn => {
    btn.addEventListener("click", () => {
      const prevMode = tagInputMode;
      const newMode = btn.dataset.tinput;
      if (prevMode === newMode) return;
      // 切换模式时自动把当前值等价转换到另一侧，零手算损失
      const { tagToShelf, tagInShelf } = getTagModalTransforms();
      tagInputMode = newMode;
      const target = newMode === "shelf_to_tag" ? tagInShelf : tagToShelf;
      $("mt-x").value = mm(target.xyz_m[0]);
      $("mt-y").value = mm(target.xyz_m[1]);
      $("mt-z").value = mm(target.xyz_m[2]);
      $("mt-r").value = target.rpy_deg[0];
      $("mt-p").value = target.rpy_deg[1];
      $("mt-yw").value = target.rpy_deg[2];
      updateTagModalUI();
    });
  });

  document.querySelectorAll("[data-preset]").forEach(btn => {
    btn.addEventListener("click", () => {
      const map = {
        front_upright: [90, 0, 0],
        front_cw90:    [90, -90, 0],
        front_ccw90:   [90, 90, 0],
        front_180:     [90, 180, 0],
      };
      const [r, p, y] = map[btn.dataset.preset];
      $("mt-r").value = r; $("mt-p").value = p; $("mt-yw").value = y;
      updateTagModalPreview();
    });
  });

  ["mt-x","mt-y","mt-z","mt-r","mt-p","mt-yw"].forEach(id => {
    $(id).addEventListener("input", updateTagModalPreview);
  });

  $("btn-confirm-tag").addEventListener("click", () => {
    const id = parseInt($("mt-id").value, 10);
    if (Number.isNaN(id) || id < 0) { showToast("请输入有效的非负整数 Tag ID", true); return; }
    const sizeM = toM($("mt-size").value);
    if (sizeM <= 0.005) { showToast("Tag 边长必须大于 5 mm", true); return; }
    const { tagToShelf, tagInShelf } = getTagModalTransforms();
    const items = layout.apriltags.items || [];
    const conflict = items.find(x => x.id === id && x.id !== editingOldTagId);
    if (conflict) { showToast(`Tag #${id} 已存在，请更换 ID 或直接编辑已有 Tag`, true); return; }

    const newItem = {
      id,
      label: $("mt-label").value.trim() || `Tag_${id}`,
      family: $("mt-family").value,
      size_m: sizeM,
      tag_to_shelf_base: tagToShelf,
      tag_in_shelf_base: tagInShelf,
    };
    const filtered = items.filter(x => x.id !== editingOldTagId);
    filtered.push(newItem);
    filtered.sort((a, b) => a.id - b.id);
    layout.apriltags.items = filtered;
    selTagId = id;
    closeTagModal();
    setDirty(true);
    renderAll();
    showToast(`已将 Tag #${id} 加入草稿`);
  });

  // Reload & Save Confirmation Gate
  $("btn-reload").addEventListener("click", async () => {
    if (isDirty && !confirm("放弃当前未保存修改，重新读取磁盘文件？")) return;
    await loadFromServer();
    showToast("已重新读取磁盘上的配置文件");
  });

  $("btn-save").addEventListener("click", async () => {
    const invalid = document.querySelector(".tab-body input:invalid");
    if (invalid) {
      showTab(invalid.closest(".tab-body").id.slice(4));
      const section = invalid.closest("details");
      if (section) section.open = true;
      invalid.reportValidity();
      return;
    }
    try {
      const resp = await fetch("/api/preview", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(layout),
      });
      const res = await resp.json();
      if (!resp.ok) throw new Error(res.error || "预览生成失败");
      $("ms-summary").textContent = `${targetFilePath} · ${res.layout.apriltags.items.length} 个 AprilTag · ${Object.keys(res.layout.resolved.lanes).length} 个通道`;
      const mw = $("ms-warnings");
      if (res.warnings && res.warnings.length) {
        mw.textContent = "⚠ 注意：" + res.warnings.join(" ｜ ");
        mw.classList.add("show");
      } else {
        mw.classList.remove("show");
      }
      $("ms-yaml").textContent = res.yaml;
      $("modal-save").classList.add("show");
    } catch (e) {
      showToast("生成写入预览失败：" + e.message, true);
    }
  });

  const closeSave = () => $("modal-save").classList.remove("show");
  $("btn-close-save-modal").addEventListener("click", closeSave);
  $("btn-cancel-save").addEventListener("click", closeSave);

  $("btn-confirm-save").addEventListener("click", async () => {
    try {
      const resp = await fetch("/api/layout", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(layout),
      });
      const res = await resp.json();
      if (!resp.ok) throw new Error(res.error || "写入失败");
      layout = res.layout;
      closeSave();
      populateInputs();
      setDirty(false);
      renderAll();
      showToast("已确认并成功写入 " + targetFilePath);
    } catch (e) {
      showToast("写入文件失败：" + e.message, true);
    }
  });
}

async function loadFromServer() {
  const resp = await fetch("/api/layout");
  const res = await resp.json();
  if (!resp.ok) throw new Error(res.error || "读取失败");
  layout = res.layout;
  targetFilePath = res.file_path;
  $("hdr-filepath").textContent = targetFilePath.split("/").pop();
  $("hdr-filepath").title = targetFilePath;
  if ((layout.apriltags.items || []).length > 0) {
    selTagId = layout.apriltags.items[0].id;
  } else {
    selTagId = null;
  }
  populateInputs();
  setDirty(false);
  renderAll();
}

bindAllEvents();
loadFromServer().catch(e => showToast("读取配置文件失败：" + e.message, true));
</script>
</body>
</html>
"""


# ==============================================================================
# 本地 HTTP 服务（读取 / 预览 / 确认写入 YAML）
# ==============================================================================

def make_handler(layout_path: Path):
    file_lock = threading.Lock()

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
                        data = load_layout_file(layout_path)
                    self._send_json(HTTPStatus.OK, {
                        "file_path": str(layout_path),
                        "layout": data,
                    })
                except Exception as exc:
                    self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": str(exc)})
                return

            self.send_error(HTTPStatus.NOT_FOUND, "Not Found")

        def do_POST(self) -> None:
            if self.path == "/api/preview":
                try:
                    payload = self._read_json_body()
                    data, warnings = normalize_and_resolve(payload)
                    yaml_text = dump_layout_yaml(data)
                    self._send_json(HTTPStatus.OK, {
                        "file_path": str(layout_path),
                        "layout": data,
                        "warnings": warnings,
                        "yaml": yaml_text,
                    })
                except Exception as exc:
                    self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
                return

            if self.path == "/api/layout":
                try:
                    payload = self._read_json_body()
                    with file_lock:
                        data, warnings, yaml_text = save_layout_file(layout_path, payload)
                    print(f"[SAVED] 已写入 {layout_path}（AprilTag={len(data['apriltags']['items'])} 个）", flush=True)
                    self._send_json(HTTPStatus.OK, {
                        "file_path": str(layout_path),
                        "layout": data,
                        "warnings": warnings,
                        "yaml": yaml_text,
                    })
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
    print(f"  已载入   : {len(initial['apriltags']['items'])} 个 AprilTag | "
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
