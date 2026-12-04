#!/usr/bin/env python3
"""EX001 咖啡架相对位姿可视化与标注工具（shelf_layout_tool.py）。

功能说明：
1. 启动本地 Web 可视化标注界面（零外网依赖，纯标准库 + PyYAML，宿主机与容器内均可运行）；
2. 启动后直接读入现有的 coffee_shelf_layout.yaml，按真实毫米比例可视化：
   - 咖啡架外框与中心坐标系 shelf_base
   - 4 层 × 8 通道（支持「等距对称生成」与「首尾 2 点自动等分」，以及单层/单通道稀疏微调）
   - 每个通道内宽 3 × 高 1~3（9 个固定编号）长方形咖啡盒中心与深度侧面图
   - AprilTag（未初始化时不绘制；点击“+ 添加 AprilTag”输入相对关系并确认后即刻标注上货架，
     每个 Tag 独立维护 tag_to_shelf_base，并实时互算 tag_in_shelf_base 以支持多 Tag 融合）
3. 所有修改仅在草稿态实时预览，点击“确认并写入文件”并二次确认后，才原子写入 YAML 文件
   （自动保留 .bak 备份并同步写入 resolved 展开表）。

用法：
  python3 /home/xr/seu_ws/src/grasp_box/tools/shelf_layout_tool.py
  # 可选参数：
  python3 /home/xr/seu_ws/src/grasp_box/tools/shelf_layout_tool.py \
      --file /home/xr/seu_ws/src/grasp_box/config/coffee_shelf_layout.yaml \
      --host 0.0.0.0 --port 8788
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
# 参数化货架 / 通道 / 9 格咖啡盒解析与校验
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
    c_off = [float(v) for v in uc.get("center_offset_m", [0.0, 0.0, -0.140])]

    tp = ll.get("two_point_anchors") or {}
    p0 = [float(v) for v in tp.get("first_lane_L1_C1_xyz_m", [-0.392, 0.0, -0.620])]
    p1 = [float(v) for v in tp.get("last_lane_L4_C8_xyz_m", [0.392, 0.0, 0.340])]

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
                "pose_in_shelf_base": {
                    "xyz_m": _round_list([x, y, z]),
                    "rpy_deg": _round_list([r, p, yw], 4),
                },
            }
    return resolved


def resolve_box_slots(layout: Dict[str, Any]) -> Dict[int, Dict[str, Any]]:
    bs = layout["box_slots"]
    cols = int(bs.get("cols_x", 3))
    stacks = int(bs.get("max_stacks_z", 3))
    sz = bs["box_size_m"]
    bw = float(sz["width_x"])
    bd = float(sz["depth_y"])
    bh = float(sz["height_z"])

    gen = bs["generator"]
    gx = float(gen.get("gap_x_m", 0.003))
    gz = float(gen.get("gap_z_m", 0.0))
    front_inset = float(gen.get("front_inset_y_m", 0.010))
    bot_off = float(gen.get("bottom_offset_z_m", 0.0))
    cx_off = float(gen.get("center_offset_x_m", 0.0))
    slot_ov = bs.get("slot_overrides") or {}

    col_names = {1: "左", 2: "中", 3: "右"}
    stack_names = {1: "底", 2: "中", 3: "顶"}
    pitch_x = bw + gx

    resolved: Dict[int, Dict[str, Any]] = {}
    for stack in range(1, stacks + 1):
        for col in range(1, cols + 1):
            slot_id = (stack - 1) * cols + col
            ov = slot_ov.get(slot_id) or slot_ov.get(str(slot_id)) or {}
            x = cx_off + (col - (cols + 1) / 2.0) * pitch_x + float(ov.get("dx", 0.0))
            y = front_inset + bd / 2.0 + float(ov.get("dy", 0.0))
            z = bot_off + (stack - 0.5) * bh + (stack - 1) * gz + float(ov.get("dz", 0.0))
            r = float(ov.get("droll", 0.0))
            p = float(ov.get("dpitch", 0.0))
            yw = float(ov.get("dyaw", 0.0))
            label = f"{col_names.get(col, f'列{col}')}{stack_names.get(stack, f'叠{stack}')}"
            resolved[slot_id] = {
                "slot_id": slot_id,
                "col": col,
                "stack": stack,
                "label": label,
                "pose_in_lane": {
                    "xyz_m": _round_list([x, y, z]),
                    "rpy_deg": _round_list([r, p, yw], 4),
                },
            }
    return resolved


def normalize_and_resolve(raw_layout: Dict[str, Any]) -> Tuple[Dict[str, Any], List[str]]:
    """规范化配置、同步 AprilTag 双向变换、展开 32 通道与 9 格咖啡盒，并返回几何告警列表。"""
    data = copy.deepcopy(raw_layout)
    warnings: List[str] = []

    # 1. 同步每个 AprilTag 的 tag_to_shelf_base 与 tag_in_shelf_base，确保绝对一致
    tags_block = data.setdefault("apriltags", {})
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

    bs = data["box_slots"]
    raw_sov = bs.get("slot_overrides") or {}
    cleaned_sov = {}
    for k, v in raw_sov.items():
        if not isinstance(v, dict):
            continue
        vals = {fk: round(float(fv), 6) for fk, fv in v.items() if abs(float(fv)) > 1e-7}
        if vals:
            cleaned_sov[int(k)] = vals
    bs["slot_overrides"] = cleaned_sov

    # 3. 展开全部 32 通道与 9 格咖啡盒
    resolved_lanes = resolve_lanes(data)
    resolved_slots = resolve_box_slots(data)
    data["resolved"] = {
        "lanes": resolved_lanes,
        "box_slots": resolved_slots,
    }

    # 4. 几何干涉检查（给用户的友好提示，不阻止保存）
    lg = data["shelf"]["lane_geometry_m"]
    lw, ld, lh = float(lg["width_x"]), float(lg["depth_y"]), float(lg["height_z"])
    sz = bs["box_size_m"]
    bw, bd, bh = float(sz["width_x"]), float(sz["depth_y"]), float(sz["height_z"])
    gen = bs["generator"]
    cols = int(bs.get("cols_x", 3))
    stacks = int(bs.get("max_stacks_z", 3))
    total_bw = cols * bw + max(0, cols - 1) * float(gen.get("gap_x_m", 0.0))
    total_bh = stacks * bh + max(0, stacks - 1) * float(gen.get("gap_z_m", 0.0)) + float(gen.get("bottom_offset_z_m", 0.0))
    total_bd = float(gen.get("front_inset_y_m", 0.0)) + bd

    if total_bw > lw + 1e-6:
        warnings.append(f"3 列咖啡盒总宽 ({total_bw*1000:.1f} mm) 超过单通道净宽 ({lw*1000:.1f} mm)！")
    if total_bh > lh + 1e-6:
        warnings.append(f"3 叠咖啡盒总高 ({total_bh*1000:.1f} mm) 超过单通道净高 ({lh*1000:.1f} mm)！")
    if total_bd > ld + 1e-6:
        warnings.append(f"咖啡盒退距+深度 ({total_bd*1000:.1f} mm) 超过单通道深度 ({ld*1000:.1f} mm)！")

    outer = data["shelf"]["outer_size_m"]
    ow, oh = float(outer["width_x"]), float(outer["height_z"])
    for key, linfo in resolved_lanes.items():
        lx, _, lz = linfo["pose_in_shelf_base"]["xyz_m"]
        if abs(lx) + lw / 2.0 > ow / 2.0 + 1e-4 or lz < -oh / 2.0 - 1e-4 or lz + lh > oh / 2.0 + 1e-4:
            warnings.append(f"通道 {key} 超出货架参考外框范围（可按实测增大货架外框尺寸或调整通道间距）。")
            break

    return data, warnings


def dump_layout_yaml(data: Dict[str, Any]) -> str:
    header = (
        "# ==============================================================================\n"
        "# EX001 咖啡盒货架相对位姿定义文件（coffee_shelf_layout.yaml）\n"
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
<title>EX001 咖啡架相对位姿可视化标注工具</title>
<style>
  :root {
    --bg: #0f172a;
    --panel: #1e293b;
    --panel2: #0b1222;
    --border: #334155;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --accent2: #818cf8;
    --ok: #34d399;
    --warn: #fbbf24;
    --err: #f87171;
    --tag: #f59e0b;
    --box: #a78bfa;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif;
    background: var(--bg);
    color: var(--text);
    font-size: 13px;
    height: 100vh;
    display: flex;
    flex-direction: column;
    overflow: hidden;
  }
  header {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    padding: 10px 16px;
    background: var(--panel);
    border-bottom: 1px solid var(--border);
    flex-shrink: 0;
  }
  .brand { display: flex; align-items: center; gap: 10px; min-width: 0; }
  .brand h1 { margin: 0; font-size: 15px; font-weight: 700; white-space: nowrap; }
  .filepath {
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 12px;
    color: var(--muted);
    background: var(--panel2);
    padding: 3px 8px;
    border-radius: 6px;
    border: 1px solid var(--border);
    overflow: hidden;
    text-overflow: ellipsis;
    white-space: nowrap;
    max-width: 420px;
  }
  .badge {
    font-size: 12px;
    padding: 3px 9px;
    border-radius: 999px;
    border: 1px solid var(--border);
    white-space: nowrap;
  }
  .badge.clean { color: var(--ok); border-color: rgba(52,211,153,.4); background: rgba(52,211,153,.1); }
  .badge.dirty { color: var(--warn); border-color: rgba(251,191,36,.5); background: rgba(251,191,36,.15); font-weight: 600; }
  .actions { display: flex; align-items: center; gap: 8px; flex-shrink: 0; }
  button {
    cursor: pointer;
    border: 1px solid var(--border);
    background: var(--panel2);
    color: var(--text);
    padding: 6px 12px;
    border-radius: 7px;
    font-size: 12px;
    font-weight: 600;
    transition: all .15s;
  }
  button:hover { border-color: var(--accent); color: #fff; }
  button.primary { background: #0284c7; border-color: #38bdf8; color: #fff; }
  button.primary:hover { background: #0369a1; }
  button.success { background: #059669; border-color: #34d399; color: #fff; }
  button.success:hover { background: #047857; }
  button.warn { background: #b45309; border-color: #fbbf24; color: #fff; }
  button.danger { background: #991b1b; border-color: #f87171; color: #fff; }
  button.sm { padding: 4px 8px; font-size: 11px; }

  .workspace {
    flex: 1;
    display: grid;
    grid-template-columns: 375px 1fr;
    min-height: 0;
  }
  .sidebar {
    background: var(--panel);
    border-right: 1px solid var(--border);
    display: flex;
    flex-direction: column;
    min-height: 0;
  }
  .tabs {
    display: grid;
    grid-template-columns: repeat(4, 1fr);
    border-bottom: 1px solid var(--border);
    background: var(--panel2);
    flex-shrink: 0;
  }
  .tab {
    padding: 9px 4px;
    text-align: center;
    cursor: pointer;
    font-size: 12px;
    font-weight: 600;
    color: var(--muted);
    border-bottom: 2px solid transparent;
    user-select: none;
  }
  .tab.active { color: var(--accent); border-bottom-color: var(--accent); background: var(--panel); }
  .tab-body {
    flex: 1;
    overflow-y: auto;
    padding: 12px;
    display: flex;
    flex-direction: column;
    gap: 12px;
  }
  .card {
    background: var(--panel2);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 10px 12px;
    display: flex;
    flex-direction: column;
    gap: 8px;
  }
  .card-title {
    font-size: 12px;
    font-weight: 700;
    color: var(--accent);
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 6px;
  }
  .hint { font-size: 11.5px; color: var(--muted); line-height: 1.45; }
  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  .grid3 { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 6px; }
  .field { display: flex; flex-direction: column; gap: 3px; }
  .field label { font-size: 11px; color: var(--muted); }
  .field input, .field select {
    width: 100%;
    padding: 5px 7px;
    border-radius: 6px;
    border: 1px solid var(--border);
    background: var(--panel);
    color: var(--text);
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 12px;
  }
  .field input:focus, .field select:focus { outline: none; border-color: var(--accent); }
  .mode-switch {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 6px;
  }
  .mode-btn {
    padding: 6px 8px;
    font-size: 11.5px;
    text-align: center;
    border-radius: 6px;
    border: 1px solid var(--border);
    background: var(--panel);
    color: var(--muted);
    cursor: pointer;
  }
  .mode-btn.active { border-color: var(--accent); color: #fff; background: rgba(56,189,248,.18); }

  .tag-list { display: flex; flex-direction: column; gap: 8px; }
  .tag-item {
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 8px 10px;
    background: var(--panel);
    display: flex;
    flex-direction: column;
    gap: 5px;
    cursor: pointer;
  }
  .tag-item.selected { border-color: var(--tag); box-shadow: 0 0 0 1px rgba(245,158,11,.45); }
  .tag-head { display: flex; align-items: center; justify-content: space-between; gap: 6px; }
  .mono { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; }

  .canvas-area {
    display: grid;
    grid-template-rows: 1fr 275px;
    min-height: 0;
    background: #080e1a;
  }
  .stage-top {
    position: relative;
    display: flex;
    flex-direction: column;
    border-bottom: 1px solid var(--border);
    min-height: 0;
  }
  .toolbar {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    padding: 7px 12px;
    background: rgba(30,41,59,.85);
    border-bottom: 1px solid var(--border);
    font-size: 12px;
  }
  .toolbar label { display: inline-flex; align-items: center; gap: 4px; color: var(--muted); cursor: pointer; }
  .svg-wrap { flex: 1; min-height: 0; position: relative; overflow: hidden; }
  svg.main-svg { width: 100%; height: 100%; display: block; }

  .stage-bottom {
    display: grid;
    grid-template-columns: 1.35fr 1fr 1.15fr;
    gap: 1px;
    background: var(--border);
    min-height: 0;
  }
  .sub-panel {
    background: var(--panel2);
    display: flex;
    flex-direction: column;
    min-height: 0;
    overflow: hidden;
  }
  .sub-head {
    padding: 6px 10px;
    background: var(--panel);
    border-bottom: 1px solid var(--border);
    font-size: 12px;
    font-weight: 700;
    display: flex;
    align-items: center;
    justify-content: space-between;
  }
  .sub-body { flex: 1; min-height: 0; overflow: auto; padding: 6px; }

  .warn-banner {
    background: rgba(251,191,36,.14);
    border-bottom: 1px solid rgba(251,191,36,.45);
    color: #fde68a;
    padding: 6px 14px;
    font-size: 12px;
    display: none;
  }
  .warn-banner.show { display: block; }

  /* Modal */
  .modal-mask {
    position: fixed;
    inset: 0;
    background: rgba(2,6,23,.75);
    display: none;
    align-items: center;
    justify-content: center;
    z-index: 100;
    padding: 16px;
  }
  .modal-mask.show { display: flex; }
  .modal {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 12px;
    width: 100%;
    max-width: 680px;
    max-height: 88vh;
    display: flex;
    flex-direction: column;
    overflow: hidden;
    box-shadow: 0 20px 50px rgba(0,0,0,.55);
  }
  .modal-head {
    padding: 12px 16px;
    border-bottom: 1px solid var(--border);
    display: flex;
    align-items: center;
    justify-content: space-between;
    font-weight: 700;
    font-size: 14px;
  }
  .modal-body { padding: 14px 16px; overflow-y: auto; display: flex; flex-direction: column; gap: 10px; }
  .modal-foot {
    padding: 10px 16px;
    border-top: 1px solid var(--border);
    display: flex;
    justify-content: flex-end;
    gap: 8px;
    background: var(--panel2);
  }
  pre.yaml-preview {
    margin: 0;
    padding: 10px;
    background: #060b16;
    border: 1px solid var(--border);
    border-radius: 8px;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 11.5px;
    line-height: 1.45;
    max-height: 330px;
    overflow: auto;
    color: #cbd5e1;
  }
  table.mini { width: 100%; border-collapse: collapse; font-size: 11.5px; }
  table.mini th, table.mini td { padding: 4px 6px; border-bottom: 1px solid var(--border); text-align: left; }
  table.mini th { color: var(--muted); position: sticky; top: 0; background: var(--panel); }
  .toast {
    position: fixed;
    right: 18px;
    bottom: 18px;
    background: #065f46;
    border: 1px solid #34d399;
    color: #ecfdf5;
    padding: 10px 14px;
    border-radius: 9px;
    font-size: 12.5px;
    font-weight: 600;
    z-index: 200;
    display: none;
    box-shadow: 0 10px 25px rgba(0,0,0,.45);
  }
  .toast.err { background: #7f1d1d; border-color: #f87171; }
  .hidden { display: none !important; }
</style>
</head>
<body>
  <header>
    <div class="brand">
      <h1>EX001 咖啡架相对位姿可视化标注工具</h1>
      <span id="hdr-filepath" class="filepath">加载中...</span>
      <span id="hdr-dirty" class="badge clean">已与文件同步</span>
    </div>
    <div class="actions">
      <button id="btn-add-tag-top" class="warn">+ 添加 AprilTag</button>
      <button id="btn-reload">重新读取文件</button>
      <button id="btn-save" class="success">确认并写入文件</button>
    </div>
  </header>

  <div id="warn-banner" class="warn-banner"></div>

  <div class="workspace">
    <!-- Left Sidebar -->
    <aside class="sidebar">
      <div class="tabs">
        <div class="tab active" data-tab="tags">AprilTag</div>
        <div class="tab" data-tab="shelf">货架&amp;通道</div>
        <div class="tab" data-tab="boxes">咖啡盒9格</div>
        <div class="tab" data-tab="summary">坐标总览</div>
      </div>

      <!-- TAB 1: AprilTags -->
      <div id="tab-tags" class="tab-body">
        <div class="card">
          <div class="card-title">
            <span>AprilTag 标注管理（<span id="tag-count">0</span> 个）</span>
            <button id="btn-add-tag" class="primary sm">+ 添加 AprilTag</button>
          </div>
          <div class="hint">
            未初始化任何 Tag 时货架上<b>不绘制</b> AprilTag。每个 Tag 均独立维护 <code>tag_to_shelf_base</code>（Tag→货架中心偏移），多 Tag 同框时自动融合定位。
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
              <input id="in-tag-default-size" type="number" step="1" />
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

      <!-- TAB 2: Shelf & 32 Lanes -->
      <div id="tab-shelf" class="tab-body hidden">
        <div class="card">
          <div class="card-title">货架参考外框 &amp; 单通道净尺寸 (mm)</div>
          <div class="grid3">
            <div class="field"><label>货架宽 X</label><input id="in-outer-w" type="number" step="1" /></div>
            <div class="field"><label>货架深 Y</label><input id="in-outer-d" type="number" step="1" /></div>
            <div class="field"><label>货架高 Z</label><input id="in-outer-h" type="number" step="1" /></div>
          </div>
          <div class="grid3">
            <div class="field"><label>单通道宽 X</label><input id="in-lane-w" type="number" step="0.5" /></div>
            <div class="field"><label>单通道深 Y</label><input id="in-lane-d" type="number" step="1" /></div>
            <div class="field"><label>单通道高 Z</label><input id="in-lane-h" type="number" step="1" /></div>
          </div>
        </div>

        <div class="card">
          <div class="card-title">
            <span>32 通道快捷生成（不用逐个标！）</span>
          </div>
          <div class="mode-switch">
            <div class="mode-btn" data-lmode="uniform_center">模式A：间距对称自动算</div>
            <div class="mode-btn" data-lmode="two_point_anchors">模式B：标首尾2点自动等分</div>
          </div>

          <div id="pane-uniform" class="grid2">
            <div class="field"><label>通道横向中心距 pitch_x (mm)</label><input id="in-pitch-x" type="number" step="0.5" /></div>
            <div class="field"><label>层间竖向中心距 pitch_z (mm)</label><input id="in-pitch-z" type="number" step="0.5" /></div>
            <div class="field"><label>通道前缘深度 front_y (mm)</label><input id="in-front-y" type="number" step="0.5" /></div>
            <div class="field"><label>网格整体 Z 偏置 (mm)</label><input id="in-coff-z" type="number" step="0.5" /></div>
            <div class="field"><label>网格整体 X 偏置 (mm)</label><input id="in-coff-x" type="number" step="0.5" /></div>
            <div class="field"><label>网格整体 Y 偏置 (mm)</label><input id="in-coff-y" type="number" step="0.5" /></div>
            <div style="grid-column: 1 / -1; display:flex; gap:6px;">
              <button id="btn-center-z" class="sm" style="flex:1;">令32通道上下居中 (cz = -通道高/2)</button>
            </div>
          </div>

          <div id="pane-anchors" class="hidden" style="display:flex; flex-direction:column; gap:8px;">
            <div class="hint">只需拿卷尺量<b>最左下通道 L1_C1</b> 与 <b>最右上通道 L4_C8</b> 相对货架中心的距离，中间 30 个通道自动等分！</div>
            <div class="grid3">
              <div class="field"><label>L1_C1 X (mm)</label><input id="in-p0-x" type="number" step="0.5" /></div>
              <div class="field"><label>L1_C1 Y (mm)</label><input id="in-p0-y" type="number" step="0.5" /></div>
              <div class="field"><label>L1_C1 Z (mm)</label><input id="in-p0-z" type="number" step="0.5" /></div>
            </div>
            <div class="grid3">
              <div class="field"><label>L4_C8 X (mm)</label><input id="in-p1-x" type="number" step="0.5" /></div>
              <div class="field"><label>L4_C8 Y (mm)</label><input id="in-p1-y" type="number" step="0.5" /></div>
              <div class="field"><label>L4_C8 Z (mm)</label><input id="in-p1-z" type="number" step="0.5" /></div>
            </div>
            <button id="btn-sync-anchors" class="sm">从当前通道结果同步首尾 2 锚点</button>
          </div>
        </div>

        <div class="card">
          <div class="card-title">
            <span>局部微调（当前选中：<span id="ov-lane-key" class="mono">L2_C3</span>）</span>
            <button id="btn-clear-lane-ov" class="sm">清零当前微调</button>
          </div>
          <div class="hint">整层偏差调“整层微调”，单个通道偏差调“单通道微调”，其余通道不受影响。</div>
          <div class="field"><label>整层微调 (<span id="ov-layer-label" class="mono">L2</span>) dx / dy / dz (mm)</label></div>
          <div class="grid3">
            <div class="field"><input id="in-lov-x" type="number" step="0.5" placeholder="dx" /></div>
            <div class="field"><input id="in-lov-y" type="number" step="0.5" placeholder="dy" /></div>
            <div class="field"><input id="in-lov-z" type="number" step="0.5" placeholder="dz" /></div>
          </div>
          <div class="field"><label>单通道微调 (<span id="ov-lane-label" class="mono">L2_C3</span>) dx / dy / dz (mm)</label></div>
          <div class="grid3">
            <div class="field"><input id="in-cov-x" type="number" step="0.5" placeholder="dx" /></div>
            <div class="field"><input id="in-cov-y" type="number" step="0.5" placeholder="dy" /></div>
            <div class="field"><input id="in-cov-z" type="number" step="0.5" placeholder="dz" /></div>
          </div>
        </div>
      </div>

      <!-- TAB 3: Coffee Box 9 Slots -->
      <div id="tab-boxes" class="tab-body hidden">
        <div class="card">
          <div class="card-title">单盒尺寸与 9 格自动排布（全 32 通道共享）</div>
          <div class="hint">只需量 <b>1 个咖啡盒的长宽高</b> 和间隙，系统自动算出宽 3 × 高 3 全部 9 个咖啡盒中心到通道坐标系的距离。</div>
          <div class="grid3">
            <div class="field"><label>盒宽 X (mm)</label><input id="in-box-w" type="number" step="0.5" /></div>
            <div class="field"><label>盒深 Y (mm)</label><input id="in-box-d" type="number" step="0.5" /></div>
            <div class="field"><label>盒高 Z (mm)</label><input id="in-box-h" type="number" step="0.5" /></div>
          </div>
          <div class="grid2">
            <div class="field"><label>左右盒间隙 gap_x (mm)</label><input id="in-gap-x" type="number" step="0.5" /></div>
            <div class="field"><label>上下叠间隙 gap_z (mm)</label><input id="in-gap-z" type="number" step="0.5" /></div>
            <div class="field"><label>盒前端退距 front_inset_y (mm)</label><input id="in-inset-y" type="number" step="0.5" /></div>
            <div class="field"><label>最底排距底板偏移 Z (mm)</label><input id="in-bot-z" type="number" step="0.5" /></div>
          </div>
          <div class="field"><label>3 列整体左右偏置 X (mm)</label><input id="in-cx-off" type="number" step="0.5" /></div>
        </div>

        <div class="card">
          <div class="card-title">
            <span>单槽位微调（当前选中：槽位 #<span id="ov-slot-id">5</span>）</span>
            <button id="btn-clear-slot-ov" class="sm">清零此槽位</button>
          </div>
          <div class="hint">若 9 格里某 1 格需要单独微调，在右侧放大图点击该咖啡盒后修改此处 (mm)。</div>
          <div class="grid3">
            <div class="field"><label>dx (mm)</label><input id="in-sov-x" type="number" step="0.5" /></div>
            <div class="field"><label>dy (mm)</label><input id="in-sov-y" type="number" step="0.5" /></div>
            <div class="field"><label>dz (mm)</label><input id="in-sov-z" type="number" step="0.5" /></div>
          </div>
        </div>
      </div>

      <!-- TAB 4: Summary -->
      <div id="tab-summary" class="tab-body hidden">
        <div class="card">
          <div class="card-title">9 格咖啡盒中心相对通道坐标 (mm)</div>
          <table class="mini">
            <thead><tr><th>编号</th><th>位置</th><th>X(右)</th><th>Y(里)</th><th>Z(上)</th></tr></thead>
            <tbody id="tbl-slots"></tbody>
          </table>
        </div>
        <div class="card">
          <div class="card-title">32 个通道原点相对货架中心 (mm)</div>
          <div style="max-height:260px; overflow:auto;">
            <table class="mini">
              <thead><tr><th>通道</th><th>X(右)</th><th>Y(里)</th><th>Z(上)</th></tr></thead>
              <tbody id="tbl-lanes"></tbody>
            </table>
          </div>
        </div>
      </div>
    </aside>

    <!-- Right Visual Canvas Area -->
    <main class="canvas-area">
      <!-- Top: Full 4x8 Shelf Front View (True Scale SVG) -->
      <section class="stage-top">
        <div class="toolbar">
          <div style="display:flex; align-items:center; gap:12px;">
            <span style="font-weight:700; color:var(--accent);">咖啡架正面真实比例视图（X-Z 平面，原点 O = shelf_base 货架中心）</span>
            <span class="mono" style="color:var(--muted); font-size:11.5px;">+X→右 · +Y⊗进槽向里 · +Z↑上</span>
          </div>
          <div style="display:flex; align-items:center; gap:10px;">
            <label><input id="chk-boxes" type="checkbox" checked /> 显示全部咖啡盒</label>
            <label><input id="chk-dims" type="checkbox" checked /> 显示距离标尺</label>
            <label><input id="chk-grid" type="checkbox" checked /> 显示网格</label>
          </div>
        </div>
        <div class="svg-wrap">
          <svg id="svg-shelf" class="main-svg"></svg>
        </div>
      </section>

      <!-- Bottom: Single Lane Zoom (Front XZ + Side Depth YZ + Selected Detail) -->
      <section class="stage-bottom">
        <div class="sub-panel">
          <div class="sub-head">
            <span>通道正面放大（<span id="zoom-lane-name" class="mono" style="color:var(--accent);">L2_C3</span>，点击选择 1~9 盒）</span>
            <span class="mono" style="color:var(--muted); font-size:11px;">X-Z 视图</span>
          </div>
          <div class="sub-body" style="padding:0;">
            <svg id="svg-lane-front" style="width:100%; height:100%; display:block;"></svg>
          </div>
        </div>

        <div class="sub-panel">
          <div class="sub-head">
            <span>通道侧面深度视图</span>
            <span class="mono" style="color:var(--muted); font-size:11px;">Y(进深)-Z(高)</span>
          </div>
          <div class="sub-body" style="padding:0;">
            <svg id="svg-lane-side" style="width:100%; height:100%; display:block;"></svg>
          </div>
        </div>

        <div class="sub-panel">
          <div class="sub-head">
            <span>实时位姿与链式换算核对</span>
            <span id="sel-summary-badge" class="mono" style="color:var(--ok); font-size:11px;"></span>
          </div>
          <div id="detail-readout" class="sub-body mono" style="font-size:11.5px; line-height:1.55;"></div>
        </div>
      </section>
    </main>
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
          <div class="card-title">输入方式（两种等价，自动严格 SE(3) 双向互算）</div>
          <div class="mode-switch">
            <div class="mode-btn active" data-tinput="shelf_to_tag">① 输入 Tag 在货架中心的位置 (最直观)</div>
            <div class="mode-btn" data-tinput="tag_to_shelf">② 直接输入 Tag→货架中心偏移 (T_tag_shelf)</div>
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
          <div class="card-title">实时互算预览（将同时核对后写入配置）</div>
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
        <span>最终确认：写入咖啡架相对位姿文件</span>
        <button id="btn-close-save-modal" class="sm">✕</button>
      </div>
      <div class="modal-body">
        <div id="ms-summary" class="hint" style="color:var(--text);"></div>
        <div id="ms-warnings" class="warn-banner" style="border-radius:8px; border:1px solid rgba(251,191,36,.45);"></div>
        <div class="hint">即将写入的完整 YAML 内容预览（写入前会自动将旧文件备份为 <code>.bak</code>）：</div>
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
let selLayer = 2;
let selLane = 3;
let selSlot = 5;
let selTagId = null;

// Tag modal state
let editingOldTagId = null;
let tagInputMode = "shelf_to_tag"; // "shelf_to_tag" | "tag_to_shelf"

const $ = (id) => document.getElementById(id);
const mm = (m) => +(Number(m) * 1000).toFixed(2);
const toM = (valMm) => +(Number(valMm || 0) / 1000).toFixed(6);
const fmtMm = (m) => `${(Number(m) * 1000).toFixed(1)}`;
const fmtM = (m) => Number(m).toFixed(4);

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
    b.textContent = "● 有未保存修改（点击右侧确认写入）";
    b.className = "badge dirty";
  } else {
    b.textContent = "已与文件同步";
    b.className = "badge clean";
  }
}

// ============================================================================
// 客户端实时解算（32 通道 + 9 格咖啡盒 + 几何校验）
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
      const hasOverride = Object.values(lov).some(v => Math.abs(v) > 1e-7) || Object.values(cov).some(v => Math.abs(v) > 1e-7);
      out[key] = {
        layer: l, lane: c, hasOverride,
        pose_in_shelf_base: { xyz_m: [+x.toFixed(6), +y.toFixed(6), +z.toFixed(6)], rpy_deg: [0,0,0] }
      };
    }
  }
  return out;
}

function computeBoxSlots(cfg) {
  const bs = cfg.box_slots;
  const cols = bs.cols_x || 3;
  const stacks = bs.max_stacks_z || 3;
  const { width_x: bw, depth_y: bd, height_z: bh } = bs.box_size_m;
  const g = bs.generator;
  const sOv = bs.slot_overrides || {};
  const colNames = {1:"左",2:"中",3:"右"};
  const stackNames = {1:"底",2:"中",3:"顶"};
  const pitchX = bw + g.gap_x_m;

  const out = {};
  for (let s = 1; s <= stacks; s++) {
    for (let c = 1; c <= cols; c++) {
      const id = (s - 1) * cols + c;
      const ov = sOv[id] || sOv[String(id)] || {};
      const x = g.center_offset_x_m + (c - (cols + 1) / 2) * pitchX + (ov.dx || 0);
      const y = g.front_inset_y_m + bd / 2 + (ov.dy || 0);
      const z = g.bottom_offset_z_m + (s - 0.5) * bh + (s - 1) * g.gap_z_m + (ov.dz || 0);
      const hasOverride = Object.values(ov).some(v => Math.abs(v) > 1e-7);
      out[id] = {
        slot_id: id, col: c, stack: s, hasOverride,
        label: `${colNames[c]||c}${stackNames[s]||s}`,
        pose_in_lane: { xyz_m: [+x.toFixed(6), +y.toFixed(6), +z.toFixed(6)], rpy_deg: [0,0,0] }
      };
    }
  }
  return out;
}

function computeWarnings(cfg, lanes) {
  const warns = [];
  const lg = cfg.shelf.lane_geometry_m;
  const bs = cfg.box_slots;
  const sz = bs.box_size_m;
  const g = bs.generator;
  const totW = 3 * sz.width_x + 2 * g.gap_x_m;
  const totH = 3 * sz.height_z + 2 * g.gap_z_m + g.bottom_offset_z_m;
  const totD = g.front_inset_y_m + sz.depth_y;
  if (totW > lg.width_x + 1e-6) warns.push(`3列咖啡盒总宽 (${fmtMm(totW)}mm) > 单通道净宽 (${fmtMm(lg.width_x)}mm)`);
  if (totH > lg.height_z + 1e-6) warns.push(`3叠咖啡盒总高 (${fmtMm(totH)}mm) > 单通道净高 (${fmtMm(lg.height_z)}mm)`);
  if (totD > lg.depth_y + 1e-6) warns.push(`咖啡盒退距+深度 (${fmtMm(totD)}mm) > 单通道深度 (${fmtMm(lg.depth_y)}mm)`);

  const outer = cfg.shelf.outer_size_m;
  for (const [k, v] of Object.entries(lanes)) {
    const [lx, , lz] = v.pose_in_shelf_base.xyz_m;
    if (Math.abs(lx) + lg.width_x/2 > outer.width_x/2 + 1e-4 || lz < -outer.height_z/2 - 1e-4 || lz + lg.height_z > outer.height_z/2 + 1e-4) {
      warns.push(`通道 ${k} 超出货架外框参考尺寸（请调整货架外框或通道间距）`);
      break;
    }
  }
  return warns;
}

// ============================================================================
// 表单绑定与同步
// ============================================================================
function populateInputs() {
  const sh = layout.shelf;
  const ll = sh.lane_layout;
  const uc = ll.uniform_center;
  const tp = ll.two_point_anchors;
  const bs = layout.box_slots;

  $("in-tag-family").value = layout.apriltags.default_family || "tag36h11";
  $("in-tag-default-size").value = mm(layout.apriltags.default_size_m || 0.05);
  $("in-fusion-strategy").value = (layout.apriltags.fusion && layout.apriltags.fusion.strategy) || "multi_tag_pnp";

  $("in-outer-w").value = mm(sh.outer_size_m.width_x);
  $("in-outer-d").value = mm(sh.outer_size_m.depth_y);
  $("in-outer-h").value = mm(sh.outer_size_m.height_z);
  $("in-lane-w").value = mm(sh.lane_geometry_m.width_x);
  $("in-lane-d").value = mm(sh.lane_geometry_m.depth_y);
  $("in-lane-h").value = mm(sh.lane_geometry_m.height_z);

  document.querySelectorAll("[data-lmode]").forEach(b => {
    b.classList.toggle("active", b.dataset.lmode === ll.mode);
  });
  $("pane-uniform").classList.toggle("hidden", ll.mode !== "uniform_center");
  $("pane-anchors").classList.toggle("hidden", ll.mode !== "two_point_anchors");

  $("in-pitch-x").value = mm(uc.pitch_x_m);
  $("in-pitch-z").value = mm(uc.pitch_z_m);
  $("in-front-y").value = mm(uc.front_y_m);
  $("in-coff-x").value = mm(uc.center_offset_m[0]);
  $("in-coff-y").value = mm(uc.center_offset_m[1]);
  $("in-coff-z").value = mm(uc.center_offset_m[2]);

  $("in-p0-x").value = mm(tp.first_lane_L1_C1_xyz_m[0]);
  $("in-p0-y").value = mm(tp.first_lane_L1_C1_xyz_m[1]);
  $("in-p0-z").value = mm(tp.first_lane_L1_C1_xyz_m[2]);
  $("in-p1-x").value = mm(tp.last_lane_L4_C8_xyz_m[0]);
  $("in-p1-y").value = mm(tp.last_lane_L4_C8_xyz_m[1]);
  $("in-p1-z").value = mm(tp.last_lane_L4_C8_xyz_m[2]);

  $("in-box-w").value = mm(bs.box_size_m.width_x);
  $("in-box-d").value = mm(bs.box_size_m.depth_y);
  $("in-box-h").value = mm(bs.box_size_m.height_z);
  $("in-gap-x").value = mm(bs.generator.gap_x_m);
  $("in-gap-z").value = mm(bs.generator.gap_z_m);
  $("in-inset-y").value = mm(bs.generator.front_inset_y_m);
  $("in-bot-z").value = mm(bs.generator.bottom_offset_z_m);
  $("in-cx-off").value = mm(bs.generator.center_offset_x_m);

  syncOverrideInputs();
}

function syncOverrideInputs() {
  const lKey = `L${selLayer}`;
  const cKey = `L${selLayer}_C${selLane}`;
  $("ov-lane-key").textContent = cKey;
  $("ov-layer-label").textContent = lKey;
  $("ov-lane-label").textContent = cKey;
  const lov = (layout.shelf.lane_layout.layer_overrides || {})[lKey] || {};
  const cov = (layout.shelf.lane_layout.lane_overrides || {})[cKey] || {};
  $("in-lov-x").value = mm(lov.dx || 0);
  $("in-lov-y").value = mm(lov.dy || 0);
  $("in-lov-z").value = mm(lov.dz || 0);
  $("in-cov-x").value = mm(cov.dx || 0);
  $("in-cov-y").value = mm(cov.dy || 0);
  $("in-cov-z").value = mm(cov.dz || 0);

  $("ov-slot-id").textContent = selSlot;
  const sov = (layout.box_slots.slot_overrides || {})[selSlot] || (layout.box_slots.slot_overrides || {})[String(selSlot)] || {};
  $("in-sov-x").value = mm(sov.dx || 0);
  $("in-sov-y").value = mm(sov.dy || 0);
  $("in-sov-z").value = mm(sov.dz || 0);
}

function renderTagList() {
  const items = layout.apriltags.items || [];
  $("tag-count").textContent = items.length;
  const container = $("tag-list");
  if (items.length === 0) {
    container.innerHTML = `<div class="hint" style="padding:10px; text-align:center; border:1px dashed var(--border); border-radius:8px;">
      尚未初始化任何 AprilTag，货架上当前不绘制 Tag。<br/>点击上方 <b>「+ 添加 AprilTag」</b> 输入相对位置后即可标注。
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
          <span class="mono" style="font-weight:700; color:var(--tag);">Tag #${it.id} · ${it.label} (${fmtMm(it.size_m)}mm)</span>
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
      if (selTagId === id) selTagId = null;
      setDirty(true);
      renderAll();
      showToast(`已从草稿移除 Tag #${id}（点击“确认并写入文件”生效）`);
    });
  });
}

// ============================================================================
// 真实比例 SVG 绘制：货架正面视图 + 单通道正面放大 + 单通道侧面深度
// ============================================================================
function renderShelfSVG(lanes, slots) {
  const svg = $("svg-shelf");
  const sh = layout.shelf;
  const ow = sh.outer_size_m.width_x;
  const oh = sh.outer_size_m.height_z;
  const lg = sh.lane_geometry_m;
  const bsz = layout.box_slots.box_size_m;
  const tags = layout.apriltags.items || [];
  const showBoxes = $("chk-boxes").checked;
  const showDims = $("chk-dims").checked;
  const showGrid = $("chk-grid").checked;

  // 计算视图包围盒（含货架外框与所有已标注 Tag）
  let minX = -ow/2, maxX = ow/2, minZ = -oh/2, maxZ = oh/2;
  tags.forEach(t => {
    const [tx, , tz] = t.tag_in_shelf_base.xyz_m;
    const hs = t.size_m / 2;
    minX = Math.min(minX, tx - hs); maxX = Math.max(maxX, tx + hs);
    minZ = Math.min(minZ, tz - hs); maxZ = Math.max(maxZ, tz + hs);
  });
  const padX = Math.max(0.14, (maxX - minX) * 0.14);
  const padZ = Math.max(0.14, (maxZ - minZ) * 0.14);
  // SVG Y 轴向下，我们映射 svgX = x_m * 1000, svgY = -z_m * 1000
  const vx = (minX - padX) * 1000;
  const vy = -(maxZ + padZ) * 1000;
  const vw = (maxX - minX + 2 * padX) * 1000;
  const vh = (maxZ - minZ + 2 * padZ) * 1000;
  svg.setAttribute("viewBox", `${vx} ${vy} ${vw} ${vh}`);

  const parts = [];
  // 网格（每 100mm 一条淡线）
  if (showGrid) {
    const gx0 = Math.floor((minX - padX) * 10) * 100;
    const gx1 = Math.ceil((maxX + padX) * 10) * 100;
    const gz0 = Math.floor((minZ - padZ) * 10) * 100;
    const gz1 = Math.ceil((maxZ + padZ) * 10) * 100;
    parts.push(`<g stroke="#1e293b" stroke-width="1">`);
    for (let x = gx0; x <= gx1; x += 100) {
      parts.push(`<line x1="${x}" y1="${-gz1}" x2="${x}" y2="${-gz0}" />`);
    }
    for (let z = gz0; z <= gz1; z += 100) {
      parts.push(`<line x1="${gx0}" y1="${-z}" x2="${gx1}" y2="${-z}" />`);
    }
    parts.push(`</g>`);
  }

  // 货架参考外框
  const ox = -ow * 500, oy = -oh * 500, owMm = ow * 1000, ohMm = oh * 1000;
  parts.push(`
    <rect x="${ox}" y="${oy}" width="${owMm}" height="${ohMm}" rx="8"
      fill="#0f172a" stroke="#475569" stroke-width="3" />
  `);
  if (showDims) {
    parts.push(`
      <text x="0" y="${oy - 18}" text-anchor="middle" fill="#94a3b8" font-size="22" font-family="monospace">
        货架参考宽 ${owMm.toFixed(0)} mm × 高 ${ohMm.toFixed(0)} mm（深 ${(sh.outer_size_m.depth_y*1000).toFixed(0)} mm）
      </text>
    `);
  }

  // 绘制 32 个通道及内部 9 格咖啡盒
  const lwMm = lg.width_x * 1000;
  const lhMm = lg.height_z * 1000;
  const bwMm = bsz.width_x * 1000;
  const bhMm = bsz.height_z * 1000;

  for (const [key, linfo] of Object.entries(lanes)) {
    const [lx, , lz] = linfo.pose_in_shelf_base.xyz_m;
    const cx = lx * 1000;
    const botY = -lz * 1000; // 底板中心
    const rx = cx - lwMm / 2;
    const ry = botY - lhMm;
    const isSel = linfo.layer === selLayer && linfo.lane === selLane;
    const stroke = isSel ? "#38bdf8" : (linfo.hasOverride ? "#fbbf24" : "#334155");
    const sw = isSel ? 3.5 : (linfo.hasOverride ? 2.5 : 1.5);
    const fill = isSel ? "rgba(56,189,248,0.14)" : "#131e33";

    parts.push(`<g class="svg-lane" data-l="${linfo.layer}" data-c="${linfo.lane}" style="cursor:pointer;">`);
    parts.push(`<rect x="${rx}" y="${ry}" width="${lwMm}" height="${lhMm}" rx="3" fill="${fill}" stroke="${stroke}" stroke-width="${sw}" />`);

    if (showBoxes) {
      for (const sinfo of Object.values(slots)) {
        const [bx, , bz] = sinfo.pose_in_lane.xyz_m;
        const bCx = cx + bx * 1000;
        const bCy = botY - bz * 1000;
        const isSelBox = isSel && sinfo.slot_id === selSlot;
        parts.push(`
          <rect x="${bCx - bwMm/2}" y="${bCy - bhMm/2}" width="${bwMm}" height="${bhMm}" rx="1.5"
            fill="${isSelBox ? "rgba(167,139,250,0.55)" : "rgba(129,140,248,0.22)"}"
            stroke="${isSelBox ? "#e9d5ff" : "#6366f1"}" stroke-width="${isSelBox ? 2.2 : 1}" />
        `);
      }
    }
    // 通道底板原点小点 & 标签
    parts.push(`<circle cx="${cx}" cy="${botY}" r="${isSel ? 4.5 : 2.5}" fill="${isSel ? "#38bdf8" : "#64748b"}" />`);
    parts.push(`
      <text x="${cx}" y="${ry + 18}" text-anchor="middle" fill="${isSel ? "#38bdf8" : "#94a3b8"}"
        font-size="16" font-weight="${isSel ? 700 : 500}" font-family="monospace">${key}</text>
    `);
    parts.push(`</g>`);
  }

  // 选中通道到 shelf_base 中心的标尺线
  const selLaneObj = lanes[`L${selLayer}_C${selLane}`];
  if (showDims && selLaneObj) {
    const [lx, , lz] = selLaneObj.pose_in_shelf_base.xyz_m;
    const tx = lx * 1000, ty = -lz * 1000;
    parts.push(`
      <g pointer-events="none">
        <line x1="0" y1="0" x2="${tx}" y2="${ty}" stroke="#38bdf8" stroke-width="1.8" stroke-dasharray="6,4" />
        <rect x="${tx/2 - 68}" y="${ty/2 - 14}" width="136" height="24" rx="4" fill="#0b1222" stroke="#38bdf8" stroke-width="1.2" />
        <text x="${tx/2}" y="${ty/2 + 3}" text-anchor="middle" fill="#7dd3fc" font-size="14" font-family="monospace">
          ΔX=${tx.toFixed(0)} ΔZ=${(lz*1000).toFixed(0)}mm
        </text>
      </g>
    `);
  }

  // 绘制 shelf_base 原点坐标系（货架中心）
  parts.push(`
    <g pointer-events="none">
      <line x1="0" y1="0" x2="72" y2="0" stroke="#f87171" stroke-width="3.5" />
      <polygon points="72,0 60,-6 60,6" fill="#f87171" />
      <text x="78" y="6" fill="#f87171" font-size="18" font-weight="700" font-family="monospace">+X</text>
      <line x1="0" y1="0" x2="0" y2="-72" stroke="#60a5fa" stroke-width="3.5" />
      <polygon points="0,-72 -6,-60 6,-60" fill="#60a5fa" />
      <text x="-8" y="-80" fill="#60a5fa" font-size="18" font-weight="700" font-family="monospace">+Z</text>
      <circle cx="0" cy="0" r="8" fill="#0f172a" stroke="#34d399" stroke-width="3" />
      <line x1="-5" y1="-5" x2="5" y2="5" stroke="#34d399" stroke-width="2" />
      <line x1="5" y1="-5" x2="-5" y2="5" stroke="#34d399" stroke-width="2" />
      <text x="-12" y="24" text-anchor="end" fill="#34d399" font-size="16" font-weight="700" font-family="monospace">shelf_base (0,0,0) +Y⊗</text>
    </g>
  `);

  // 绘制 AprilTag（仅当已添加初始化时才画！）
  if (tags.length === 0) {
    parts.push(`
      <g pointer-events="none">
        <rect x="${ox + 16}" y="${oy + 14}" width="370" height="30" rx="6" fill="rgba(15,23,42,0.88)" stroke="#f59e0b" stroke-dasharray="5,4" stroke-width="1.5" />
        <text x="${ox + 28}" y="${oy + 34}" fill="#fbbf24" font-size="16" font-family="sans-serif">
          尚未标注 AprilTag：点击右上角「+ 添加 AprilTag」
        </text>
      </g>
    `);
  } else {
    tags.forEach(t => {
      const [tx, ty_m, tz] = t.tag_in_shelf_base.xyz_m;
      const sx = tx * 1000;
      const sy = -tz * 1000;
      const szMm = t.size_m * 1000;
      const hs = szMm / 2;
      const isSel = t.id === selTagId;
      // 计算 Tag 在货架正面(X-Z)上的面内旋转角（检查 Tag 的 X 轴投影）
      const R = rpyDegToMat(t.tag_in_shelf_base.rpy_deg);
      const rotDeg = -Math.atan2(R[2][0], R[0][0]) * 180 / Math.PI;

      if (showDims && isSel) {
        parts.push(`
          <line x1="${sx}" y1="${sy}" x2="0" y2="0" stroke="#f59e0b" stroke-width="2" stroke-dasharray="6,4" pointer-events="none" />
        `);
      }

      // 逼真的 6x6 黑框 AprilTag 图案（按真实尺寸 szMm 绘制）
      const cell = szMm / 6;
      // 基于 id 生成确定性内部黑白格子
      let bits = "";
      for (let r = 1; r <= 4; r++) {
        for (let c = 1; c <= 4; c++) {
          const hash = ((t.id + 1) * 31 + r * 17 + c * 13) % 3;
          if (hash !== 0) {
            bits += `<rect x="${-hs + c*cell}" y="${-hs + r*cell}" width="${cell}" height="${cell}" fill="#f8fafc" />`;
          }
        }
      }
      parts.push(`
        <g class="svg-tag" data-tid="${t.id}" transform="translate(${sx}, ${sy})" style="cursor:pointer;">
          <g transform="rotate(${rotDeg.toFixed(2)})">
            <rect x="${-hs - 3}" y="${-hs - 3}" width="${szMm + 6}" height="${szMm + 6}" rx="2"
              fill="#ffffff" stroke="${isSel ? "#fbbf24" : "#f59e0b"}" stroke-width="${isSel ? 4 : 2.2}" />
            <rect x="${-hs}" y="${-hs}" width="${szMm}" height="${szMm}" fill="#0f172a" />
            ${bits}
            <!-- Tag 局部 +X(右红) +Y(上绿) 轴 -->
            <line x1="0" y1="0" x2="${hs * 0.9}" y2="0" stroke="#ef4444" stroke-width="2" />
            <line x1="0" y1="0" x2="0" y2="${-hs * 0.9}" stroke="#22c55e" stroke-width="2" />
          </g>
          <rect x="${-44}" y="${-hs - 28}" width="88" height="22" rx="4" fill="#78350f" stroke="#fbbf24" stroke-width="1.2" />
          <text x="0" y="${-hs - 12}" text-anchor="middle" fill="#fef3c7" font-size="14" font-weight="700" font-family="monospace">
            Tag #${t.id}
          </text>
        </g>
      `);
    });
  }

  svg.innerHTML = parts.join("");

  svg.querySelectorAll(".svg-lane").forEach(el => {
    el.addEventListener("click", () => {
      selLayer = Number(el.dataset.l);
      selLane = Number(el.dataset.c);
      syncOverrideInputs();
      renderAll();
    });
  });
  svg.querySelectorAll(".svg-tag").forEach(el => {
    el.addEventListener("click", (e) => {
      e.stopPropagation();
      selTagId = Number(el.dataset.tid);
      renderAll();
    });
  });
}

function renderLaneZoomSVGs(lanes, slots) {
  const lg = layout.shelf.lane_geometry_m;
  const bsz = layout.box_slots.box_size_m;
  const lw = lg.width_x * 1000;
  const ld = lg.depth_y * 1000;
  const lh = lg.height_z * 1000;
  const bw = bsz.width_x * 1000;
  const bd = bsz.depth_y * 1000;
  const bh = bsz.height_z * 1000;

  // 1. 正面放大 (X-Z)
  const fsvg = $("svg-lane-front");
  const padX = Math.max(26, lw * 0.35);
  const padZ = Math.max(28, lh * 0.16);
  fsvg.setAttribute("viewBox", `${-lw/2 - padX} ${-lh - padZ} ${lw + 2*padX} ${lh + 2*padZ}`);
  const fp = [];
  fp.push(`<rect x="${-lw/2}" y="${-lh}" width="${lw}" height="${lh}" rx="3" fill="#0f172a" stroke="#475569" stroke-width="2" />`);
  for (const sinfo of Object.values(slots)) {
    const [bx, , bz] = sinfo.pose_in_lane.xyz_m;
    const cx = bx * 1000, cy = -bz * 1000;
    const isSel = sinfo.slot_id === selSlot;
    fp.push(`
      <g class="svg-slot" data-sid="${sinfo.slot_id}" style="cursor:pointer;">
        <rect x="${cx - bw/2}" y="${cy - bh/2}" width="${bw}" height="${bh}" rx="2"
          fill="${isSel ? "rgba(56,189,248,0.28)" : "rgba(129,140,248,0.18)"}"
          stroke="${isSel ? "#38bdf8" : (sinfo.hasOverride ? "#fbbf24" : "#818cf8")}"
          stroke-width="${isSel ? 2.5 : 1.4}" />
        <line x1="${cx - 4}" y1="${cy}" x2="${cx + 4}" y2="${cy}" stroke="#e2e8f0" stroke-width="1" />
        <line x1="${cx}" y1="${cy - 4}" x2="${cx}" y2="${cy + 4}" stroke="#e2e8f0" stroke-width="1" />
        <text x="${cx}" y="${cy - bh/2 + 12}" text-anchor="middle" fill="${isSel ? "#7dd3fc" : "#cbd5e1"}" font-size="11" font-weight="700" font-family="monospace">#${sinfo.slot_id}</text>
        <text x="${cx}" y="${cy + bh/2 - 5}" text-anchor="middle" fill="#94a3b8" font-size="9" font-family="monospace">${sinfo.label}</text>
      </g>
    `);
  }
  // 选中盒心到通道原点 (0,0) 的虚线与读数
  const selS = slots[selSlot];
  if (selS) {
    const [bx, , bz] = selS.pose_in_lane.xyz_m;
    fp.push(`
      <line x1="0" y1="0" x2="${bx*1000}" y2="${-bz*1000}" stroke="#34d399" stroke-width="1.4" stroke-dasharray="4,3" pointer-events="none" />
      <text x="0" y="${-lh - 8}" text-anchor="middle" fill="#34d399" font-size="11" font-family="monospace">
        #${selSlot} 盒心相对通道: X=${fmtMm(bx)} Z=${fmtMm(bz)} mm
      </text>
    `);
  }
  // 通道原点
  fp.push(`
    <line x1="0" y1="0" x2="26" y2="0" stroke="#f87171" stroke-width="2.2" />
    <line x1="0" y1="0" x2="0" y2="-26" stroke="#60a5fa" stroke-width="2.2" />
    <circle cx="0" cy="0" r="3.5" fill="#38bdf8" />
    <text x="0" y="15" text-anchor="middle" fill="#38bdf8" font-size="10.5" font-family="monospace">lane_origin (0,0,0)</text>
  `);
  fsvg.innerHTML = fp.join("");
  fsvg.querySelectorAll(".svg-slot").forEach(el => {
    el.addEventListener("click", () => {
      selSlot = Number(el.dataset.sid);
      syncOverrideInputs();
      renderAll();
    });
  });

  // 2. 侧面深度视图 (Y 进深向右, Z 向上)
  const ssvg = $("svg-lane-side");
  const spX = Math.max(30, ld * 0.2);
  const spZ = Math.max(28, lh * 0.16);
  ssvg.setAttribute("viewBox", `${-spX} ${-lh - spZ} ${ld + 2*spX} ${lh + 2*spZ}`);
  const sp = [];
  sp.push(`<rect x="0" y="${-lh}" width="${ld}" height="${lh}" rx="3" fill="#0f172a" stroke="#475569" stroke-width="2" />`);
  sp.push(`<line x1="0" y1="${-lh - 10}" x2="0" y2="12" stroke="#38bdf8" stroke-width="1.5" stroke-dasharray="4,3" />`);
  sp.push(`<text x="4" y="${-lh - 8}" fill="#38bdf8" font-size="10.5" font-family="monospace">货架前缘 Y=0</text>`);
  // 画同一列 3 叠盒子侧面
  const activeCol = selS ? selS.col : 2;
  for (const sinfo of Object.values(slots).filter(s => s.col === activeCol)) {
    const [, by, bz] = sinfo.pose_in_lane.xyz_m;
    const cy = by * 1000, cz = -bz * 1000;
    const isSel = sinfo.slot_id === selSlot;
    sp.push(`
      <rect x="${cy - bd/2}" y="${cz - bh/2}" width="${bd}" height="${bh}" rx="2"
        fill="${isSel ? "rgba(56,189,248,0.28)" : "rgba(129,140,248,0.18)"}"
        stroke="${isSel ? "#38bdf8" : "#818cf8"}" stroke-width="${isSel ? 2.2 : 1.2}" />
      <circle cx="${cy}" cy="${cz}" r="3" fill="#e2e8f0" />
      <text x="${cy}" y="${cz + 4}" text-anchor="middle" fill="#e2e8f0" font-size="10" font-family="monospace">#${sinfo.slot_id} Y=${cy.toFixed(0)}</text>
    `);
  }
  sp.push(`
    <line x1="0" y1="0" x2="32" y2="0" stroke="#34d399" stroke-width="2.2" />
    <text x="36" y="4" fill="#34d399" font-size="10.5" font-family="monospace">+Y(进槽深 ${ld.toFixed(0)}mm)</text>
  `);
  ssvg.innerHTML = sp.join("");
}

function renderReadoutAndTables(lanes, slots) {
  const lKey = `L${selLayer}_C${selLane}`;
  const laneObj = lanes[lKey];
  const slotObj = slots[selSlot];
  $("zoom-lane-name").textContent = lKey;
  $("sel-summary-badge").textContent = `${lKey} / 槽位#${selSlot}`;

  const [lx, ly, lz] = laneObj.pose_in_shelf_base.xyz_m;
  const [bx, by, bz] = slotObj.pose_in_lane.xyz_m;
  const gx = lx + bx, gy = ly + by, gz = lz + bz;

  let tagHtml = `<div style="color:var(--warn);">• AprilTag：尚未标注（0 个）</div>`;
  const tags = layout.apriltags.items || [];
  if (tags.length > 0) {
    const activeTag = tags.find(t => t.id === selTagId) || tags[0];
    tagHtml = `
      <div style="color:var(--tag);">• 当前参考 Tag #${activeTag.id} (${activeTag.label})</div>
      <div>&nbsp;&nbsp;T_tag→shelf: [${activeTag.tag_to_shelf_base.xyz_m.map(fmtMm).join(", ")}] mm</div>
      <div>&nbsp;&nbsp;已标注总数: ${tags.length} 个（同框将自动融合）</div>
    `;
  }

  $("detail-readout").innerHTML = `
    ${tagHtml}
    <div style="margin-top:6px; color:var(--accent);">• 通道 ${lKey} 相对货架中心 (shelf_base):</div>
    <div>&nbsp;&nbsp;xyz = [${fmtMm(lx)}, ${fmtMm(ly)}, ${fmtMm(lz)}] mm</div>
    <div style="margin-top:6px; color:var(--box);">• 咖啡盒 #${selSlot} (${slotObj.label}) 相对通道 ${lKey}:</div>
    <div>&nbsp;&nbsp;xyz = [${fmtMm(bx)}, ${fmtMm(by)}, ${fmtMm(bz)}] mm</div>
    <div style="margin-top:6px; color:var(--ok);">• 合成：该咖啡盒中心相对货架中心 (shelf_base):</div>
    <div>&nbsp;&nbsp;xyz = [${fmtMm(gx)}, ${fmtMm(gy)}, ${fmtMm(gz)}] mm</div>
    <div style="color:var(--muted);">&nbsp;&nbsp;(= [${fmtM(gx)}, ${fmtM(gy)}, ${fmtM(gz)}] m)</div>
  `;

  $("tbl-slots").innerHTML = Object.values(slots).map(s => `
    <tr>
      <td class="mono">#${s.slot_id}</td>
      <td>${s.label}</td>
      <td class="mono">${fmtMm(s.pose_in_lane.xyz_m[0])}</td>
      <td class="mono">${fmtMm(s.pose_in_lane.xyz_m[1])}</td>
      <td class="mono">${fmtMm(s.pose_in_lane.xyz_m[2])}</td>
    </tr>
  `).join("");

  $("tbl-lanes").innerHTML = Object.entries(lanes).map(([k, v]) => `
    <tr>
      <td class="mono">${k}</td>
      <td class="mono">${fmtMm(v.pose_in_shelf_base.xyz_m[0])}</td>
      <td class="mono">${fmtMm(v.pose_in_shelf_base.xyz_m[1])}</td>
      <td class="mono">${fmtMm(v.pose_in_shelf_base.xyz_m[2])}</td>
    </tr>
  `).join("");
}

function renderAll() {
  if (!layout) return;
  const lanes = computeLanes(layout);
  const slots = computeBoxSlots(layout);
  const warns = computeWarnings(layout, lanes);

  const wb = $("warn-banner");
  if (warns.length) {
    wb.textContent = "⚠ 几何核查提示：" + warns.join(" ｜ ");
    wb.classList.add("show");
  } else {
    wb.classList.remove("show");
  }

  renderTagList();
  renderShelfSVG(lanes, slots);
  renderLaneZoomSVGs(lanes, slots);
  renderReadoutAndTables(lanes, slots);
}

// ============================================================================
// AprilTag 弹窗交互（支持双向输入 + 实时 SE(3) 互算）
// ============================================================================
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
    <div style="color:var(--ok);">★ 主维护量 tag_to_shelf_base (T_tag→shelf):</div>
    <div>&nbsp;&nbsp;xyz = [${tagToShelf.xyz_m.map(fmtMm).join(", ")}] mm  |  rpy = [${tagToShelf.rpy_deg.join(", ")}]°</div>
    <div style="color:var(--accent); margin-top:4px;">• 货架上标注位置 tag_in_shelf_base (T_shelf→tag):</div>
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
  // Sidebar tabs
  document.querySelectorAll(".tab").forEach(t => {
    t.addEventListener("click", () => {
      document.querySelectorAll(".tab").forEach(x => x.classList.toggle("active", x === t));
      ["tags","shelf","boxes","summary"].forEach(name => {
        $(`tab-${name}`).classList.toggle("hidden", name !== t.dataset.tab);
      });
    });
  });

  // Checkboxes
  ["chk-boxes","chk-dims","chk-grid"].forEach(id => $(id).addEventListener("change", renderAll));

  // Lane generation mode switch
  document.querySelectorAll("[data-lmode]").forEach(b => {
    b.addEventListener("click", () => {
      layout.shelf.lane_layout.mode = b.dataset.lmode;
      populateInputs();
      setDirty(true);
      renderAll();
    });
  });

  // Live numeric bindings
  const bindNum = (id, setter) => {
    $(id).addEventListener("input", () => {
      const v = Number($(id).value);
      if (Number.isNaN(v)) return;
      setter(v);
      setDirty(true);
      renderAll();
    });
  };

  $("in-tag-family").addEventListener("change", () => { layout.apriltags.default_family = $("in-tag-family").value; setDirty(true); });
  bindNum("in-tag-default-size", v => { layout.apriltags.default_size_m = toM(v); });
  $("in-fusion-strategy").addEventListener("change", () => { layout.apriltags.fusion.strategy = $("in-fusion-strategy").value; setDirty(true); });

  bindNum("in-outer-w", v => { layout.shelf.outer_size_m.width_x = Math.max(0.1, toM(v)); });
  bindNum("in-outer-d", v => { layout.shelf.outer_size_m.depth_y = Math.max(0.05, toM(v)); });
  bindNum("in-outer-h", v => { layout.shelf.outer_size_m.height_z = Math.max(0.1, toM(v)); });
  bindNum("in-lane-w", v => { layout.shelf.lane_geometry_m.width_x = Math.max(0.02, toM(v)); });
  bindNum("in-lane-d", v => { layout.shelf.lane_geometry_m.depth_y = Math.max(0.02, toM(v)); });
  bindNum("in-lane-h", v => { layout.shelf.lane_geometry_m.height_z = Math.max(0.02, toM(v)); });

  bindNum("in-pitch-x", v => { layout.shelf.lane_layout.uniform_center.pitch_x_m = toM(v); });
  bindNum("in-pitch-z", v => { layout.shelf.lane_layout.uniform_center.pitch_z_m = toM(v); });
  bindNum("in-front-y", v => { layout.shelf.lane_layout.uniform_center.front_y_m = toM(v); });
  bindNum("in-coff-x", v => { layout.shelf.lane_layout.uniform_center.center_offset_m[0] = toM(v); });
  bindNum("in-coff-y", v => { layout.shelf.lane_layout.uniform_center.center_offset_m[1] = toM(v); });
  bindNum("in-coff-z", v => { layout.shelf.lane_layout.uniform_center.center_offset_m[2] = toM(v); });

  bindNum("in-p0-x", v => { layout.shelf.lane_layout.two_point_anchors.first_lane_L1_C1_xyz_m[0] = toM(v); });
  bindNum("in-p0-y", v => { layout.shelf.lane_layout.two_point_anchors.first_lane_L1_C1_xyz_m[1] = toM(v); });
  bindNum("in-p0-z", v => { layout.shelf.lane_layout.two_point_anchors.first_lane_L1_C1_xyz_m[2] = toM(v); });
  bindNum("in-p1-x", v => { layout.shelf.lane_layout.two_point_anchors.last_lane_L4_C8_xyz_m[0] = toM(v); });
  bindNum("in-p1-y", v => { layout.shelf.lane_layout.two_point_anchors.last_lane_L4_C8_xyz_m[1] = toM(v); });
  bindNum("in-p1-z", v => { layout.shelf.lane_layout.two_point_anchors.last_lane_L4_C8_xyz_m[2] = toM(v); });

  $("btn-center-z").addEventListener("click", () => {
    layout.shelf.lane_layout.uniform_center.center_offset_m[2] = +(-layout.shelf.lane_geometry_m.height_z / 2).toFixed(6);
    populateInputs(); setDirty(true); renderAll();
  });
  $("btn-sync-anchors").addEventListener("click", () => {
    const cur = computeLanes(layout);
    layout.shelf.lane_layout.two_point_anchors.first_lane_L1_C1_xyz_m = [...cur["L1_C1"].pose_in_shelf_base.xyz_m];
    layout.shelf.lane_layout.two_point_anchors.last_lane_L4_C8_xyz_m = [...cur["L4_C8"].pose_in_shelf_base.xyz_m];
    populateInputs(); setDirty(true); renderAll();
    showToast("已将当前 L1_C1 与 L4_C8 坐标同步至首尾锚点");
  });

  // Overrides
  const setLayerOv = (axis, v) => {
    const key = `L${selLayer}`;
    const map = layout.shelf.lane_layout.layer_overrides;
    map[key] = map[key] || {};
    map[key][axis] = toM(v);
  };
  const setLaneOv = (axis, v) => {
    const key = `L${selLayer}_C${selLane}`;
    const map = layout.shelf.lane_layout.lane_overrides;
    map[key] = map[key] || {};
    map[key][axis] = toM(v);
  };
  const setSlotOv = (axis, v) => {
    const map = layout.box_slots.slot_overrides;
    map[selSlot] = map[selSlot] || {};
    map[selSlot][axis] = toM(v);
  };
  bindNum("in-lov-x", v => setLayerOv("dx", v));
  bindNum("in-lov-y", v => setLayerOv("dy", v));
  bindNum("in-lov-z", v => setLayerOv("dz", v));
  bindNum("in-cov-x", v => setLaneOv("dx", v));
  bindNum("in-cov-y", v => setLaneOv("dy", v));
  bindNum("in-cov-z", v => setLaneOv("dz", v));
  $("btn-clear-lane-ov").addEventListener("click", () => {
    delete layout.shelf.lane_layout.layer_overrides[`L${selLayer}`];
    delete layout.shelf.lane_layout.lane_overrides[`L${selLayer}_C${selLane}`];
    syncOverrideInputs(); setDirty(true); renderAll();
  });

  bindNum("in-box-w", v => { layout.box_slots.box_size_m.width_x = Math.max(0.005, toM(v)); });
  bindNum("in-box-d", v => { layout.box_slots.box_size_m.depth_y = Math.max(0.005, toM(v)); });
  bindNum("in-box-h", v => { layout.box_slots.box_size_m.height_z = Math.max(0.005, toM(v)); });
  bindNum("in-gap-x", v => { layout.box_slots.generator.gap_x_m = toM(v); });
  bindNum("in-gap-z", v => { layout.box_slots.generator.gap_z_m = toM(v); });
  bindNum("in-inset-y", v => { layout.box_slots.generator.front_inset_y_m = toM(v); });
  bindNum("in-bot-z", v => { layout.box_slots.generator.bottom_offset_z_m = toM(v); });
  bindNum("in-cx-off", v => { layout.box_slots.generator.center_offset_x_m = toM(v); });
  bindNum("in-sov-x", v => setSlotOv("dx", v));
  bindNum("in-sov-y", v => setSlotOv("dy", v));
  bindNum("in-sov-z", v => setSlotOv("dz", v));
  $("btn-clear-slot-ov").addEventListener("click", () => {
    delete layout.box_slots.slot_overrides[selSlot];
    delete layout.box_slots.slot_overrides[String(selSlot)];
    syncOverrideInputs(); setDirty(true); renderAll();
  });

  // AprilTag modal events
  $("btn-add-tag").addEventListener("click", () => openTagModal(null));
  $("btn-add-tag-top").addEventListener("click", () => openTagModal(null));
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
    showToast(`已将 Tag #${id} 标注到货架（尚未写盘，全部标完请点击“确认并写入文件”）`);
  });

  // Reload & Save Confirmation Gate
  $("btn-reload").addEventListener("click", async () => {
    if (isDirty && !confirm("放弃当前未保存修改，重新读取磁盘文件？")) return;
    await loadFromServer();
    showToast("已重新读取磁盘上的配置文件");
  });

  $("btn-save").addEventListener("click", async () => {
    try {
      const resp = await fetch("/api/preview", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(layout),
      });
      const res = await resp.json();
      if (!resp.ok) throw new Error(res.error || "预览生成失败");
      $("ms-summary").innerHTML =
        `目标文件：<code class="mono">${targetFilePath}</code><br/>` +
        `包含：<b>${res.layout.apriltags.items.length} 个 AprilTag</b> · ` +
        `<b>${Object.keys(res.layout.resolved.lanes).length} 个通道</b>（模式：<code>${res.layout.shelf.lane_layout.mode}</code>） · ` +
        `<b>${Object.keys(res.layout.resolved.box_slots).length} 个固定咖啡盒槽位</b>`;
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
  layout = res.layout;
  targetFilePath = res.file_path;
  $("hdr-filepath").textContent = targetFilePath;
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
        description="EX001 咖啡架相对位姿（AprilTag / 4×8通道 / 9格咖啡盒）可视化标注工具"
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
          f"{len(initial['resolved']['lanes'])} 个通道 | {len(initial['resolved']['box_slots'])} 个咖啡盒槽位")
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
