#!/usr/bin/env python3
"""EX001 末端 TCP 笛卡尔键盘遥操与模块联调工具（keyboard_tcp_teleop）。

用途：
1. 直接调用 grasp_box_executor.EndEffectorController，验证坐标换算、TCP 偏置、
   模式守护、安全围栏与不同执行后端是否工作正常；
2. 作为日常实验室键盘遥操工具，支持：
   - 显式展示与调节单次按键位移幅度（cm）/ 旋转幅度（°）与运动速度（cm/s、°/s）
   - 键盘增量点动 TCP 平移（W/S/A/D/R/F）与旋转（I/K/J/L/U/O）
   - 一键切换参考系（Tab：base_link 机身系 ↔ tcp 指尖自身系）
   - 切换左右臂（1 / 2）、夹爪开合（Z / X）、升降腰上下（T / G）
   - 按 M 键直接输入目标 TCP 绝对三维位姿 (x y z roll_deg pitch_deg yaw_deg)
   - Space 立即冻结当前位姿，Esc / Ctrl+C 安全退出。

典型用法（在 seu-development-dev-1 容器内执行）：
  # 1. 先离线演练（零真机运动，可在 RViz2 订阅 /grasp_box/executor/debug_markers 观察坐标轴）
  ros2 run grasp_box_executor keyboard_tcp_teleop --backend dry_run --check-moveit

  # 2. 真机 Mode 1 MoveIt 碰撞检测 + 独立单臂关节流式执行（首次真机测试最推荐）
  ros2 run grasp_box_executor keyboard_tcp_teleop --backend moveit_joint_stream --arm left \
      --pos-step-cm 1.0 --linear-speed 0.02

  # 3. 真机 Mode 0 实时笛卡尔遥操（已严格对齐 left/right_arm_neutral 坐标系 + 3cm 跳变硬熔断）
  ros2 run grasp_box_executor keyboard_tcp_teleop --backend cartesian_realtime --arm left \
      --pos-step-cm 1.0 --linear-speed 0.02
"""

from __future__ import annotations

import argparse
import math
import select
import sys
import termios
import tty
from typing import List, Optional, Tuple

from grasp_box_executor.arm_controller import EndEffectorController, VALID_BACKENDS
from grasp_box_executor.tcp_kinematics import Pose3D


# 步长档位表：(平移步长[m], 旋转步长[deg])，默认档位 1：按一次移动 1.0 cm / 旋转 3.0°
STEP_GEARS: List[Tuple[float, float]] = [
    (0.005, 1.0),   # 档位 0：精调 0.5 cm (5 mm) / 1.0°
    (0.010, 3.0),   # 档位 1（默认）：1.0 cm (10 mm) / 3.0°
    (0.020, 5.0),   # 档位 2：2.0 cm (20 mm) / 5.0°
    (0.040, 10.0),  # 档位 3：4.0 cm (40 mm) / 10.0°
]

# 速度档位表：(线速度[m/s], 角速度[deg/s], MoveIt 速度/加速度比例)
SPEED_GEARS: List[Tuple[float, float, float]] = [
    (0.01, 5.0, 0.04),    # 极慢精调：1.0 cm/s |  5.0°/s | MoveIt 4%
    (0.02, 10.0, 0.06),   # 慢速调试：2.0 cm/s | 10.0°/s | MoveIt 6%
    (0.03, 15.0, 0.08),   # 默认慢速：3.0 cm/s | 15.0°/s | MoveIt 8%
    (0.05, 22.0, 0.12),   # 中速调试：5.0 cm/s | 22.0°/s | MoveIt 12%
    (0.08, 30.0, 0.18),   # 常规遥操：8.0 cm/s | 30.0°/s | MoveIt 18%
]

GRIPPER_STEP_RAD = 0.15
LIFT_STEP_M = 0.02


def _format_help_banner(pos_step_m: float, rot_step_deg: float, ctrl: EndEffectorController) -> str:
    """生成包含当前精确单次按键位移（cm）与生效速度的交互帮助面板。"""
    cm = pos_step_m * 100.0
    mm = pos_step_m * 1000.0
    speed_str = ctrl.format_speed_summary()
    return (
        "\n==================== EX001 末端 TCP 键盘遥操与调试工具 ====================\n"
        f"【单次按键幅度】按一次 W/S/A/D/R/F = 平移 {cm:.1f} cm ({mm:.1f} mm) | "
        f"按一次 I/K/J/L/U/O = 旋转 {rot_step_deg:.1f}°\n"
        f"【当前速度限制】{speed_str}\n"
        "---------------------------------------------------------------------------\n"
        f"  平移（当前参考系）:  W/S (+X/-X)   A/D (+Y/-Y)   R/F (+Z上升/-Z下降, 每次 {cm:.1f} cm)\n"
        f"  旋转（绕 TCP 指尖）: I/K (+Pitch/-Pitch)  J/L (+Yaw/-Yaw)  U/O (+Roll/-Roll, 每次 {rot_step_deg:.1f}°)\n"
        "  参考系与臂切换:      Tab (切换 base_link <-> tcp)    1 (左臂)   2 (右臂)\n"
        "  步长与速度实时调节:  [/] (减小/增大单次步长)         ,/. (降低/提高运动速度)\n"
        f"  夹爪与升降:          Z/X (夹爪闭/开 ±{GRIPPER_STEP_RAD:.2f} rad)   "
        f"T/G (升降上/下 ±{LIFT_STEP_M * 100:.1f} cm)\n"
        "  绝对位姿与诊断:      M (输入绝对 TCP 位姿)  P (打印详细状态)  H (显示帮助)\n"
        "  安全控制:            Space (软急停/冻结)    0 (退出SDK回IDLE)  Esc/Ctrl+C (退出)\n"
        "===========================================================================\n"
        "提示：每次按键只执行单步移动（执行期间自动清空键盘长按缓冲，防止连续叠加飞车）。\n"
    )


def _format_pose(label: str, pose: Optional[Pose3D]) -> str:
    if pose is None:
        return f"  {label}: <未就绪>"
    r, p, y = pose.to_rpy()
    return (
        f"  {label}: pos=({pose.x:+.4f}, {pose.y:+.4f}, {pose.z:+.4f}) m | "
        f"rpy=({math.degrees(r):+6.2f}, {math.degrees(p):+6.2f}, {math.degrees(y):+6.2f}) deg"
    )


def _print_status(
    ctrl: EndEffectorController,
    arm: str,
    frame: str,
    pos_step_m: float,
    rot_step_deg: float,
) -> None:
    """打印当前末端 TCP、法兰（base_link / neutral）、关节角、步长、速度与安全状态。"""
    tcp = ctrl.get_tcp_pose(arm)
    flange = ctrl.get_flange_pose(arm)
    neutral = ctrl.get_neutral_flange_pose(arm)
    joints = ctrl.get_joint_positions(arm)
    grip = ctrl.get_gripper_position(arm)
    lift = ctrl.get_lift_position()
    coll, cdist = ctrl.watchdog.collision_status

    print(
        f"\n[状态] backend={ctrl.backend_name} | arm={arm} | frame={frame}\n"
        f"  单次按键幅度: 平移 {pos_step_m * 100:.1f} cm ({pos_step_m * 1000:.1f} mm) | 旋转 {rot_step_deg:.1f}°\n"
        f"  当前速度限制: {ctrl.format_speed_summary()}",
        flush=True,
    )
    print(_format_pose("TCP   (base_link)", tcp))
    print(_format_pose("Link6 (base_link)", flange))
    print(_format_pose("Link6 (neutral)  ", neutral))
    if joints is not None:
        deg_str = ", ".join(f"{math.degrees(q):+6.1f}°" for q in joints)
        print(f"  关节角 j1..j6    : [{deg_str}]")
    g_str = f"{grip:.3f} rad" if grip is not None else "未知"
    l_str = f"{lift:.3f} m" if lift is not None else "未知"
    cd_str = f"{cdist:.3f} m" if cdist is not None else "未知"
    print(f"  夹爪={g_str} | 升降={l_str} | 碰撞告警={coll} (dist={cd_str})", flush=True)


def _read_key_nonblocking(fd: int, timeout_sec: float = 0.1) -> Optional[str]:
    """在 raw 模式下非阻塞读取单个按键，返回 None 表示超时无输入。"""
    rlist, _, _ = select.select([fd], [], [], timeout_sec)
    if not rlist:
        return None
    ch = sys.stdin.read(1)
    # 过滤掉方向键等多字节 ESC 序列残留，避免误触发 Esc 退出
    if ch == "\x1b":
        r2, _, _ = select.select([fd], [], [], 0.02)
        if r2:
            sys.stdin.read(2)
            return None
    return ch


def _prompt_absolute_pose(
    fd: int, old_term_settings, ctrl: EndEffectorController, arm: str
) -> None:
    """临时恢复常规终端输入模式，让用户输入目标 TCP 绝对三维位姿（base_link）。"""
    termios.tcsetattr(fd, termios.TCSADRAIN, old_term_settings)
    try:
        cur = ctrl.get_tcp_pose(arm)
        print("\n--- 手动输入目标 TCP 绝对位姿（base_link 坐标系）---")
        print(f"当前速度限制: {ctrl.format_speed_summary()}")
        print(_format_pose("当前 TCP", cur))
        print("请输入: x y z [roll_deg pitch_deg yaw_deg]（留空取消，省略姿态则保持当前姿态）：")
        raw = input("> ").strip()
        if not raw:
            print("已取消。")
            return
        parts = [float(x) for x in raw.replace(",", " ").split()]
        if len(parts) == 3:
            if cur is None:
                print("当前姿态未知，请输入完整 6 个数 (x y z roll pitch yaw)。")
                return
            r, p, y = cur.to_rpy()
            target = Pose3D.from_xyz_rpy(parts[0], parts[1], parts[2], r, p, y)
        elif len(parts) == 6:
            target = Pose3D.from_xyz_rpy(
                parts[0],
                parts[1],
                parts[2],
                math.radians(parts[3]),
                math.radians(parts[4]),
                math.radians(parts[5]),
            )
        else:
            print("格式错误：请输入 3 个数 (x y z) 或 6 个数 (x y z roll_deg pitch_deg yaw_deg)。")
            return

        if cur is not None:
            dist_cm = cur.position_distance(target) * 100.0
            print(f"[执行] 即将移动 {dist_cm:.2f} cm ({ctrl.format_speed_summary()})...", flush=True)
        res = ctrl.move_tcp_pose(arm, target)
        print(f"执行结果: success={res.success} | {res.message}", flush=True)
    except ValueError as exc:
        print(f"数值解析失败: {exc}")
    finally:
        tty.setraw(fd)


def _step_down_gear(cur_step_m: float) -> Tuple[float, float]:
    """寻找比当前步长更小的相邻档位。"""
    for ps, rs in reversed(STEP_GEARS):
        if ps < cur_step_m - 1e-6:
            return ps, rs
    return STEP_GEARS[0]


def _step_up_gear(cur_step_m: float) -> Tuple[float, float]:
    """寻找比当前步长更大的相邻档位。"""
    for ps, rs in STEP_GEARS:
        if ps > cur_step_m + 1e-6:
            return ps, rs
    return STEP_GEARS[-1]


def _speed_down_gear(cur_linear_mps: float) -> Tuple[float, float, float]:
    """寻找比当前线速度更慢的相邻速度档位。"""
    for v, w_deg, s in reversed(SPEED_GEARS):
        if v < cur_linear_mps - 1e-6:
            return v, w_deg, s
    return SPEED_GEARS[0]


def _speed_up_gear(cur_linear_mps: float) -> Tuple[float, float, float]:
    """寻找比当前线速度更快的相邻速度档位。"""
    for v, w_deg, s in SPEED_GEARS:
        if v > cur_linear_mps + 1e-6:
            return v, w_deg, s
    return SPEED_GEARS[-1]


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="EX001 末端 TCP 笛卡尔键盘遥操与 grasp_box_executor 联调工具"
    )
    parser.add_argument(
        "--backend",
        choices=VALID_BACKENDS,
        default="dry_run",
        help="执行后端：默认 dry_run（安全离线演练）；真机请选 moveit_joint_stream（推荐）或 cartesian_realtime",
    )
    parser.add_argument(
        "--arm",
        choices=("left", "right"),
        default="left",
        help="初始控制的机械臂（运行中可用 1/2 键切换），默认 left",
    )
    parser.add_argument(
        "--frame",
        choices=("base_link", "tcp"),
        default="base_link",
        help="初始参考坐标系（运行中可用 Tab 切换），默认 base_link",
    )
    parser.add_argument(
        "--gear",
        type=int,
        default=1,
        choices=range(len(STEP_GEARS)),
        help="初始步长档位（0:0.5cm/1°, 1:1.0cm/3°, 2:2.0cm/5°, 3:4.0cm/10°），默认 1 (1.0cm/3°)",
    )
    parser.add_argument(
        "--pos-step-cm",
        type=float,
        default=None,
        help="显式指定按一次 W/S/A/D/R/F 的平移步长（单位：cm，范围 [0.1, 10.0]，覆盖 --gear）",
    )
    parser.add_argument(
        "--rot-step-deg",
        type=float,
        default=None,
        help="显式指定按一次 I/K/J/L/U/O 的旋转步长（单位：度，范围 [0.5, 30.0]，覆盖 --gear）",
    )
    parser.add_argument(
        "--linear-speed",
        type=float,
        default=0.03,
        help="末端平移线速度上限（单位：m/s，默认 0.03 即 3.0 cm/s，安全范围 [0.005, 0.15]）",
    )
    parser.add_argument(
        "--angular-speed",
        type=float,
        default=15.0,
        help="末端旋转角速度上限（单位：deg/s，默认 15.0°/s，安全范围 [3.0, 45.0]）",
    )
    parser.add_argument(
        "--vel-scale",
        type=float,
        default=0.08,
        help="MoveIt 速度与加速度缩放比例（默认 0.08 即 8%%，安全范围 [0.02, 0.30]）",
    )
    parser.add_argument(
        "--recover",
        action="store_true",
        help="启动时自动调用 /application/recover_exception 与夹爪硬件重载清除 FAULT（仅急停松开时有效）",
    )
    parser.add_argument(
        "--check-moveit",
        action="store_true",
        help="在 dry_run 模式下额外在线调用 MoveIt /compute_cartesian_path 校验可达性与碰撞（不动真机）",
    )
    parser.add_argument(
        "--exit-sdk-on-quit",
        action="store_true",
        help="退出工具时自动停止 TASK_TYPE_SDK 回到 IDLE 模式",
    )
    parser.add_argument(
        "--config",
        type=str,
        default=None,
        help="自定义 executor_params.yaml 路径",
    )
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)

    ctrl = EndEffectorController(
        backend=args.backend,
        config_path=args.config,
        check_moveit_in_dry_run=args.check_moveit,
    )

    # 显式应用并安全钳位速度参数（同时作用于 Mode 0 与 Mode 1）
    ctrl.set_speed(
        linear_speed_mps=args.linear_speed,
        angular_speed_rps=math.radians(args.angular_speed),
        moveit_vel_scale=args.vel_scale,
    )

    # 计算初始单次按键步长（支持 --pos-step-cm / --rot-step-deg 显式覆盖）
    pos_step, rot_step_deg = STEP_GEARS[args.gear]
    if args.pos_step_cm is not None:
        pos_step = max(0.001, min(0.10, float(args.pos_step_cm) / 100.0))
    if args.rot_step_deg is not None:
        rot_step_deg = max(0.5, min(30.0, float(args.rot_step_deg)))

    print(
        f"正在初始化 grasp_box_executor | backend={args.backend} | "
        f"TCP偏置=({ctrl.config.tcp_offset.x}, {ctrl.config.tcp_offset.y}, {ctrl.config.tcp_offset.z}) "
        f"[来源: {ctrl.config.tcp_offset.source}]\n"
        f"已设置单次按键幅度: 平移 {pos_step * 100:.1f} cm ({pos_step * 1000:.1f} mm) / 旋转 {rot_step_deg:.1f}°\n"
        f"已设置运动速度限制: {ctrl.format_speed_summary()}",
        flush=True,
    )
    ok, msg = ctrl.prepare(recover_faults=args.recover)
    print(f"初始化结果: ok={ok} | {msg}", flush=True)
    if not ok:
        ctrl.shutdown(exit_sdk_mode=False)
        return 1

    if not sys.stdin.isatty():
        print("当前标准输入不是交互式终端（TTY），打印当前状态后安全退出。")
        print(_format_help_banner(pos_step, rot_step_deg, ctrl))
        _print_status(ctrl, args.arm, args.frame, pos_step, rot_step_deg)
        ctrl.shutdown(exit_sdk_mode=args.exit_sdk_on_quit)
        return 0

    arm = args.arm
    frame = args.frame

    print(_format_help_banner(pos_step, rot_step_deg, ctrl))
    _print_status(ctrl, arm, frame, pos_step, rot_step_deg)

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    exit_sdk = args.exit_sdk_on_quit

    try:
        tty.setraw(fd)
        while True:
            ch = _read_key_nonblocking(fd, timeout_sec=0.1)
            if ch is None:
                continue

            # Ctrl+C (\x03) 或 Esc (\x1b) 退出
            if ch in ("\x03", "\x1b"):
                break

            # 临时回到正常换行输出模式打印日志，避免 raw 模式下 \n 不回车导致阶梯错位
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
            try:
                key = ch.lower()
                rot_step = math.radians(rot_step_deg)

                if key == " ":
                    ctrl.stop()
                    print("[安全] 已触发 Space 软急停/冻结指令。", flush=True)
                elif key == "\t":
                    frame = "tcp" if frame == "base_link" else "base_link"
                    print(f"[切换] 当前参考坐标系 -> {frame}", flush=True)
                elif key == "1":
                    arm = "left"
                    print("[切换] 当前控制臂 -> left（左臂）", flush=True)
                    _print_status(ctrl, arm, frame, pos_step, rot_step_deg)
                elif key == "2":
                    arm = "right"
                    print("[切换] 当前控制臂 -> right（右臂）", flush=True)
                    _print_status(ctrl, arm, frame, pos_step, rot_step_deg)
                elif key == "[":
                    pos_step, rot_step_deg = _step_down_gear(pos_step)
                    print(
                        f"[步长] 降档 -> 按一次平移 {pos_step * 100:.1f} cm ({pos_step * 1000:.1f} mm) / "
                        f"旋转 {rot_step_deg:.1f}°",
                        flush=True,
                    )
                elif key == "]":
                    pos_step, rot_step_deg = _step_up_gear(pos_step)
                    print(
                        f"[步长] 升档 -> 按一次平移 {pos_step * 100:.1f} cm ({pos_step * 1000:.1f} mm) / "
                        f"旋转 {rot_step_deg:.1f}°",
                        flush=True,
                    )
                elif key == ",":
                    cur_v = ctrl.get_speed_info()["linear_speed_mps"]
                    v, w_deg, s = _speed_down_gear(cur_v)
                    ctrl.set_speed(linear_speed_mps=v, angular_speed_rps=math.radians(w_deg), moveit_vel_scale=s)
                    print(f"[速度] 降速 -> {ctrl.format_speed_summary()}", flush=True)
                elif key == ".":
                    cur_v = ctrl.get_speed_info()["linear_speed_mps"]
                    v, w_deg, s = _speed_up_gear(cur_v)
                    ctrl.set_speed(linear_speed_mps=v, angular_speed_rps=math.radians(w_deg), moveit_vel_scale=s)
                    print(f"[速度] 提速 -> {ctrl.format_speed_summary()}", flush=True)
                elif key == "p":
                    _print_status(ctrl, arm, frame, pos_step, rot_step_deg)
                elif key == "h":
                    print(_format_help_banner(pos_step, rot_step_deg, ctrl), flush=True)
                elif key == "0":
                    ok_s, msg_s = ctrl.mode_guard.stop_sdk_mode()
                    print(f"[模式] 退出 SDK 回 IDLE: ok={ok_s} | {msg_s}", flush=True)
                elif key == "m":
                    tty.setraw(fd)
                    _prompt_absolute_pose(fd, old_settings, ctrl, arm)
                    continue
                elif key in ("z", "x"):
                    cur_g = ctrl.get_gripper_position(arm)
                    if cur_g is None:
                        cur_g = 0.5
                    delta_g = -GRIPPER_STEP_RAD if key == "z" else GRIPPER_STEP_RAD
                    res = ctrl.set_gripper(arm, cur_g + delta_g)
                    print(f"[夹爪] {res.message}", flush=True)
                elif key in ("t", "g"):
                    cur_l = ctrl.get_lift_position()
                    if cur_l is None:
                        cur_l = 0.5
                    delta_l = LIFT_STEP_M if key == "t" else -LIFT_STEP_M
                    res = ctrl.set_lift(cur_l + delta_l)
                    print(f"[升降] {res.message}", flush=True)
                else:
                    # 6 自由度笛卡尔点动映射表: key -> (dxyz, drpy, 方向标签, 运动类型)
                    jog_map = {
                        "w": ((+pos_step, 0.0, 0.0), (0.0, 0.0, 0.0), "+X 前进", "lin"),
                        "s": ((-pos_step, 0.0, 0.0), (0.0, 0.0, 0.0), "-X 后退", "lin"),
                        "a": ((0.0, +pos_step, 0.0), (0.0, 0.0, 0.0), "+Y 左移", "lin"),
                        "d": ((0.0, -pos_step, 0.0), (0.0, 0.0, 0.0), "-Y 右移", "lin"),
                        "r": ((0.0, 0.0, +pos_step), (0.0, 0.0, 0.0), "+Z 上升", "lin"),
                        "f": ((0.0, 0.0, -pos_step), (0.0, 0.0, 0.0), "-Z 下降", "lin"),
                        "i": ((0.0, 0.0, 0.0), (0.0, +rot_step, 0.0), "+Pitch", "rot"),
                        "k": ((0.0, 0.0, 0.0), (0.0, -rot_step, 0.0), "-Pitch", "rot"),
                        "j": ((0.0, 0.0, 0.0), (0.0, 0.0, +rot_step), "+Yaw", "rot"),
                        "l": ((0.0, 0.0, 0.0), (0.0, 0.0, -rot_step), "-Yaw", "rot"),
                        "u": ((0.0, 0.0, 0.0), (+rot_step, 0.0, 0.0), "+Roll", "rot"),
                        "o": ((0.0, 0.0, 0.0), (-rot_step, 0.0, 0.0), "-Roll", "rot"),
                    }
                    if key in jog_map:
                        dxyz, drpy, label, kind = jog_map[key]
                        spd = ctrl.get_speed_info()
                        if kind == "lin":
                            print(
                                f"[执行] {arm}/{frame} {label} {pos_step * 100:.1f} cm "
                                f"(限速 {spd['linear_speed_cmps']:.1f} cm/s)...",
                                flush=True,
                            )
                        else:
                            print(
                                f"[执行] {arm}/{frame} {label} {rot_step_deg:.1f}° "
                                f"(限速 {spd['angular_speed_degps']:.1f}°/s)...",
                                flush=True,
                            )
                        res = ctrl.move_tcp_delta(arm, dxyz=dxyz, drpy=drpy, frame=frame)
                        # 清空运动期间堆积的按键缓冲，防止误长按导致连续叠加移动
                        termios.tcflush(fd, termios.TCIFLUSH)
                        tcp = res.final_tcp_pose or ctrl.get_tcp_pose(arm)
                        pos_str = (
                            f"TCP=({tcp.x:+.3f},{tcp.y:+.3f},{tcp.z:+.3f})"
                            if tcp is not None
                            else ""
                        )
                        tag = "OK" if res.success else "拦截/失败"
                        print(f"[{arm}/{frame} {label}] {tag} | {res.message} | {pos_str}", flush=True)
            finally:
                tty.setraw(fd)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        print("\n正在安全退出 keyboard_tcp_teleop ...")
        ok_q, msg_q = ctrl.shutdown(exit_sdk_mode=exit_sdk)
        print(f"退出完成: ok={ok_q} | {msg_q}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
