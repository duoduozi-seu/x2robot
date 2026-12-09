"""EX001 键盘点动。用 python -m grasp_box_executor.keyboard_tcp_teleop 启动。"""
import argparse
import math
import os
import select
import sys
import termios
import tty

import grpc
import numpy as np
from scipy.spatial.transform import Rotation

from . import Pose6D, SdkArmExecutor


LINEAR_STEPS_M = (0.005, 0.01, 0.02, 0.03, 0.04)
ANGULAR_STEPS_DEG = (1, 3, 5, 10)
SPEEDS = [(0.01, 5), (0.02, 10), (0.03, 15), (0.05, 22), (0.08, 30)]
TRANSLATE = {"w": (0, 1), "s": (0, -1), "a": (1, 1), "d": (1, -1), "r": (2, 1), "f": (2, -1)}
ROTATE = {"u": (0, 1), "o": (0, -1), "i": (1, 1), "k": (1, -1), "j": (2, 1), "l": (2, -1)}
HELP = """W/S、A/D、R/F  沿 X、Y、Z 平移      U/O、I/K、J/L  绕 TCP 滚转、俯仰、偏航
Tab  切换 tcp / base_link            1/2  左 / 右臂
[ / ]  调步长     , / .  调速度       Z/X  夹爪闭 / 开    T/G  升降腰上 / 下
M  输入 base_link 绝对 TCP 位姿       P  当前 TCP 位姿    H  帮助
空格  中止当前末端点动并保持           Esc / Ctrl+C / 0  退出"""


def absolute_target(line, current):
    values = [float(v) for v in line.replace(",", " ").split()]
    if len(values) not in (3, 6):
        raise ValueError("请输入 x y z 或 x y z roll pitch yaw")
    mat = current.to_matrix()
    mat[:3, 3] = values[:3]
    if len(values) == 6:
        mat[:3, :3] = Rotation.from_euler("xyz", values[3:], degrees=True).as_matrix()
    return Pose6D.from_matrix(mat)


def run_keyboard(executor, arm, frame, fd):
    original = termios.tcgetattr(fd)
    linear_step = LINEAR_STEPS_M.index(0.03)
    angular_step = ANGULAR_STEPS_DEG.index(3)
    speed = 2
    exiting = False

    def cancel():
        nonlocal exiting
        if not select.select([fd], [], [], 0)[0]:
            return False
        keys = os.read(fd, 128)
        exiting = not keys or b"\x1b" in keys or b"0" in keys
        return exiting or b" " in keys

    def state():
        print(f"[{arm} | {frame}] 步长 {LINEAR_STEPS_M[linear_step]*100:g} cm / {ANGULAR_STEPS_DEG[angular_step]}°，"
              f"速度 {SPEEDS[speed][0]*100:g} cm/s / {SPEEDS[speed][1]}°/s", flush=True)

    print(HELP)
    state()
    try:
        tty.setcbreak(fd)
        while not exiting:
            key = os.read(fd, 1).decode("ascii", "ignore").lower()
            if key in ("", "\x1b", "0"):
                break
            try:
                if key in TRANSLATE or key in ROTATE or key == "m":
                    if key == "m":
                        termios.tcsetattr(fd, termios.TCSADRAIN, original)
                        try:
                            line = input("base_link: x y z [roll pitch yaw]（m、度，回车取消）> ")
                        finally:
                            tty.setcbreak(fd)
                        if not line.strip():
                            continue
                        target = absolute_target(line, executor.read_tcp(arm))
                        executor.prepare(arm)
                        actual = executor.move_tcp(arm, target, stage_name="键盘 M (base_link)", cancel=cancel)
                    else:
                        translation = np.zeros(3)
                        rotation = np.zeros(3)
                        if key in TRANSLATE:
                            axis, sign = TRANSLATE[key]
                            translation[axis] = sign * LINEAR_STEPS_M[linear_step]
                        else:
                            axis, sign = ROTATE[key]
                            rotation[axis] = sign * math.radians(ANGULAR_STEPS_DEG[angular_step])
                        actual = executor.jog_tcp(arm, translation=translation, rotation=rotation,
                                                  frame=frame, cancel=cancel)
                    print(f"{arm} TCP (m) {actual.position.round(4)}", flush=True)
                elif key in ("1", "2"):
                    arm = "left" if key == "1" else "right"
                    state()
                elif key == "\t":
                    frame = "tcp" if frame == "base_link" else "base_link"
                    state()
                elif key in ("[", "]"):
                    direction = 1 if key == "]" else -1
                    linear_step = int(np.clip(linear_step + direction, 0, len(LINEAR_STEPS_M) - 1))
                    angular_step = int(np.clip(angular_step + direction, 0, len(ANGULAR_STEPS_DEG) - 1))
                    state()
                elif key in (",", "."):
                    speed = int(np.clip(speed + (1 if key == "." else -1), 0, len(SPEEDS) - 1))
                    executor.linear_speed = SPEEDS[speed][0]
                    executor.angular_speed = math.radians(SPEEDS[speed][1])
                    state()
                elif key in ("z", "x"):
                    target = executor.read_gripper(arm) + (0.15 if key == "x" else -0.15)
                    executor.prepare(arm)
                    executor.set_gripper(arm, float(np.clip(target, 0, 1.53)))
                elif key in ("t", "g"):
                    height = executor.read_lift() + (0.02 if key == "t" else -0.02)
                    executor.prepare(arm)
                    executor.set_lift(float(np.clip(height, 0, 0.78)))
                elif key == "p":
                    print(f"{arm} 指尖 TCP (base_link) {executor.read_tcp(arm).to_dict()}")
                elif key == "h":
                    print(HELP)
            except (ValueError, InterruptedError) as exc:
                print(str(exc), flush=True)
            finally:
                # 清除本次 RPC 期间积压的运动键，避免一次长按排队多个动作。
                termios.tcflush(fd, termios.TCIFLUSH)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, original)


def main():
    parser = argparse.ArgumentParser(description="EX001 SDK 键盘点动与末端位姿调试")
    parser.add_argument("--arm", choices=("left", "right"), default="left")
    parser.add_argument("--frame", choices=("tcp", "base_link"), default="tcp")
    parser.add_argument("--server", default="localhost:50051")
    args = parser.parse_args()
    if not sys.stdin.isatty():
        parser.error("键盘控制需要交互式终端")
    try:
        with SdkArmExecutor(args.server) as executor:
            run_keyboard(executor, args.arm, args.frame, sys.stdin.fileno())
    except (KeyboardInterrupt, EOFError):
        return 0
    except (RuntimeError, OSError, grpc.RpcError) as exc:
        print(f"SDK 控制中止: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
