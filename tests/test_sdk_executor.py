"""使用真实 SDK 消息、TOPPRA 和模拟设备验证官方示例的封装。"""
import ast
import math
import os
from pathlib import Path
import pty
import tempfile
import termios
import threading
import time
import unittest
from unittest.mock import MagicMock, patch

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

try:
    import toppra as ta
    import toppra.algorithm as algo
    import toppra.constraint as constraint
    from x2robot import geometry_msgs as gm
    from x2robot.sdk import ExecutionResult
except ImportError:
    gm = None


@unittest.skipUnless(gm, "requires the robot environment's x2robot SDK and TOPPRA")
class ExecutorTest(unittest.TestCase):
    def setUp(self):
        from grasp_box_executor import Pose6D, SdkArmExecutor
        from grasp_box_executor import controller
        self.pose_type = Pose6D
        self.robot = MagicMock()
        self.arm = self.robot.right_arm
        self.feedback = gm.Pose(position=gm.Point(), orientation=gm.Quaternion(w=1))
        self.left_pose = gm.Pose(position=gm.Point(y=0.12), orientation=gm.Quaternion(z=0.6, w=0.8))
        self.arm.get_end_pose.side_effect = lambda: gm.PoseStamped(pose=self.feedback)
        self.arm.set_end_pose.side_effect = self.follow
        self.robot.left_arm.get_end_pose.side_effect = lambda: gm.PoseStamped(pose=self.left_pose)
        self.robot.left_arm.set_end_pose.return_value = ExecutionResult(is_success=True)
        self.robot.system.set_work_mode.return_value = ExecutionResult(is_success=True)
        self.robot.robot_control.set_manipulator_control_mode.return_value = ExecutionResult(is_success=True)
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        calibration = Path(folder.name) / "tcp.yaml"
        calibration.write_text("tcp_offset: {x: 0.215, y: 0, z: -0.01}")
        self.executor = SdkArmExecutor(robot=self.robot, calibration=calibration)
        self.base = np.eye(4)
        self.base[:3, 3] = [0.25, -0.3, 1.0]
        self.base[:2, :2] = [[0, -1], [1, 0]]
        self.executor._frames = MagicMock()
        self.executor._frames.flange.side_effect = self.read_flange
        self.clock = self.enterContext(patch.object(controller, "time"))
        self.addCleanup(self.executor.shutdown)

    def read_flange(self, arm):
        from grasp_box_executor.frames import rigid_matrix
        pose = self.feedback if arm == "right" else self.left_pose
        return self.base @ rigid_matrix(pose.position, pose.orientation), time.time()

    def follow(self, pose):
        self.feedback = pose
        return ExecutionResult(is_success=True)

    def test_move_matches_official_toppra_samples(self):
        # 单独编译官方示例的函数，避免导入示例 CLI 或连接真机。
        source = Path("/home/xr/seu_project/sdk_robot/examples/quanta_x1/arm_control.py")
        if not source.is_file():
            self.skipTest("official SDK example is unavailable")
        tree = ast.parse(source.read_text())
        function = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
                        and n.name == "move_arm_endpose_toppra")
        namespace = dict(np=np, ta=ta, algo=algo, constraint=constraint,
                         R=Rotation, Slerp=Slerp, Pose=gm.Pose, Point=gm.Point,
                         Quaternion=gm.Quaternion, time=MagicMock(), print=MagicMock())
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(source), "exec"), namespace)
        start = self.feedback
        desired = gm.Pose(position=gm.Point(x=0.03),
                          orientation=gm.Quaternion(y=math.sin(0.01), w=math.cos(0.01)))
        reference = MagicMock()
        reference.get_end_pose.return_value = gm.PoseStamped(pose=start)
        namespace["move_arm_endpose_toppra"](reference, desired, v_max=0.03, a_max=0.3)

        self.executor.prepare("right")
        self.arm.set_end_pose.reset_mock()
        from grasp_box_executor.frames import rigid_matrix
        target = self.base @ rigid_matrix(desired.position, desired.orientation) @ self.executor._tool
        actual = self.executor.move_tcp("right", self.pose_type.from_matrix(target), "pre_grasp")
        self.assertEqual(self.arm.set_end_pose.call_count, reference.set_end_pose.call_count)
        for sent, expected in zip(self.arm.set_end_pose.call_args_list, reference.set_end_pose.call_args_list):
            a, b = sent.args[0], expected.args[0]
            np.testing.assert_allclose(rigid_matrix(a.position, a.orientation),
                                       rigid_matrix(b.position, b.orientation), atol=1e-12)
        self.assertEqual(self.clock.sleep.call_args_list, namespace["time"].sleep.call_args_list)
        np.testing.assert_allclose(actual.to_matrix(), target, atol=1e-12)

    def test_prepare_holds_both_arms_and_preloads_tf_before_modes(self):
        self.executor._frames.flange.side_effect = lambda arm: (
            self.robot.tf_loaded(), self.read_flange(arm))[1]
        self.executor.prepare("right")
        events = [c[0] for c in self.robot.mock_calls]
        self.assertLess(events.index("tf_loaded"), events.index("system.set_work_mode"))
        for side in ("left", "right"):
            self.assertLess(events.index(f"{side}_arm.get_end_pose"),
                            events.index("robot_control.set_manipulator_control_mode"))
        writes = [e for e in events if e.endswith(".set_end_pose")]
        self.assertEqual(writes, ["right_arm.set_end_pose", "left_arm.set_end_pose"])
        self.robot.left_arm.set_end_pose.assert_called_once_with(self.left_pose)
        self.executor.prepare("right")
        self.robot.robot_control.set_manipulator_control_mode.assert_called_once()
        self.executor.prepare("left")
        self.robot.robot_control.set_manipulator_control_mode.assert_called_once()
        self.assertEqual(self.robot.left_arm.set_end_pose.call_count, 2)

    def test_base_r_and_f_use_one_motion_snapshot(self):
        self.executor.prepare("right")
        for delta in (0.03, -0.03):
            start = self.executor.read_tcp("right")
            self.arm.get_end_pose.reset_mock()
            actual = self.executor.jog_tcp("right", translation=(0, 0, delta), frame="base_link")
            np.testing.assert_allclose(actual.position - start.position, [0, 0, delta], atol=1e-12)
            np.testing.assert_allclose(actual.quat_xyzw, start.quat_xyzw, atol=1e-12)
            # 一次规划起点读数，轨迹结束后一次实测读数。
            self.assertEqual(self.arm.get_end_pose.call_count, 2)
        self.robot.left_arm.set_end_pose.assert_called_once()

    def test_tcp_translation_and_rotation(self):
        start = self.executor.read_tcp("right")
        actual = self.executor.jog_tcp("right", translation=(0.03, 0, 0), frame="tcp")
        np.testing.assert_allclose(actual.position - start.position, [0, 0.03, 0], atol=1e-12)
        rotated = self.executor.jog_tcp("right", rotation=(0, math.radians(3), 0), frame="tcp")
        np.testing.assert_allclose(rotated.position, actual.position, atol=1e-12)
        expected_rotation = actual.to_matrix()[:3, :3] @ Rotation.from_euler("y", 3, degrees=True).as_matrix()
        np.testing.assert_allclose(rotated.to_matrix()[:3, :3], expected_rotation, atol=1e-12)

    def test_zero_motion_and_pure_flange_rotation_finish(self):
        current = self.executor.read_tcp("right")
        np.testing.assert_allclose(self.executor.move_tcp("right", current).to_matrix(),
                                   current.to_matrix(), atol=1e-12)
        # 绕法兰旋转时，指尖按工具长度移动，法兰平移为零。
        target = self.base.copy()
        target[:3, :3] = target[:3, :3] @ Rotation.from_euler("x", 3, degrees=True).as_matrix()
        target = target @ self.executor._tool
        self.arm.set_end_pose.reset_mock()
        result = self.executor.move_tcp("right", self.pose_type.from_matrix(target))
        np.testing.assert_allclose(result.to_matrix(), target, atol=1e-12)
        self.assertLess(self.arm.set_end_pose.call_count, 300)

    def test_returns_feedback_after_sending_without_emergency_stop(self):
        self.executor.prepare("right")
        initial = self.executor.read_tcp("right")
        self.arm.set_end_pose.side_effect = None
        self.arm.set_end_pose.return_value = ExecutionResult(is_success=True)
        measured = self.executor.jog_tcp("right", translation=(0, 0, 0.03))
        np.testing.assert_allclose(measured.to_matrix(), initial.to_matrix(), atol=1e-12)
        self.executor.jog_tcp("right", translation=(0, 0, 0.03))
        # 实测位置始终不变，两次点动目标仍累加到 +6 cm。
        self.assertAlmostEqual(self.arm.set_end_pose.call_args.args[0].position.z, 0.06)
        self.robot.robot_control.emergency_stop.assert_not_called()
        self.robot.right_arm.get_joint_states.assert_not_called()
        self.assertEqual(self.clock.sleep.call_args_list[-1].args, (0.1,))

    def test_cancel_holds_measured_pose(self):
        self.executor.prepare("right")
        self.arm.set_end_pose.reset_mock()
        with self.assertRaises(InterruptedError):
            self.executor.jog_tcp("right", translation=(0, 0, 0.03), cancel=lambda: True)
        self.arm.set_end_pose.assert_called_once_with(self.feedback)
        self.robot.left_arm.set_end_pose.assert_called_once_with(self.left_pose)

    def test_rejection_propagates_sdk_error(self):
        self.executor.prepare("right")
        self.arm.set_end_pose.reset_mock()
        self.arm.set_end_pose.side_effect = None
        self.arm.set_end_pose.return_value = ExecutionResult(is_success=False, error_message="rejected")
        with self.assertRaisesRegex(RuntimeError, "rejected"):
            self.executor.jog_tcp("right", translation=(0, 0, 0.03))
        self.arm.set_end_pose.assert_called_once()
        self.robot.robot_control.emergency_stop.assert_not_called()

    def test_gripper_and_lift_keep_end_pose_mode(self):
        from x2robot import sdk
        self.robot.right_gripper.set_position.return_value = ExecutionResult(is_success=True)
        self.robot.lift.set_lift_position.return_value = ExecutionResult(is_success=True)
        self.executor.set_gripper("right", 0.35)
        self.executor.set_lift(0.5)
        self.robot.right_gripper.set_position.assert_called_once_with(sdk.GripperPosition(position=0.35))
        self.robot.lift.set_lift_position.assert_called_once_with(sdk.LiftPosition(position=0.5))
        self.robot.robot_control.set_manipulator_control_mode.assert_called_once()
        self.robot.left_arm.set_end_pose.assert_called_once_with(self.left_pose)


@unittest.skipUnless(gm, "requires the robot environment's x2robot SDK and TOPPRA")
class KeyboardTest(unittest.TestCase):
    def test_start_and_exit_do_not_enable_hardware(self):
        from grasp_box_executor import keyboard_tcp_teleop as keyboard
        with patch.object(keyboard.sys, "argv", ["teleop", "--arm", "left", "--frame", "base_link"]), \
             patch.object(keyboard.sys, "stdin") as stdin, \
             patch.object(keyboard, "SdkArmExecutor") as make, \
             patch.object(keyboard, "run_keyboard"):
            stdin.isatty.return_value = True
            self.assertEqual(keyboard.main(), 0)
        make.return_value.__enter__.return_value.prepare.assert_not_called()

    def test_r_key_passes_three_cm_to_executor_and_restores_terminal(self):
        from grasp_box_executor import Pose6D
        from grasp_box_executor.keyboard_tcp_teleop import run_keyboard
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        original = termios.tcgetattr(slave)
        moved = threading.Event()
        fake = MagicMock()
        def jog(arm, **kwargs):
            moved.set()
            return Pose6D(0.5, 0.2, 1, 0, 0, 0, 1)
        fake.jog_tcp.side_effect = jog
        worker = threading.Thread(target=run_keyboard, args=(fake, "left", "base_link", slave), daemon=True)
        worker.start()
        try:
            deadline = time.monotonic() + 2
            while termios.tcgetattr(slave)[3] & termios.ICANON and time.monotonic() < deadline:
                time.sleep(0.005)
            os.write(master, b"r")
            self.assertTrue(moved.wait(2))
        finally:
            for _ in range(10):
                os.write(master, b"0")
                worker.join(0.05)
                if not worker.is_alive():
                    break
        self.assertFalse(worker.is_alive())
        fake.jog_tcp.assert_called_once()
        call = fake.jog_tcp.call_args
        self.assertEqual(call.args, ("left",))
        np.testing.assert_allclose(call.kwargs["translation"], [0, 0, 0.03])
        np.testing.assert_allclose(call.kwargs["rotation"], [0, 0, 0])
        self.assertEqual(call.kwargs["frame"], "base_link")
        fake.read_tcp.assert_not_called()
        fake.move_tcp.assert_not_called()
        self.assertEqual(original, termios.tcgetattr(slave))
