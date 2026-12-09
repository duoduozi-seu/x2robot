"""使用厂商 SDK stub 和独立的控制通道，关闭时停止本会话的心跳。"""
import socket
import threading

import grpc
from x2robot import sdk
from x2robot.channel_manager import RobotChannelManager


class SdkSession:
    def __init__(self, server):
        self.channels = RobotChannelManager(server.removeprefix("x2://"))
        sensor = self.channels.get_channel("sensor")
        self.tf = sdk.TfBridgeStub(sensor)
        self.system = sdk.SystemStub(sensor)
        self.robot_control = sdk.RobotControlStub(sensor)
        self.state = sdk.StateStub(sensor)
        self.left_arm = sdk.LeftArmControllerStub(self.channels.get_channel("left_arm"))
        self.right_arm = sdk.RightArmControllerStub(self.channels.get_channel("right_arm"))
        self.left_gripper = sdk.LeftGripperControllerStub(sensor)
        self.right_gripper = sdk.RightGripperControllerStub(sensor)
        self.lift = sdk.LiftControllerStub(sensor)
        self._stop = threading.Event()
        self._thread = None
        self.error = None

    def start_heartbeat(self):
        if self._thread is not None:
            return
        request = sdk.HeartBeatRequest(client_id=socket.gethostname())

        def beat():
            reply = self.state.heart_beat(request, timeout=2)
            if not reply.success:
                raise RuntimeError("SDK 心跳被拒绝")

        def run():
            while not self._stop.wait(1):
                try:
                    beat()
                except (RuntimeError, grpc.RpcError) as exc:
                    self.error = exc
                    return

        beat()
        self._thread = threading.Thread(target=run, daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        self.channels.close_all()
        if self._thread is not None:
            self._thread.join()
