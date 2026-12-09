"""用 X2Robot SDK 的静态、动态 TF 求当前 base_link ← link6。"""
import time

import grpc
import numpy as np
from scipy.spatial.transform import Rotation


def stamp_seconds(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def rigid_matrix(position, quaternion):
    xyz = [position.x, position.y, position.z]
    q = [quaternion.x, quaternion.y, quaternion.z, quaternion.w]
    if not np.isfinite(xyz + q).all() or abs(np.linalg.norm(q) - 1) > 0.01:
        raise ValueError("SDK 返回了无效位姿")
    out = np.eye(4)
    out[:3, :3] = Rotation.from_quat(q).as_matrix()
    out[:3, 3] = xyz
    return out


class ArmFrames:
    def __init__(self, tf):
        self.tf = tf
        self.static = {}

    def flange(self, arm):
        if not self.static:
            # 多个发布者分别发送锁存的静态变换；流在超时之前不会自然结束。
            edges = {}
            try:
                for msg in self.tf.subscribe_tf_static(timeout=1.0):
                    edges.update((t.child_frame_id, t) for t in msg.transforms)
            except grpc.RpcError as exc:
                if exc.code() != grpc.StatusCode.DEADLINE_EXCEEDED or not edges:
                    raise
            self.static = edges

        dynamic = {}
        stream = self.tf.subscribe_tf(timeout=2.0)
        try:
            for msg in stream:
                dynamic.update((t.child_frame_id, t) for t in msg.transforms)
                frame = f"{arm}_arm_link6"
                matrix = np.eye(4)
                stamps = []
                seen = set()
                while frame != "base_link":
                    edge = dynamic.get(frame) or self.static.get(frame)
                    if edge is None:
                        break
                    if frame in seen:
                        raise ValueError(f"SDK TF 树含环: {frame}")
                    seen.add(frame)
                    if frame in dynamic:
                        stamps.append(stamp_seconds(edge.header))
                    tf = edge.transform
                    matrix = rigid_matrix(tf.translation, tf.rotation) @ matrix
                    frame = edge.header.frame_id
                else:
                    if stamps and max(stamps) - min(stamps) < 0.1 and abs(time.time() - min(stamps)) < 0.25:
                        return matrix, min(stamps)
        finally:
            stream.close()
        raise RuntimeError(f"缺少有效的 base_link 到 {arm}_arm_link6 的 SDK TF")
