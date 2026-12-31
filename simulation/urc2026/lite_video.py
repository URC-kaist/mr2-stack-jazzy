"""Capture at simulation timestamps without holding the physics loop for OpenGL."""
from contextlib import ExitStack
import math
import threading

import mujoco as mj
import numpy as np


def eyes(stream):
    name = stream["stream_id"]
    return (name + "_left", name + "_right") if "stereo" in stream else (name,)


def mounts(streams):
    result = []
    # Camera coordinates are right, up, backwards. The URDF frame is forward, left, up.
    basis = np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])
    for stream in streams:
        mount = stream["mount"]
        parent = mount.get("parent", "arm_l6" if stream["stream_id"] == "wrist" else "base_chassis")
        cy, sy = math.cos(mount["yaw"]), math.sin(mount["yaw"])
        cp, sp = math.cos(mount["pitch"]), math.sin(mount["pitch"])
        rotation = np.array([[cy*cp, -sy, cy*sp], [sy*cp, cy, sy*sp], [-sp, 0., cp]])
        quat = np.empty(4)
        mj.mju_mat2Quat(quat, (rotation @ basis).ravel())
        names = eyes(stream)
        ratio = stream["height"] * len(names) / stream["width"]
        fov = math.degrees(2 * math.atan(math.tan(mount["hfov"]/2) * ratio))
        for i, name in enumerate(names):
            offset = (0.5 - i) * mount.get("baseline_m", 0.)
            xyz = mount["xyz"] + rotation[:, 1] * offset
            result.append((name, parent, xyz, quat, fov))
    return result


def render_frame(renderer, data, stream):
    parts = []
    for name in eyes(stream):
        renderer.update_scene(data, camera=name)
        parts.append(renderer.render())
    return np.concatenate(parts, axis=1) if len(parts) == 2 else parts[0]


class Latest:
    def __init__(self):
        self.pending = None
        self.condition = threading.Condition()
        self.dropped = 0

    def put(self, value):
        with self.condition:
            if self.pending is not None:
                self.dropped += 1
            self.pending = value
            self.condition.notify()

    def get(self):
        with self.condition:
            self.condition.wait_for(lambda: self.pending is not None)
            value, self.pending = self.pending, None
            return value


class Video:
    def __init__(self, node, model, streams):
        from sensor_msgs.msg import Image
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self.image = Image
        self.streams = streams
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publishers = [node.create_publisher(Image, s["source"]["ros_topic"], qos)
                           for s in streams]
        self.model = model
        self.inbox = Latest()
        self.next = 0.
        self.frames = [0] * len(streams)
        self.errors = 0
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def sample(self, data):
        if not self.thread.is_alive():
            raise RuntimeError("Lite camera renderer exited")
        if data.time >= self.next:
            self.next += 1 / max(s["framerate"] for s in self.streams)
            self.inbox.put((data.time, data.qpos.copy()))

    def close(self):
        self.inbox.put(False)
        self.thread.join(timeout=5)
        print("Published camera frames", self.frames, "dropped snapshots", self.inbox.dropped,
              "render failures", self.errors, flush=True)

    def run(self):
        from rclpy.time import Time
        data = mj.MjData(self.model)
        with ExitStack() as stack:
            views = [stack.enter_context(mj.Renderer(self.model, s["height"],
                     s["width"] // len(eyes(s)), max_geom=max(10000, self.model.ngeom+32)))
                     for s in self.streams]
            due = [0.] * len(views)
            while (sample := self.inbox.get()):
                data.time, data.qpos[:] = sample
                mj.mj_forward(self.model, data)
                for i, (s, view) in enumerate(zip(self.streams, views)):
                    if data.time + 1e-8 < due[i]:
                        continue
                    due[i] += (1 + math.floor((data.time + 1e-8 - due[i]) * s["framerate"])) / s["framerate"]
                    try:
                        pixels = render_frame(view, data, s)
                    except RuntimeError as exc:
                        self.errors += 1
                        if self.errors % 50 == 1:
                            print("Dropped camera frame", s["stream_id"], exc, flush=True)
                        continue
                    msg = self.image()
                    msg.header.stamp = Time(seconds=data.time).to_msg()
                    msg.header.frame_id = s["stream_id"]
                    msg.height, msg.width, _ = pixels.shape
                    msg.step = msg.width * 3
                    msg.encoding = "rgb8"
                    msg.data.frombytes(pixels.tobytes())
                    self.publishers[i].publish(msg)
                    self.frames[i] += 1
