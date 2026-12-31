"""Capture at simulation timestamps without holding the physics loop for OpenGL."""
from contextlib import ExitStack
import math
import multiprocessing
import signal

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


# Never inherit a live ROS context or GL driver state from the physics process.
PROCESSES = multiprocessing.get_context("spawn")


class Latest:
    """One shared pose with an overwrite counter, independent of camera resolution."""
    def __init__(self, nq=0):
        self.condition = PROCESSES.Condition()
        self.values = PROCESSES.RawArray("d", nq+1)
        self.pending = PROCESSES.RawValue("i")
        self.lost = PROCESSES.RawValue("q")

    @property
    def dropped(self):
        return self.lost.value

    def put(self, value):
        with self.condition:
            if self.pending.value == 1:
                self.lost.value += 1
            if value is False:
                self.pending.value = -1
            else:
                if len(self.values) == 1:
                    self.values[0] = value
                else:
                    t, q = value
                    self.values[0] = t
                    np.frombuffer(self.values, offset=8)[:] = q
                self.pending.value = 1
            self.condition.notify()

    def get(self):
        with self.condition:
            self.condition.wait_for(lambda: self.pending.value != 0)
            if self.pending.value < 0:
                return False
            self.pending.value = 0
            if len(self.values) == 1:
                return self.values[0]
            return self.values[0], np.frombuffer(self.values, offset=8).copy()


class Video:
    def __init__(self, model, streams):
        self.inbox = Latest(model.nq)
        self.next = 0.
        self.interval = 1 / max(s["framerate"] for s in streams)
        self.worker = PROCESSES.Process(target=render_worker, args=(model, streams, self.inbox),
                                        daemon=True)
        self.worker.start()

    def sample(self, data):
        if data.time >= self.next:
            if not self.worker.is_alive():
                raise RuntimeError("Lite camera renderer exited")
            self.next += self.interval
            self.inbox.put((data.time, data.qpos))

    def close(self):
        self.inbox.put(False)
        self.worker.join(timeout=5)
        if self.worker.is_alive():
            self.worker.terminate()
            self.worker.join(timeout=2)
        if self.worker.is_alive():
            self.worker.kill()
            self.worker.join()
        self.worker.close()


def render_worker(model, streams, inbox):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from sensor_msgs.msg import Image

    signal.signal(signal.SIGINT, signal.SIG_IGN)
    frames = [0] * len(streams)
    errors = 0
    data = mj.MjData(model)
    with ExitStack() as stack:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("lite_cameras")
        stack.callback(node.destroy_node)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        publishers = [node.create_publisher(Image, s["source"]["ros_topic"], qos)
                      for s in streams]
        views = [stack.enter_context(mj.Renderer(model, s["height"], s["width"] // len(eyes(s)),
                                                max_geom=max(10000, model.ngeom+32)))
                 for s in streams]
        due = [0.] * len(views)
        while (sample := inbox.get()):
            data.time, data.qpos[:] = sample
            mj.mj_forward(model, data)
            for i, (s, view) in enumerate(zip(streams, views)):
                if data.time + 1e-8 < due[i]:
                    continue
                fps = s["framerate"]
                due[i] = (math.floor((data.time + 1e-8) * fps) + 1) / fps
                try:
                    pixels = render_frame(view, data, s)
                except RuntimeError as exc:
                    errors += 1
                    if errors % 50 == 1:
                        print("Dropped camera frame", s["stream_id"], exc, flush=True)
                    continue
                msg = Image()
                msg.header.stamp = Time(seconds=data.time).to_msg()
                msg.header.frame_id = s["stream_id"]
                msg.height, msg.width, _ = pixels.shape
                msg.step = msg.width * 3
                msg.encoding = "rgb8"
                msg.data.frombytes(pixels.tobytes())
                publishers[i].publish(msg)
                frames[i] += 1
    print("Published camera frames", frames, "dropped snapshots", inbox.dropped,
          "render failures", errors, flush=True)
