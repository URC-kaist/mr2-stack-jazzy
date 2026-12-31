"""Headless-capable MuJoCo process. The operator path lives in lite_training."""
from contextlib import ExitStack
import math
import os
from pathlib import Path
import signal
import tempfile
import time

from lite_cli import parse_args
from training_stack import Session


class Measurements:
    """Sample the free chassis and single-axis joints directly from the solver."""

    def __init__(self, node, world, options, stats):
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64, String
        from std_srvs.srv import SetBool
        from lite_feedback import Observer

        model = world.model
        self.data = world.data
        self.clock = node.create_publisher(Clock, "/clock", 1)
        self.pose = node.create_publisher(PoseStamped, "/training/pose", 1)
        self.measured = node.create_publisher(JointState, "/training/physics_joints", 1)
        self.joints = node.create_publisher(JointState, "/joint_states", 1)
        self.axes = [model.joint(i).name for i in range(model.njnt)
                     if model.jnt_type[i] >= 2]  # slide or hinge, skip multi-DOF bodies
        self.q = model.jnt_qposadr[[model.joint(name).id for name in self.axes]]
        self.v = model.jnt_dofadr[[model.joint(name).id for name in self.axes]]
        self.publish = []
        if options.mode == "vcan":
            self.publish.extend(["left_rocker_joint", "right_rocker_joint"])
        self.targets = {}
        self.hold_seen = options.arm != "2027"
        self.arm_stamp = self.wheel_stamp = -math.inf
        self.observer = Observer(options.arm, stats)
        self.paused = False
        self.node = node
        node.create_service(SetBool, "/training/pause", self.pause)
        node.create_subscription(Odometry, "/wheel_encoder/odometry", self.odometry, 1)
        if options.arm == "2027":
            from dashboard_server import MODERN_NAMES
            self.publish.extend((*MODERN_NAMES, "left_rod_pivot", "right_rod_pivot"))
            node.create_subscription(String, "/arm_2027/status", self.status, 1)
            for axis in MODERN_NAMES[:6]:
                node.create_subscription(Float64, f"/arm_2027/{axis}/cmd_pos",
                                         lambda msg, k=axis: self.goal(k, msg.data), 1)
        self.modern = options.arm == "2027"

    def pause(self, request, response):
        self.paused = request.data
        self.targets.clear()
        response.success = True
        response.message = "paused" if self.paused else "running"
        return response

    def goal(self, axis, value):
        if math.isfinite(value) and not self.paused:
            self.targets[axis] = value

    def odometry(self, msg):
        self.wheel_stamp = time.monotonic()

    def status(self, msg):
        if msg.data == "Hold":
            self.hold_seen = True
        if msg.data in ("Waiting for feedback", "Initializing simulation"):
            self.hold_seen = False
        self.arm_stamp = time.monotonic()

    def sample(self):
        d = self.data
        return dict(zip(self.axes, d.qpos[self.q].tolist())), dict(zip(self.axes, d.qvel[self.v].tolist()))

    def tick(self):
        from rclpy.time import Time
        from rosgraph_msgs.msg import Clock
        self.clock.publish(Clock(clock=Time(seconds=self.data.time).to_msg()))

    def report(self):
        from geometry_msgs.msg import PoseStamped
        from rclpy.time import Time
        from sensor_msgs.msg import JointState
        d = self.data
        positions, velocities = self.sample()
        now = time.monotonic()
        ready = (now - self.wheel_stamp < .2 and self.hold_seen
                 and (not self.modern or now - self.arm_stamp < .6))
        self.observer.update(d.time, (float(d.qvel[0]), float(d.qvel[1]), float(d.qvel[5])),
                             velocities, ready=ready, paused=self.paused)
        if self.paused:
            return
        pose = PoseStamped()
        pose.header.stamp = Time(seconds=d.time).to_msg()
        pose.header.frame_id = "world"
        p, o = pose.pose.position, pose.pose.orientation
        p.x, p.y, p.z, o.w, o.x, o.y, o.z = d.qpos[:7].tolist()
        self.pose.publish(pose)
        for pub, names in ((self.measured, self.axes), (self.joints, self.publish)):
            if names:
                msg = JointState()
                msg.header.stamp = pose.header.stamp
                msg.name = names
                msg.position = [positions[n] for n in names]
                msg.velocity = [velocities[n] for n in names]
                pub.publish(msg)


def run(options):
    if not options.gui:
        os.environ.setdefault("MUJOCO_GL", "egl")
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    import yaml
    from cameras import CONFIG, camera_config
    from lite_physics import World
    from lite_control import Control
    from lite_video import mounts, Video
    from mr2_simulation.training import description

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    iface = "vcan83" if options.mode == "vcan" else ""
    xml = description(options.mode, iface, arm=options.arm, year=options.year)
    streams = camera_config(yaml.safe_load(CONFIG.read_text()), options.cameras, options.arm)["streams"]
    world = World(xml, options.year, options.arm, lander=not options.no_lander, cameras=mounts(streams))
    dt = world.model.opt.timestep
    with ExitStack() as stack:
        folder = Path(stack.enter_context(tempfile.TemporaryDirectory(prefix="mr2-lite-")))
        session = Session("", stack)
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("mr2_lite")
        stack.callback(node.destroy_node)
        state = Measurements(node, world, options, options.stats or folder/"stats.json")
        controller = Control(session, folder, options.year, options.arm, options.mode, iface, xml)
        stack.callback(controller.close)
        video = Video(node, world.model, streams) if streams else None
        if video:
            stack.callback(video.close)
        if options.gui:
            import mujoco.viewer
            view = stack.enter_context(mujoco.viewer.launch_passive(world.model, world.data))
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)
        stack.callback(executor.shutdown)
        deadline = time.monotonic()
        step = 0
        while rclpy.ok():
            # Drain pending controller commands without letting a busy topic stall physics.
            for _ in range(12):
                try:
                    handler, _, _ = executor.wait_for_ready_callbacks(timeout_sec=0.)
                except rclpy.executors.TimeoutException:
                    break
                handler()
                if handler.exception():
                    raise handler.exception()
            if not state.paused:
                if math.isfinite(state.wheel_stamp):
                    controller.activate()
                commands = controller.step(*state.sample(), dt)
                commands.update(state.targets)
                world.step(commands)
                step += 1
                state.tick()
                if video:
                    video.sample(world.data)
            if state.paused or step % 10 == 0:
                state.report()
                session.check()
                if options.gui:
                    if not view.is_running():
                        break
                    view.sync()
            deadline += .02 if state.paused else dt
            delay = deadline - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -.1:
                deadline = time.monotonic()


if __name__ == "__main__":
    try:
        run(parse_args(standalone=True))
    except KeyboardInterrupt:
        pass
