"""Shared local operator path. Each run owns both PTYs and all its children."""

import os
import signal
import socket
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass, field
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_path

HERE = Path(__file__).resolve().parent
DASHBOARD = HERE / "state/dashboard"
HOST = "127.0.0.1"
RADIO_PORT = 17831
UI_PORT = 17830


def stop(process):
    # A ROS launch wrapper may exit before the Gazebo server in its group.
    # Every Session child owns a separate process group.
    for sig, timeout in [(signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 2)]:
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            process.poll()
            return
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            continue
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            return
        time.sleep(0.2)


@dataclass
class Session:
    url: str
    stack: ExitStack
    processes: dict = field(default_factory=dict)

    def start(self, name, args):
        log = self.stack.enter_context((HERE / f"state/{name}.log").open("w"))
        process = subprocess.Popen(
            args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True, cwd=HERE
        )
        self.processes[name] = process
        self.stack.callback(stop, process)
        return process

    def check(self):
        for name, process in self.processes.items():
            if process.poll() is not None:
                raise RuntimeError(f"{name} exited, see state/{name}.log")

    def wait(self, predicate, label, timeout=12):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.check()
            if predicate():
                return
            time.sleep(0.05)
        raise TimeoutError(f"Waiting for {label}")


def listening(port):
    with socket.socket() as sock:
        return sock.connect_ex((HOST, port)) == 0


def start_arm_controller(session, folder, model):
    prefix = Path(get_package_prefix("mr2_arm_control"))
    params = folder / "control.yaml"
    config = get_package_share_path("mr2_rover_description") / "2027/controllers/arm.yaml"
    control_params = {
        "robot_description": model,
        "config_path": str(config),
        "use_sim_time": True,
        "initialize_simulation": True,
    }
    params.write_text(yaml.safe_dump({
        "arm_control_node": {"ros__parameters": control_params}
    }))
    session.start("arm_control", [
        prefix / "lib/mr2_arm_control/arm_control_node", "--ros-args", "--params-file", params
    ])


@contextmanager
def controls(mode, video_file=None, *, arm="none", model=None, gazebo_stats=False,
             lite_stats=None, year="2027"):
    """Start the operator path. Without a URDF, run radio-only on wall time."""
    if arm not in ("none", "legacy", "2027"):
        raise ValueError(arm)
    if mode not in ("direct", "vcan"):
        raise ValueError(mode)
    if not (DASHBOARD / "index.html").is_file():
        raise RuntimeError("Build the training dashboard first")
    for port in (RADIO_PORT, UI_PORT):
        if listening(port):
            raise RuntimeError(f"Local port {port} already in use")
    with ExitStack() as stack:
        session = Session(f"http://{HOST}:{UI_PORT}/?training={mode}", stack)
        folder = Path(stack.enter_context(tempfile.TemporaryDirectory(prefix="mr2-xbee-")))
        if lite_stats:
            session.url += f"&engine=lite&year={year}"
        if arm != "none":
            session.url += f"&arm={arm}"
        arm_args = []
        bridge_args = []
        if arm == "2027":
            bridge_args = ["-p", "enable_arm_2027:=true"]
            if model is not None:
                arm_args = ["--arm-2027"]
                start_arm_controller(session, folder, model)
        elif arm == "legacy" and model is not None:
            robot = ET.fromstring(model)
            drive = robot.find("joint[@name='arm_gripper']/limit").get("upper")
            travel = robot.find("joint[@name='finger_slide']/limit").get("upper")
            arm_args = ["--arm", drive, travel]
            bridge_args = ["-p", f"gripper_max_position_rad:={drive}"]
        if arm != "none" and model is not None:
            bridge_args.extend(["-p", "use_sim_time:=true"])
        base, rover = folder / "base", folder / "rover"
        session.start(
            "xbee", ["socat", f"pty,raw,echo=0,link={base}", f"pty,raw,echo=0,link={rover}"]
        )
        session.wait(lambda: base.exists() and rover.exists(), "virtual XBee")
        bridge = (
            Path(get_package_prefix("mr2_xbee_bridge")) / "lib/mr2_xbee_bridge/xbee_bridge_node"
        )
        session.start(
            "bridge",
            [
                bridge,
                "--ros-args",
                "-p",
                f"device:={rover}",
                "-p",
                "log_frames:=false",
                *bridge_args,
            ],
        )
        gateway = ["node", "training_gateway.cjs", base, str(RADIO_PORT)]
        if video_file:
            gateway.append(video_file)
        engine = "lite" if lite_stats else "gazebo"
        session.start("gateway", [
            "env", f"MR2_TRAINING_ENGINE={engine}", f"MR2_TRAINING_YEAR={year}",
            f"MR2_TRAINING_ARM={arm}", f"MR2_TRAINING_MODE={mode}", *gateway
        ])
        session.wait(lambda: listening(RADIO_PORT), "gateway")
        session.start(
            "dashboard",
            [
                "python3",
                "dashboard_server.py",
                str(UI_PORT),
                str(RADIO_PORT),
                DASHBOARD,
                *arm_args,
                *(["--gazebo-stats"] if gazebo_stats else []),
                *(["--lite-stats", lite_stats] if lite_stats else []),
            ],
        )
        session.wait(lambda: listening(UI_PORT), "dashboard")
        yield session


def start_encoder(session, config):
    encoder = (
        Path(get_package_prefix("mr2_video_streaming"))
        / "lib/mr2_video_streaming/video_streaming_node"
    )
    session.start(
        "video",
        [
            "env",
            f"MR2_BASE_IP={HOST}",
            encoder,
            "--ros-args",
            "-p",
            f"video_config_path:={config}",
            "-p",
            f"base_host:={HOST}",
        ],
    )


def wait_for_feedback(session, arm):
    """Gate dashboard startup on measured wheel and selected arm feedback."""
    import rclpy
    from nav_msgs.msg import Odometry

    rclpy.init(args=[])
    observer = rclpy.create_node("training_supervisor")
    received = False

    def on_wheel(_message):
        nonlocal received
        received = True

    observer.create_subscription(Odometry, "/wheel_encoder/odometry", on_wheel, 1)
    try:
        end = time.monotonic() + 75
        active = set()
        arm_feedback = False
        if arm == "2027":
            from std_msgs.msg import String

            def check_arm(msg):
                nonlocal arm_feedback
                if msg.data == "Hold":
                    arm_feedback = True

            observer.create_subscription(String, "/arm_2027/status", check_arm, 1)
        if arm == "legacy":
            from controller_manager_msgs.msg import ControllerManagerActivity
            from rclpy.qos import DurabilityPolicy, QoSProfile

            def snapshot(msg):
                active.clear()
                active.update(c.name for c in msg.controllers if c.state.label == "active")

            observer.create_subscription(
                ControllerManagerActivity,
                "/controller_manager/activity",
                snapshot,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )

        def arm_ready():
            if arm == "2027":
                return arm_feedback
            if arm == "none":
                return True
            return (
                {"manipulator_controller", "gripper_controller"} <= active
                and observer.count_subscribers("/moveit_servo/delta_joint_cmds")
                and any(
                    n == "/moveit_servo/switch_command_type"
                    for n, _ in observer.get_service_names_and_types()
                )
            )

        while not received or not arm_ready():
            session.check()
            if time.monotonic() > end:
                missing = []
                if not received:
                    missing.append("wheel odometry")
                if not arm_ready():
                    missing.append(f"{arm} arm feedback")
                raise TimeoutError("Waiting for " + " and ".join(missing))
            rclpy.spin_once(observer, timeout_sec=0.2)
    finally:
        observer.destroy_node()
        rclpy.try_shutdown()


def supervise(session, engine, no_browser):
    print(f"MR2 dashboard  {session.url}", flush=True)
    if not no_browser:
        import webbrowser

        webbrowser.open(session.url)
    while engine.poll() is None:
        session.check()
        time.sleep(0.2)
    if engine.returncode:
        raise RuntimeError(f"Simulator exited with status {engine.returncode}")
