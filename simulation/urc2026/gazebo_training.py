"""Gazebo launch options, model generation and simulator-specific bridges."""

import argparse
import json
import signal
import subprocess
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix
from mr2_simulation.training import description

from cameras import CONFIG, PRESETS, camera_config
from training_stack import HERE, controls, start_encoder, supervise, wait_for_feedback


def parse_args(args=None):
    parser = argparse.ArgumentParser(prog="run-gazebo.sh", allow_abbrev=False)
    parser.add_argument("mode", choices=("direct", "vcan"), nargs="?", default="direct")
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--gui", dest="headless", action="store_false")
    display.add_argument("--headless", dest="headless", action="store_true")
    parser.set_defaults(headless=True)
    parser.add_argument("--year", choices=("2026", "2027"), default="2027")
    parser.add_argument("--arm", choices=("none", "legacy", "2027"), default="none")
    parser.add_argument("--cameras", choices=PRESETS, default="all")
    parser.add_argument(
        "--no-browser", action="store_true", help="Keep dashboard running without opening a tab"
    )
    options = parser.parse_args(args)
    if options.arm == "2027" and options.year != "2027":
        parser.error("--arm 2027 requires --year 2027")
    return options


def run(options):
    mode = options.mode
    world = HERE / "state/v3-servicing.sdf"
    if mode == "vcan":
        subprocess.run(["bash", HERE / "../../scripts/vcan0.bash", "vcan83"], check=True)
    video = camera_config(yaml.safe_load(CONFIG.read_text()), options.cameras, options.arm)
    config = HERE / "state/cameras.json"
    config.write_text(json.dumps(video, indent=2))

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)

    # The operator path needs actuator geometry, independent of CAN transport.
    model = None
    if options.arm != "none":
        model = description("direct", arm=options.arm, year=options.year)
    video_file = config if video["streams"] else None
    with controls(
        mode, video_file, arm=options.arm, model=model, gazebo_stats=True, year=options.year
    ) as session:
        if video_file:
            topics = [s["source"]["ros_topic"] for s in video["streams"]]
            image_bridge = (
                Path(get_package_prefix("ros_gz_bridge")) / "lib/ros_gz_bridge/parameter_bridge"
            )
            session.start(
                "images",
                [
                    image_bridge,
                    *[t + "@sensor_msgs/msg/Image[gz.msgs.Image" for t in topics],
                    "--ros-args",
                    "-r",
                    "__node:=camera_bridge",
                ],
            )
            start_encoder(session, config)
        args = [
            "ros2",
            "launch",
            "mr2_simulation",
            "new_rover_sim.launch.py",
            f"mode:={mode}",
            f"year:={options.year}",
            f"arm:={options.arm}",
            f"world:={world}",
            "can_iface:=vcan83",
        ]
        if video_file:
            args.append(f"camera_config:={config}")
        args.append("headless:=true" if options.headless else f"gui_config:={HERE}/v3-gui.config")
        gazebo = session.start("gazebo", args)
        print(f"Starting {mode} ... see state/gazebo.log", flush=True)
        wait_for_feedback(session, options.arm)
        supervise(session, gazebo, options.no_browser)


if __name__ == "__main__":
    try:
        run(parse_args())
    except KeyboardInterrupt:
        pass
