#!/usr/bin/env bash
# Keep optional MuJoCo packages local to training. Never install them in the rover environment.
set -eo pipefail
cd -- "$(dirname -- "$0")"
action=${1:-direct}
if [[ $action == --build ]]; then
    (( $# == 1 )) || exit 2
else
    python3 lite_cli.py "$@"
    for flag in "$@"; do case "$flag" in -h|--help) exit 0 ;; esac; done
fi
mkdir -p state
exec 9>state/training.lock
flock -n 9 || { echo 'Another training session is running' >&2; exit 1; }
source environment.bash

if [[ $action == --build || ! -f "$ws/install/mr2_lite_control/share/mr2_lite_control/package.xml" ||
      ! -x "$ws/install/mr2_arm_control/lib/mr2_arm_control/arm_control_node" ||
      ! -x "$ws/install/mr2_xbee_bridge/lib/mr2_xbee_bridge/xbee_bridge_node" ||
      ! -x "$ws/install/mr2_video_streaming/lib/mr2_video_streaming/video_streaming_node" ]]; then
    (cd "$ws"
     export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
     colcon build --symlink-install --parallel-workers 2 --packages-up-to \
         mr2_lite_control mr2_arm_control mr2_video_streaming mr2_xbee_bridge \
         mr2_devices_ak_servo mr2_devices_output_actuator mr2_moveit \
         --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release)
fi
load_workspace
build_operator_if_needed "$action"
if [[ -z ${MR2_LITE_PYTHON:-} ]]; then
    MR2_LITE_PYTHON="$PWD/state/lite-venv/bin/python3"
    if [[ ! -x "$MR2_LITE_PYTHON" ]]; then
        /usr/bin/python3 -m venv --system-site-packages state/lite-venv
    fi
    if ! "$MR2_LITE_PYTHON" -c 'import mujoco; assert mujoco.__version__=="3.4.0"' 2>/dev/null; then
        "$MR2_LITE_PYTHON" -m pip install 'mujoco==3.4.0'
    fi
fi
"$MR2_LITE_PYTHON" -c 'import mujoco, rclpy, numpy; print("MuJoCo", mujoco.__version__)'
if [[ $action == --build ]]; then exit 0; fi
export ROS_DOMAIN_ID=${MR2_SIM_DOMAIN_ID:-83}
exec "$MR2_LITE_PYTHON" lite_training.py "$@"
