#!/usr/bin/env bash
# Local rover simulation. Both drive paths use the MR2 dashboard and virtual radio.
set -eo pipefail
cd -- "$(dirname -- "$0")"
action=${1:-direct}
if [[ $action == --build ]]; then
    (( $# == 1 )) || exit 2
fi
mkdir -p state
exec 9>state/training.lock
flock -n 9 || { echo 'Another training session is running' >&2; exit 1; }
source environment.bash

# Use the normal Jazzy workspace and keep generated Gazebo files local.
arm_packages=()
if [[ "$action" == --build || " $* " == *" --arm legacy "* || " $* " == *" --arm=legacy "* ]]; then
    arm_packages=(mr2_moveit mr2_devices_ak_servo mr2_devices_output_actuator)
fi
if [[ "$action" == --build || ( ${#arm_packages[@]} -gt 0 && (
      ! -x "$ws/install/mr2_moveit/lib/mr2_moveit/servo_command_router.py" ||
      ! -f "$ws/install/mr2_devices_output_actuator/lib/liboutput_actuator_device.so" ||
      ! -f "$ws/install/mr2_devices_ak_servo/lib/libak_servo_device.so" ||
      ! -f "$ws/install/mr2_moveit/share/mr2_moveit/config/training.srdf" ||
      ! -f "$ws/install/mr2_simulation/share/mr2_simulation/2026/legacy_arm_mount.xacro" )) ||
      ! -x "$ws/install/mr2_arm_control/lib/mr2_arm_control/arm_control_node" ||
      ! -f "$ws/install/mr2_simulation/share/mr2_simulation/common/cameras.xacro" ||
      ! -f "$ws/install/mr2_rover_description/share/mr2_rover_description/2027/arm/rail.xacro" ||
      ! -f "$ws/install/mr2_rover_gazebo/lib/libmr2_can_sim.so" ||
      ! -x "$ws/install/mr2_video_streaming/lib/mr2_video_streaming/video_streaming_node" ||
      ! -x "$ws/install/mr2_xbee_bridge/lib/mr2_xbee_bridge/xbee_bridge_node" ||
      ! -f "$ws/install/mr2_can_hardware_interface/lib/libmr2_can_hardware_interface.so" ||
      ! -f "$ws/install/mr2_rover_gazebo/lib/libmr2_rover_gazebo.so" ||
      ! -f "$ws/install/mr2_rover_control/lib/libmr2_rover_control.so" ||
      ! -f "$ws/install/mr2_simulation/share/mr2_simulation/launch/new_rover_sim.launch.py" ]]; then
    (cd "$ws"
     export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-3}
     colcon build --symlink-install --parallel-workers 2 \
         --packages-up-to "${arm_packages[@]}" \
         mr2_arm_control mr2_devices_output_actuator mr2_video_streaming mr2_xbee_bridge mr2_rover_control mr2_rover_gazebo mr2_simulation \
         --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release)
fi
load_workspace
plugin="$PWD/state/interlocks"
if [[ "$action" == --build || ! -f "$plugin/libLanderInterlocks.so" ||
      lander/interlocks.cc -nt "$plugin/libLanderInterlocks.so" ||
      lander/CMakeLists.txt -nt "$plugin/libLanderInterlocks.so" ]]; then
    cmake -S lander -B "$plugin" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$plugin" --parallel 2
fi
export GZ_SIM_RESOURCE_PATH="$PWD/lander${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$plugin${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
world="$PWD/state/v3-servicing.sdf"
if [[ "$action" == --build || ! -f "$world" || lander/build.py -nt "$world" ||
      lander/fit.json -nt "$world" || lander/servicing.sdf -nt "$world" || ! -f lander/urc_lander/model.sdf ]]; then
    python3 lander/build.py --drive-world "$world"
fi
if [[ "$action" == --build || ! -f state/dashboard/index.html ||
      state/vite.config.local.mjs -nt state/dashboard/index.html ||
      ( ! -f state/vite.config.local.mjs && -f state/dashboard/.local-build ) ||
      ! -f state/dashboard/arm-2027.html || -n $(find arm-viewer -newer state/dashboard/arm-2027.html -print -quit) ||
      ! -d ../../base/gateway/node_modules/serialport || build-dashboard.sh -nt state/dashboard/index.html ||
      -n $(find ../../dashboard/src -newer state/dashboard/index.html -print -quit) ]]; then
    ./build-dashboard.sh
fi
if [[ "$action" == --build ]]; then
    SDF_PATH="$PWD/lander" gz sdf -k "$world"
    exit
fi

export ROS_DOMAIN_ID=${MR2_SIM_DOMAIN_ID:-83} GZ_PARTITION="mr2_v3_${UID}_${MR2_SIM_DOMAIN_ID:-83}"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID GZ_PARTITION=$GZ_PARTITION"
if [[ -n "$WAYLAND_DISPLAY" && -n "$DISPLAY" ]]; then
    export QT_QPA_PLATFORM=${QT_QPA_PLATFORM:-xcb}
fi
exec python3 gazebo_training.py "$@"
