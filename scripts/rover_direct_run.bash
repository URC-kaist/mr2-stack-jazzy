#!/usr/bin/env bash
set -euo pipefail

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
runtime_config=${MR2_DIRECT_CONFIG:-${XDG_CONFIG_HOME:-$HOME/.config}/mr2/rover-direct.env}
explicit_overlay=${MR2_ROS_OVERLAY:-}
explicit_node=${MR2_NODE_BIN:-}
if [[ -f $runtime_config ]]; then
  # Written by rover_direct_config.bash for this user; contains paths only.
  source "$runtime_config"
fi
ros_overlay=${explicit_overlay:-${MR2_ROS_OVERLAY:-$repo_root/rover/ros2_ws/install/setup.bash}}
node_bin=${explicit_node:-${MR2_NODE_BIN:-}}
print_runtime=false
launch_args=()
while (($#)); do
  case "$1" in
    --ros-overlay) ros_overlay="${2:?--ros-overlay requires a setup.bash path}"; shift 2 ;;
    --node-bin) node_bin="${2:?--node-bin requires a Node executable}"; shift 2 ;;
    --print-runtime) print_runtime=true; shift ;;
    -h|--help)
      cat <<'EOF'
Usage: scripts/rover_direct_run.bash [--ros-overlay PATH] [--node-bin PATH] [launch arguments]

Load ROS Jazzy and the selected workspace, then run rover_direct.launch.py.
Defaults use the paths saved by rover_direct_config.bash, or the normal
rover/ros2_ws/install/setup.bash. MR2_ROS_OVERLAY and MR2_NODE_BIN override them.
Launch arguments are forwarded, e.g. enable_video_streaming:=false.
--print-runtime validates and prints the Node and overlay paths without starting.
EOF
      exit 0 ;;
    *) launch_args+=("$1"); shift ;;
  esac
done

[[ -f /opt/ros/jazzy/setup.bash ]] || { echo 'ROS Jazzy is missing at /opt/ros/jazzy.' >&2; exit 1; }
[[ -f $ros_overlay ]] || { echo "ROS overlay missing: $ros_overlay. Build it or pass --ros-overlay." >&2; exit 1; }
pinned=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["node"]["version"])' "$repo_root/scripts/setup/versions.json")
case "$(uname -m)" in aarch64) arch=arm64 ;; x86_64) arch=amd64 ;; *) arch=$(uname -m) ;; esac
if [[ -z $node_bin ]]; then
  for candidate in \
    "${MR2_ENV_PREFIX:-$HOME/.local/share/mr2}/toolchains/node-$pinned-$arch/bin/node" \
    "$HOME/.local/share/mr2-jazzy/toolchains/node-$pinned-$arch/bin/node" \
    "${NVM_DIR:-$HOME/.nvm}/versions/node/v$pinned/bin/node"; do
    if [[ -x $candidate ]]; then node_bin=$candidate; break; fi
  done
  node_bin=${node_bin:-$(command -v node || true)}
fi
node_bin=$(command -v "$node_bin" || true)
[[ -n $node_bin && -x $node_bin ]] || { echo 'Pinned Node.js runtime not found; run the environment setup first.' >&2; exit 1; }
[[ $("$node_bin" --version) == "v$pinned" ]] || { echo "Node.js $pinned is required: $node_bin" >&2; exit 1; }
if [[ $print_runtime == true ]]; then
  printf '%s\n%s\n' "$node_bin" "$ros_overlay"
  exit 0
fi

export PATH="$(dirname "$node_bin"):$PATH"
set +u
source /opt/ros/jazzy/setup.bash
source "$ros_overlay"
set -u

params=("node_binary:=$node_bin" "gateway_entrypoint:=$repo_root/base/gateway/index.js")
# Keep the former run script's optional environment settings. Launch defaults
# live in the launch file; explicit command-line arguments take precedence.
for pair in \
  MR2_CAN_IFACE:can_iface MR2_CONTROLLER_SPAWN_DELAY:controller_spawn_delay \
  MR2_CONTROLLER_CONFIG:controller_config MR2_MOTOR_CONFIG:motor_config \
  MR2_HEADLESS:headless MR2_RVIZ_CONFIG:rviz_config MR2_USE_MOCK_SERVOS:use_mock_servos \
  MR2_ENABLE_MANIPULATOR_MODULE:enable_manipulator_module \
  MR2_START_MANIPULATOR_CONTROLLERS_ACTIVE:start_manipulator_controllers_active \
  MR2_ENABLE_AUTONOMOUS_MODULE:enable_autonomous_module MR2_ENABLE_ARUCO:enable_aruco \
  MR2_ARUCO_CAM_TOPIC:aruco_cam_topic MR2_ENABLE_VIDEO_STREAMING:enable_video_streaming \
  MR2_VIDEO_CONFIG:video_config MR2_YOLO_CAM_TOPIC:yolo_cam_topic MR2_YOLO_DEVICE:yolo_device \
  MR2_YOLO_PUBLISH_ANNOTATED:yolo_publish_annotated MR2_YOLO_ANNOTATED_FPS:yolo_annotated_fps \
  MR2_ENABLE_LED:enable_led MR2_LED_CAN_ID:led_can_id \
  MR2_ENABLE_CAMERA_TURRET:enable_camera_turret MR2_CAMERA_TURRET_CAN_ID:camera_turret_can_id \
  MR2_CAMERA_TURRET_INVERT_X:camera_turret_invert_x MR2_CAMERA_TURRET_INVERT_Y:camera_turret_invert_y \
  MR2_ROVER_XBEE_DEVICE:xbee_device MR2_GATEWAY_XBEE_DEVICE:xbee_gateway_device \
  MR2_START_XBEE_SIM:start_xbee_sim MR2_START_GATEWAY:start_gateway MR2_ENSURE_NGINX:ensure_nginx \
  MR2_START_ROVER:start_rover MR2_GATEWAY_HOST:gateway_host MR2_GATEWAY_PORT:gateway_port; do
  variable=${pair%%:*}; argument=${pair#*:}
  if [[ -n ${!variable:-} ]]; then params+=("$argument:=${!variable}"); fi
done
exec ros2 launch mr2_launch rover_direct.launch.py "${params[@]}" "${launch_args[@]}"
