#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
here=$PWD
if ! command -v xacro >/dev/null; then source /opt/ros/jazzy/setup.bash; fi
source ../../rover/ros2_ws/install/local_setup.bash
cd ../../base/gateway
if [[ ! -d node_modules/serialport ]]; then npm ci --no-audit --no-fund; fi
cd ../../dashboard
if [[ ! -x node_modules/.bin/vite ]]; then npm ci --no-audit --no-fund; fi
export VITE_VIDEO_STREAMS_URL=/video/streams
options=()
if [[ -f "$here/state/vite.config.local.mjs" ]]; then
    options+=(--config "$here/state/vite.config.local.mjs")
fi
node_modules/.bin/vite build --mode training "${options[@]}" --outDir "$here/state/dashboard" --emptyOutDir
if (( ${#options[@]} )); then
    touch "$here/state/dashboard/.local-build"
fi
node "$here/arm-viewer/build.mjs" --dashboard
