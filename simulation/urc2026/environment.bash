# Source from the training directory. Use load_workspace after any build.
ws=$(realpath ../../rover/ros2_ws)
prefix=${MR2_ENV_PREFIX:-$HOME/.local/share/mr2}
if [[ -f "$prefix/state/dev/env.bash" ]]; then
    source "$prefix/state/dev/env.bash"
else
    source /opt/ros/jazzy/setup.bash
fi

load_workspace() {
    source "$ws/install/local_setup.bash"
    export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
    unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
    mkdir -p state
}
