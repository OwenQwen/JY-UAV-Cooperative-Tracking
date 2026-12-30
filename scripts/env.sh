#!/usr/bin/env bash
# Source in each terminal. Do not install packages from a diagnostic command.
_uav_load() {
    local root distro setup ws
    root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P) || return 1
    if [[ -s "$root/.uav/distro" ]]; then
        distro=$(<"$root/.uav/distro")
    else
        distro=${ROS_DISTRO:-jazzy}
    fi
    if [[ ! "$distro" =~ ^(jazzy|humble)$ || ${ROS_DISTRO:-$distro} != "$distro" ]]; then
        echo "ROS distribution mismatch. Use a clean shell." >&2
        return 1
    fi
    for ws in "/opt/ros/$distro" "$root/.uav/ws/install"; do
        setup="$ws/setup.bash"
        if [[ ! -r "$setup" ]]; then
            echo "Missing $setup. Run bash $root/scripts/setup.sh" >&2
            return 1
        fi
        source "$setup" || return 1
    done
    export PATH="$root/.uav/bin:$PATH"
    export PX4_AUTOPILOT_DIR="$root/external/PX4-Autopilot"
    export JY_TURTLEBOT_MODELS="$root/external/turtlebot3_simulations/turtlebot3_gazebo/models"
    export JY_PX4_BIN="$root/.uav/px4-venv/bin"
    # ROS console scripts use /usr/bin/python3, even with an activated venv.
    local site
    for site in "$root"/.uav/vision/lib/python*/site-packages; do
        if [[ -d "$site" ]]; then
            export PYTHONPATH="$site${PYTHONPATH:+:$PYTHONPATH}"
        fi
    done
}
_uav_load || return 1
unset -f _uav_load
