#!/usr/bin/env bash
# Never forward arbitrary launch arguments to the automatic setup path.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
args=()
vision=false
if [[ $# -gt 1 || ( $# == 1 && $1 != --vision ) ]]; then
    echo "Usage: $0 [--vision]" >&2
    exit 2
fi
if [[ ${1:-} == --vision ]]; then
    [[ -f ${MODEL_PATH:-} && -r "$MODEL_PATH" && "$MODEL_PATH" == /* ]] ||
        { echo "Set MODEL_PATH to a readable absolute path." >&2; exit 2; }
    args+=(--vision)
    vision=true
fi
if [[ ! -f .uav/ws/install/setup.bash || ! -x .uav/bin/MicroXRCEAgent ||
      ! -x external/PX4-Autopilot/build/px4_sitl_default/bin/px4 ||
      ! -f external/turtlebot3_simulations/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf ||
      ( $vision == true && ! -f .uav/vision/ready ) ]]; then
    bash scripts/setup.sh "${args[@]}"
fi
source scripts/env.sh
exec ros2 launch uav_tracking_control simulation_bringup.launch.py vision:="$vision" control:=false
