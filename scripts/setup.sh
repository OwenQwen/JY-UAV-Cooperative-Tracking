#!/usr/bin/env bash
# Install and build only. This script must never launch flight processes.
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
cd "$root"
source scripts/bootstrap.bash
mode=sitl
dry=false
jobs=${UAV_JOBS:-2}
[[ $jobs =~ ^[1-9][0-9]*$ ]] || die "UAV_JOBS must be a positive integer."
vision=false
for arg in "$@"; do
    case "$arg" in
        --core) mode=core ;;
        --vision) vision=true ;;
        --dry-run) dry=true ;;
        --ubuntu=*) preview=${arg#*=} ;;
        -h|--help) echo "Usage: $0 [--core] [--vision] [--dry-run [--ubuntu=22.04|24.04]]"; exit 0 ;;
        *) die "Unknown option: $arg" ;;
    esac
done
if "$vision" && [[ $(uname -m) != x86_64 ]]; then
    die "Automatic vision wheels are desktop x86_64 only. Use your JetPack-specific stack."
fi
if [[ -n ${preview:-} ]]; then
    "$dry" || die "--ubuntu is only valid with --dry-run"
    select_platform ubuntu "$preview"
else
    source /etc/os-release
    select_platform "$ID" "$VERSION_ID"
fi
echo "Ubuntu $codename / ROS 2 $distro / $mode / jobs=$jobs"
if [[ $mode == sitl ]]; then
    echo "Gazebo Harmonic + $gz_bridge, PX4 SITL, MicroXRCEAgent"
fi
echo "px4_msgs + infer_track_interfaces + infer_track + uav_tracking_control; vision=$vision"
"$dry" && exit 0
[[ $root != *[[:space:]]* && $root != *:* ]] || die "Use a path without spaces or colons."
[[ -z ${VIRTUAL_ENV:-} && -z ${CONDA_PREFIX:-} ]] || die "Deactivate conda/venv before setup."
state="$root/.uav"
mkdir -p "$state"
if [[ -f "$state/distro" && $(<"$state/distro") != "$distro" ]]; then
    die "Use a separate checkout for each ROS distribution."
fi
echo "$distro" > "$state/distro"
tmp=$(mktemp -d)
trap 'rm -f -- "$tmp/ros2.deb" "$tmp/osrf.gpg" "$tmp/gazebo.list"; rmdir "$tmp"' EXIT
export CMAKE_BUILD_PARALLEL_LEVEL="$jobs"
extra_packages=(python3-tk)  # GUI for docs/ground_demo.py

install_system
source "/opt/ros/$distro/setup.bash"
ws="$state/ws"
checkout "$ws/src/px4_msgs" dependencies.repos px4_msgs
packages=("$ws/src/px4_msgs" "$root/infer_track_interfaces" "$root/infer_track" "$root/uav_tracking_control")
resolve_ros "${packages[@]}"
build_ws "$ws" --base-paths "${packages[@]}" --packages-up-to infer_track uav_tracking_control
ros2 pkg prefix infer_track
ros2 pkg prefix uav_tracking_control
if [[ "$mode" == sitl ]]; then
    px4="$root/external/PX4-Autopilot"
    agent="$root/external/Micro-XRCE-DDS-Agent"
    checkout external/turtlebot3_simulations simulation.repos turtlebot3_simulations
    install_sitl
    ros2 pkg prefix ros_gz_sim
    ros2 pkg prefix ros_gz_bridge
fi
if "$vision"; then
    /usr/bin/python3 -m venv --system-site-packages "$state/vision"
    "$state/vision/bin/python" -m pip install -r requirements-vision.txt 'numpy<2' 'opencv-python<4.12'
    "$state/vision/bin/python" -c 'import torch, ultralytics, cv_bridge, cv2'
    touch "$state/vision/ready"
fi
echo "Ready. In the repository root: source scripts/env.sh"
