#!/usr/bin/env bash
# Source from setup.sh. Never modify the calling user's shell startup files.
die() { echo "ERROR: $*" >&2; exit 1; }

select_platform() {
    case "$1:$2" in
        ubuntu:22.04)
            distro=humble
            codename=jammy
            gz_bridge=ros-humble-ros-gzharmonic
            ros_sha=110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76
            ;;
        ubuntu:24.04)
            distro=jazzy
            codename=noble
            gz_bridge=ros-jazzy-ros-gz
            ros_sha=f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296
            ;;
        *) die "Unsupported OS $1 $2. Use Ubuntu 22.04 or 24.04." ;;
    esac
    [[ -z "${ROS_DISTRO:-}" || "$ROS_DISTRO" == "$distro" ]] ||
        die "ROS_DISTRO=$ROS_DISTRO conflicts with $distro. Use a clean terminal."
}

download() {
    curl -fsSL --proto '=https' --retry 3 -o "$tmp/$1" "$2"
    (cd "$tmp" && echo "$3  $1" | sha256sum -c -)
}

apt_install() {
    "${admin[@]}" apt-get -o Acquire::Retries=3 --no-remove -y install "$@"
}

install_system() {
    admin=()
    if (( EUID != 0 )); then
        command -v sudo >/dev/null || die "Install sudo or use a root container."
        admin=(sudo)
    fi
    if [[ "$mode" == sitl && "$distro" == humble ]] &&
        dpkg-query -W -f='${db:Status-Status}\n' 'ros-humble-ros-gz*' 2>/dev/null |
            grep -qx installed && ! dpkg-query -W -f='${db:Status-Status}' \
            ros-humble-ros-gzharmonic 2>/dev/null | grep -qx installed; then
        die "Humble ros-gz (Fortress) may conflict with Harmonic. Use a clean environment."
    fi
    "${admin[@]}" apt-get -o Acquire::Retries=3 update
    apt_install ca-certificates curl git software-properties-common
    if ! apt-cache show "ros-$distro-ros-base" >/dev/null 2>&1; then
        "${admin[@]}" add-apt-repository -y universe
        download ros2.deb \
            "https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.${codename}_all.deb" \
            "$ros_sha"
        "${admin[@]}" dpkg -i "$tmp/ros2.deb"
    fi
    if [[ "$mode" == sitl ]] && ! apt-cache show gz-harmonic >/dev/null 2>&1; then
        download osrf.gpg https://packages.osrfoundation.org/gazebo.gpg \
            15d0300460e0c9c0efb21fa9770c0bf228988a07d71c4fac985c2161954a25a4
        key=/usr/share/keyrings/gazebo-uav.gpg
        "${admin[@]}" install -m 644 "$tmp/osrf.gpg" "$key"
        echo "deb [signed-by=$key] https://packages.osrfoundation.org/gazebo/ubuntu-stable $codename main" > "$tmp/gazebo.list"
        "${admin[@]}" install -m 644 "$tmp/gazebo.list" /etc/apt/sources.list.d/gazebo-uav.list
    fi
    "${admin[@]}" apt-get -o Acquire::Retries=3 update
    apt_install python3-yaml "ros-$distro-ros-base" python3-colcon-common-extensions \
        python3-rosdep python3-venv python3-pytest python3-dev build-essential cmake \
        "${extra_packages[@]}"
    if [[ "$mode" == sitl ]]; then
        apt_install gz-harmonic "$gz_bridge" ninja-build ccache bc file rsync unzip zip \
            libssl-dev libxml2-dev libxml2-utils libunwind-dev libeigen3-dev \
            libgstreamer-plugins-base1.0-dev gstreamer1.0-plugins-bad gstreamer1.0-plugins-good \
            gstreamer1.0-plugins-ugly gstreamer1.0-libav libimage-exiftool-perl libopencv-dev \
            pkg-config protobuf-compiler libasio-dev libtinyxml2-dev libyaml-cpp-dev \
            libboost-dev python3-pip python3-setuptools python3-wheel
        if [[ "$distro" == jazzy ]]; then apt_install cppzmq-dev; fi
    fi
}

# Only operate on a checkout of the expected origin at the exact manifest revision.
checkout() {
    local path=$1 manifest=$2 name=$3 url rev info
    info=$(/usr/bin/python3 - "$manifest" "$name" <<'PY'
import re
import sys
import yaml
with open(sys.argv[1], encoding="utf-8") as f:
    item = yaml.safe_load(f)["repositories"][sys.argv[2]]
if (item["type"] != "git" or not re.fullmatch(r"https://github.com/[\w.-]+/[\w.-]+\.git", item["url"])
        or not re.fullmatch("[0-9a-f]{40}", item["version"])):
    sys.exit("Expected a GitHub HTTPS URL and a full commit ID")
print(item["url"], item["version"])
PY
    )
    read -r url rev <<< "$info"
    if [[ ! -e "$path" ]]; then
        mkdir -p "$(dirname "$path")"
        local stage
        stage=$(mktemp -d "$path.partial.XXXXXXXX")
        git init -q "$stage"
        git -C "$stage" remote add origin "$url"
        git -C "$stage" fetch --depth 1 origin "$rev"
        git -C "$stage" checkout -q --detach "$rev"
        mv -T "$stage" "$path"
    fi
    [[ -d "$path/.git" && "$(git -C "$path" config --get remote.origin.url)" == "$url" &&
       "$(git -C "$path" rev-parse HEAD)" == "$rev" ]] ||
        die "Unexpected checkout: $path. Back it up or use a fresh clone. Expected $url @ $rev."
}

install_sitl() {
    checkout "$px4" simulation.repos PX4-Autopilot
    checkout "$agent" simulation.repos Micro-XRCE-DDS-Agent
    git -C "$px4" diff --quiet --ignore-submodules=untracked HEAD ||
        die "Refusing to update a modified PX4 checkout."
    git -C "$px4" submodule update --init --recursive --jobs "$jobs"
    # Provide release metadata even in a shallow checkout.
    if ! git -C "$px4" show-ref --quiet --verify refs/tags/v1.16.0; then
        git -C "$px4" fetch --depth=1 origin tag v1.16.0
    fi
    [[ $(git -C "$px4" rev-parse 'v1.16.0^{}') == "$(git -C "$px4" rev-parse HEAD)" ]] ||
        die "Unexpected PX4 tag."
    /usr/bin/python3 -m venv "$state/px4-venv"
    "$state/px4-venv/bin/python" -m pip install -r "$px4/Tools/setup/requirements.txt"
    (unset PYTHONPATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH
     export PATH="$state/px4-venv/bin:$PATH"
     make -C "$px4" -j"$jobs" px4_sitl_default)
    [[ -x "$px4/build/px4_sitl_default/bin/px4" && -f "$px4/build/px4_sitl_default/rootfs/gz_env.sh" ]] ||
        die "PX4 Gazebo support missing. Check gz-harmonic and CMake output."
    (unset CMAKE_PREFIX_PATH AMENT_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
    cmake -S "$agent" -B "$state/agent-build" -DCMAKE_INSTALL_PREFIX="$state/agent" \
        -DCMAKE_INSTALL_LIBDIR=lib
    cmake --build "$state/agent-build" --parallel "$jobs"
    cmake --install "$state/agent-build")
    mkdir -p "$state/bin"
    # Keep the Agent's Fast DDS libraries out of the ROS process.
    cat > "$state/bin/MicroXRCEAgent" <<'WRAPPER'
#!/usr/bin/env bash
prefix="$(cd "$(dirname "$0")/../agent" && pwd)"
export LD_LIBRARY_PATH="$prefix/lib:$prefix/lib64"
exec "$prefix/bin/MicroXRCEAgent" "$@"
WRAPPER
    chmod +x "$state/bin/MicroXRCEAgent"
    [[ -x "$state/agent/bin/MicroXRCEAgent" ]] || die "Agent installation incomplete"
}

resolve_ros() {
    if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
        "${admin[@]}" rosdep init
    fi
    rosdep update --rosdistro "$distro"
    rosdep install --rosdistro "$distro" --from-paths "$@" --ignore-src -y
}

build_ws() {
    local ws=$1
    shift
    (cd "$ws" && colcon build --symlink-install --parallel-workers "$jobs" "$@")
    source "$ws/install/local_setup.bash"
}
