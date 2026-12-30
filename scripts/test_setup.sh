#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
unset ROS_DISTRO
for f in scripts/*.sh scripts/*.bash; do bash -n "$f"; done
bash scripts/setup.sh --dry-run --ubuntu=22.04 | grep -F ros-humble-ros-gzharmonic
bash scripts/setup.sh --dry-run --ubuntu=24.04 | grep -F ros-jazzy-ros-gz
output=$(bash scripts/setup.sh --core --dry-run --ubuntu=24.04)
[[ $output == *core* && $output != *gz-harmonic* && $output != *ros-jazzy-ros-gz* ]]
reject() {
    if "$@" 2>/dev/null; then echo "Expected failure: $*" >&2; exit 1; fi
}
reject bash scripts/setup.sh --dry-run --ubuntu=20.04
reject bash scripts/setup.sh --ubuntu=24.04
reject bash scripts/setup.sh --invalid
reject env ROS_DISTRO=humble bash scripts/setup.sh --dry-run --ubuntu=24.04
reject env UAV_JOBS=0 bash scripts/setup.sh --dry-run --ubuntu=24.04
echo "Platform checks passed"
reject env MODEL_PATH= bash scripts/sim.sh --vision
reject bash scripts/sim.sh --control
