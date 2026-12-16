#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
set -u
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cloud="${1:-$script_dir/../observations/20261212T043930Z/left_right_local_world.ply}"
stride=${2:-4}
config=${3:-$script_dir/../mobile-cloud.rviz}
topic=${4:-/openrua/local_cloud}
if [[ ! -r "$cloud" ]]; then
    printf '找不到点云：%s\n' "$cloud" >&2
    exit 1
fi
/usr/bin/python3 "$script_dir/view_local_cloud.py" "$cloud" --stride "$stride" --topic "$topic" &
publisher_pid=$!
trap 'kill "$publisher_pid" 2>/dev/null || true; wait "$publisher_pid" 2>/dev/null || true' EXIT
rviz2 -d "$config"
