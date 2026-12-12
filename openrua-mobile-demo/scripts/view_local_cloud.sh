#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
set -u
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cloud="${1:-$script_dir/../observations/20261212T043930Z/left_right_local_world.ply}"
/usr/bin/python3 "$script_dir/view_local_cloud.py" "$cloud" --stride 4 &
publisher_pid=$!
trap 'kill "$publisher_pid" 2>/dev/null || true' EXIT
echo 'In RViz: set Fixed Frame to world; Add > PointCloud2; choose /openrua/local_cloud.'
rviz2 -f world
