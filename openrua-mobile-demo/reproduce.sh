#!/usr/bin/env bash
set -euo pipefail

project=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(dirname -- "$project")
scripts="$project/scripts"
runs="$project/.openrua/runs/mobile-demo"
sim=("$root/openrua-sim" mobile shell)
mode=${1:-capture}

case "$mode" in
    capture|motion) ;;
    view)
        cloud=${2:-$runs/latest/filtered/left_right_local_world_no_robot_voxel_1cm.ply}
        if [[ ! -f "$cloud" ]]; then
            printf '找不到点云：%s\n请先运行 capture，或给 view 传入 PLY 路径。\n' "$cloud" >&2
            exit 1
        fi
        exec "${sim[@]}" bash "$scripts/view_local_cloud.sh" "$cloud" 1
        ;;
    -h|--help) printf '%s\n' '用法：./reproduce.sh capture | motion | view [PLY]'; exit 0 ;;
    *) printf '未知命令：%s\n' "$mode" >&2; exit 2 ;;
esac

mkdir -p "$runs"
exec 9>"$runs/.lock"
flock -n 9 || { printf '另一个 mobile demo 正在采集或运行底盘实验。\n' >&2; exit 1; }

materials="$root/.cache/openrua/runs/mobile"
if [[ ! -f "$materials/task-info.json" ]]; then
    printf '请先运行 %s/openrua-sim mobile，并等待仿真就绪。\n' "$root" >&2
    exit 1
fi
run=$(mktemp -d "$runs/$(date -u +%Y%m%dT%H%M%SZ)-$mode-XXXXXX")
cp -- "$materials/task-info.json" "$materials/robot/machine.yaml" "$run/"
printf '运行结果：%s\n' "$run"

run_python() {
    local script=$1
    shift
    "${sim[@]}" python3 "$scripts/$script.py" "$@"
}

capture() {
    local script=$1 directory=$2
    if ! run_python "$script" --output-dir "$directory" --timeout 25 >"$directory.log" 2>&1; then
        tail -n 20 "$directory.log" >&2
        return 1
    fi
}

if [[ "$mode" == motion ]]; then
    "${sim[@]}" timeout 10 ros2 topic info --no-daemon /cmd_vel >"$run/cmd_vel.txt"
    if ! grep -qx 'Publisher count: 0' "$run/cmd_vel.txt" ||
       ! grep -qx 'Subscription count: 1' "$run/cmd_vel.txt"; then
        cat "$run/cmd_vel.txt" >&2
        printf '底盘实验需要一个 /cmd_vel 订阅端，并且当前没有其他发布端。\n' >&2
        exit 1
    fi
    capture capture_stereo_world_cloud "$run/initial"
    result=0
    run_python settle_zero_steps --steps 20 --warmup-steps 5 \
        --output "$run/zero_steps.json" >"$run/zero_steps.log" 2>&1 || result=$?
    if (( result != 0 )); then
        printf '零速稳定阶段停止，详情见 %s/zero_steps.json\n' "$run" >&2
        exit "$result"
    fi
    capture capture_stereo_world_cloud "$run/before_rotation"
    run_python base_rotate_checked --degrees 5 --max-angular-speed 0.10 --max-steps 60 \
        --output "$run/rotation.json" >"$run/rotation.log" 2>&1 || result=$?
    capture capture_stereo_world_cloud "$run/after_rotation"
    "${sim[@]}" python3 - "$run/rotation.json" <<'PY'
import json
from pathlib import Path
import sys

report = json.loads(Path(sys.argv[1]).read_text())
final = next((record for record in reversed(report["records"]) if record["kind"] == "final"), {})
print(f"旋转结果：{report['status']} · {report['reason']}")
if final:
    print(f"实测 {final['actual_rotation_deg']:+.3f}°，平移 {final['total_translation_m'] * 1000:.3f} mm")
PY
    exit "$result"
fi

capture capture_stereo_world_cloud "$run/raw"
capture capture_stereo_robot_filtered "$run/filtered"

downsample() {
    local directory=$1 stem=$2
    run_python voxel_downsample_ply "$directory/$stem.ply" "$directory/${stem}_voxel_1cm.ply" \
        --voxel-size 0.01 --capture-metadata "$directory/metadata.json" \
        --metadata "$directory/voxel_1cm_metadata.json" >"$directory/voxel.log"
}
downsample "$run/raw" left_right_local_world
downsample "$run/filtered" left_right_local_world_no_robot

"${sim[@]}" python3 - "$run" <<'PY'
import json
from pathlib import Path
import sys

run = Path(sys.argv[1])
raw = json.loads((run / "raw/metadata.json").read_text())
filtered = json.loads((run / "filtered/metadata.json").read_text())
if raw["common_stamp"] != filtered["common_stamp"]:
    raise SystemExit("两次双目采集的仿真时间不同。保持场景静止后重新采集可比较的点云。")
for name, capture in (("raw", raw), ("filtered", filtered)):
    voxels = json.loads((run / name / "voxel_1cm_metadata.json").read_text())
    print(f"{name}: {capture['fusion']['output_points']:,} 点，1 cm 体素后 {voxels['output']['points']:,} 点")
PY
ln -sfn -- "$run" "$runs/latest"
