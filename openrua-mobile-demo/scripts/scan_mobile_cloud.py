"""Move the local RoboCasa365 base through measured poses and collect RGB-D."""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist

from base_rotate_checked import ARM_JOINTS, Monitor, angle_delta, sample, stamp
from capture_stereo_robot_filtered import write_binary_ply
from voxel_downsample_ply import downsample, read_ply


ROUTE = (
    ("west_center", 1.26, -2.15, 180),
    ("west_south", 1.26, -3.30, 180),
    ("west_north", 1.26, -1.37, 180),
    ("sink_left", 1.90, -1.37, 90),
    ("sink_right", 2.75, -1.30, 90),
    ("east_stove", 2.76, -2.12, 0),
    ("east_fridge", 2.60, -3.17, 0),
    ("aisle_north", 2.42, -3.23, 90),
    ("aisle_west", 2.69, -2.53, 180),
    ("aisle_south", 1.88, -1.58, -90),
)
POS_TOL = 0.055
YAW_TOL = math.radians(4)
VOXEL = 0.01
PLY = "left_right_local_world_no_robot.ply"


def pose(state):
    odom = state["odom"]
    return np.array([odom["x"], odom["y"]]), odom["yaw_rad"]


def advance(node, current, command):
    node.publisher.publish(command)
    if not node.wait_for(lambda: stamp(node.odom) > current["stamp"] + 1e-9, 4):
        raise RuntimeError("odom did not advance after command")
    time = stamp(node.odom)
    if not node.wait_for(lambda: stamp(node.joints) >= time - 1e-9 and stamp(node.wrench) >= time - 1e-9, 3):
        raise RuntimeError("joint and wrench feedback did not reach the odometry stamp")
    return sample(node)


def go_to(node, current, target, heading, trace):
    start, _ = pose(current)
    segment = target - start
    span = float(segment @ segment)
    best = math.inf
    stalled = 0
    settled = 0
    reference = current["joints"]["position"]

    for _ in range(1400):
        position, yaw = pose(current)
        delta = target - position
        distance = np.linalg.norm(delta)
        turn = angle_delta(heading, yaw)
        progress = distance + 0.35 * abs(turn)
        if progress < best - 0.008:
            best, stalled = progress, 0
        else:
            stalled += 1
        if stalled >= 55:
            raise RuntimeError(f"no base progress, remaining {distance:.3f} m and {math.degrees(turn):.1f} deg")

        command = Twist()
        arrived = distance < POS_TOL and abs(turn) < YAW_TOL
        if not arrived:
            # Small normalized commands stall against the model's static friction.
            speed = max(0.28, min(0.68, 1.7 * distance))
            c, s = math.cos(yaw), math.sin(yaw)
            if distance > 0.015:
                command.linear.x = float(speed * (c * delta[0] + s * delta[1]) / distance)
                command.linear.y = float(speed * (-s * delta[0] + c * delta[1]) / distance)
            if abs(turn) > math.radians(2):
                command.angular.z = math.copysign(max(0.10, min(0.48, 1.5 * abs(turn))), turn)
        new = advance(node, current, command)
        point, new_yaw = pose(new)
        along = float(np.clip((point - start) @ segment / span, 0, 1)) if span else 0.0
        excursion = np.linalg.norm(point - (start + along * segment))
        trace.write(json.dumps({"command": [command.linear.x, command.linear.y, command.angular.z],
                               "state": new, "cross_track_m": float(excursion)}) + "\n")
        trace.flush()
        if excursion > 0.24 or np.linalg.norm(point - position) > 0.07:
            raise RuntimeError(f"base deviated from the checked route by {excursion:.3f} m")
        if abs(angle_delta(new_yaw, yaw)) > math.radians(6):
            raise RuntimeError("unexpected per-tick yaw change")
        if new["wrench"]["force_norm"] > 45 or new["wrench"]["torque_norm"] > 10:
            raise RuntimeError("wrist wrench exceeded the scan limit")
        if max(abs(new["joints"]["position"][name] - reference[name]) for name in ARM_JOINTS) > 0.16:
            raise RuntimeError("arm posture changed unexpectedly during base motion")
        current = new
        settled = settled + 1 if arrived else 0
        if settled == 3 and np.linalg.norm(point - target) < POS_TOL and abs(angle_delta(heading, new_yaw)) < YAW_TOL:
            return current
    raise RuntimeError("waypoint step budget exhausted")


def capture(directory):
    script = Path(__file__).with_name("capture_stereo_robot_filtered.py")
    with directory.with_suffix(".log").open("w") as log:
        subprocess.run([sys.executable, str(script), "--output-dir", str(directory), "--timeout", "30"],
                       stdout=log, stderr=subprocess.STDOUT, check=True)
    return json.loads((directory / "metadata.json").read_text())


def merge(run, names):
    vertices = [read_ply(run / name / PLY)[0] for name in names]
    combined, _ = downsample(np.concatenate(vertices), VOXEL)
    baseline, _ = downsample(vertices[0], VOXEL)

    def columns(data, fields):
        return np.column_stack([data[field] for field in fields])

    def voxel_keys(data):
        keys = np.floor(columns(data, "xyz").astype(np.float64) / VOXEL).astype(np.int64)
        return np.ascontiguousarray(keys).view(np.dtype([("x", "i8"), ("y", "i8"), ("z", "i8")])).ravel()

    extra = combined[~np.isin(voxel_keys(combined), voxel_keys(baseline))]
    for name, cloud in (("mobile_expanded_world_1cm.ply", combined), ("mobile_new_coverage_1cm.ply", extra)):
        write_binary_ply(run / name, columns(cloud, "xyz"), columns(cloud, ("red", "green", "blue")),
                         ["RoboCasa365 world frame", "robot masks applied; world-aligned 1 cm voxels"])
    return {"baseline_voxels": len(baseline), "merged_voxels": len(combined), "new_voxels": len(extra)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--resume", action="store_true", help="continue the stopped scan in this episode")
    args = parser.parse_args()
    run = args.output_dir.resolve()
    materials = Path(os.environ["OPENRUA_MATERIALS"])
    task = json.loads((materials.parent / "task-info.json").read_text())
    initial = task.get("init_state", {})
    if (task.get("suite"), task.get("seed"), initial.get("layout_id"), initial.get("style_id")) != ("CloseBlenderLid", 0, 6, 6):
        parser.error("this route is for the local CloseBlenderLid, seed 0, layout 6/style 6 simulation")
    report_path = run / "scan.json"
    route = (("baseline",), *ROUTE)
    if args.resume:
        report = json.loads(report_path.read_text())
        previous = [view["name"] for view in report["views"]]
        if report["task"] != task or previous != [entry[0] for entry in route[:len(previous)]]:
            parser.error("resume requires a matching route from this same episode")
        if len(previous) >= len(route):
            parser.error("all waypoints are already recorded")
    else:
        run.mkdir(parents=True, exist_ok=False)
        report = {"task": task, "views": []}
    report["status"] = "running"
    report.pop("reason", None)
    rclpy.init()
    node = Monitor()
    names = [view["name"] for view in report["views"]]
    trace = (run / "drive.jsonl").open("a")
    try:
        if not node.wait_for(lambda: node.odom is not None and node.joints is not None
                             and node.wrench is not None and node.publisher.get_subscription_count() == 1, 12):
            raise RuntimeError("missing simulation base feedback")
        if any(p.node_name != node.get_name() for p in node.get_publishers_info_by_topic("/cmd_vel")):
            raise RuntimeError("another controller is publishing /cmd_vel")
        current = sample(node)
        xy, _ = pose(current)
        if not args.resume and np.linalg.norm(xy - [0.795, -2.155]) > 0.25:
            raise RuntimeError("the base is outside the start area for this route")
        for name, *waypoint in route[len(names):]:
            if waypoint:
                x, y, yaw = waypoint
                current = go_to(node, current, np.array([x, y]), math.radians(yaw), trace)
            metadata = capture(run / name)
            names.append(name)
            row = {"name": name, "stamp": metadata["common_stamp"], "odom": current["odom"],
                   "points": metadata["fusion"]["output_points"]}
            report["views"].append(row)
            pos, heading = pose(current)
            print(f"{name}: ({pos[0]:.3f}, {pos[1]:.3f}), {math.degrees(heading):.1f}°, {row['points']:,} points", flush=True)
        report["status"] = "complete"
    except (RuntimeError, subprocess.CalledProcessError, KeyboardInterrupt) as error:
        report.update(status="stopped", reason=str(error) or type(error).__name__)
        print(f"Scan stopped: {report['reason']}", file=sys.stderr, flush=True)
    finally:
        trace.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if names:
            report.update(merge(run, names))
        report_path.write_text(json.dumps(report, indent=2) + "\n")
    return 0 if report["status"] == "complete" else 3


if __name__ == "__main__":
    raise SystemExit(main())
