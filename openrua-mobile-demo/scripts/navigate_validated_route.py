#!/usr/bin/env python3
"""Follow a previously measured kitchen route with odometry feedback.

This is a fixed-scene waypoint follower, not general Nav2. It refuses a start
pose far from its named station and stops on missing feedback or route drift.
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist

from base_rotate_checked import angle_delta, sample, stamp
from scan_mobile_cloud import Monitor, advance, go_to, pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--graph", type=Path, required=True)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--start-station", required=True)
    parser.add_argument("--max-legs", type=int, default=1)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    if not 1 <= args.max_legs <= 10:
        parser.error("max-legs must be 1..10")
    graph = json.loads(args.graph.read_text())
    plan = json.loads(args.plan.read_text())
    route = plan["station_route"]
    nodes = {node["name"]: node for node in graph["nodes"]}
    if args.start_station not in route:
        parser.error("start station absent from plan")
    start_index = route.index(args.start_station)
    destinations = route[start_index + 1:start_index + 1 + args.max_legs]
    if not destinations:
        parser.error("no route legs remain")
    if args.output_dir.exists():
        parser.error("output directory already exists")
    args.output_dir.mkdir(parents=True)
    report_path = args.output_dir / "navigation.json"
    report = {"graph": str(args.graph.resolve()), "plan": str(args.plan.resolve()),
              "start_station": args.start_station, "requested_destinations": destinations,
              "completed_destinations": [], "status": "starting"}

    node = None
    result = 3
    rclpy.init()
    try:
        node = Monitor()
        if not node.wait_for(lambda: node.publisher.get_subscription_count() == 1, 12):
            raise RuntimeError("expected exactly one /cmd_vel subscriber")
        others = [item.node_name for item in node.get_publishers_info_by_topic("/cmd_vel")
                  if item.node_name != node.get_name()]
        if others:
            raise RuntimeError(f"other /cmd_vel publishers: {others}")
        if not node.wait_for(lambda: node.odom is not None and node.joints is not None
                             and node.wrench is not None, 1.5):
            # This simulator advances once per command. A single zero command
            # provides the first synchronized state without moving the base.
            node.publisher.publish(Twist())
            if not node.wait_for(lambda: node.odom is not None and node.joints is not None
                                 and node.wrench is not None, 5):
                raise RuntimeError("no synchronized odom/joints/wrench after zero command")
        current = sample(node)
        xy, yaw = pose(current)
        expected = nodes[args.start_station]
        error_m = float(np.linalg.norm(xy - expected["world_xy"]))
        error_deg = abs(math.degrees(angle_delta(expected["yaw_rad"], yaw)))
        report["start"] = {"measured_xy": xy.tolist(), "measured_yaw_rad": yaw,
                           "expected_xy": expected["world_xy"],
                           "error_m": error_m, "error_deg": error_deg}
        if error_m > 0.10 or error_deg > 7:
            raise RuntimeError("current pose does not match the route's start station")
        report["status"] = "running"
        with (args.output_dir / "drive.jsonl").open("w") as trace:
            for name in destinations:
                goal = nodes[name]
                print(f"navigating to {name}: {goal['world_xy']}", flush=True)
                current = go_to(node, current, np.asarray(goal["world_xy"], dtype=float),
                                float(goal["yaw_rad"]), trace)
                current = advance(node, current, Twist())
                final_xy, final_yaw = pose(current)
                final_error = float(np.linalg.norm(final_xy - goal["world_xy"]))
                final_yaw_error = abs(math.degrees(angle_delta(goal["yaw_rad"], final_yaw)))
                if final_error > 0.055 or final_yaw_error > 4:
                    raise RuntimeError(f"{name} final pose exceeded waypoint tolerance")
                report["completed_destinations"].append({
                    "name": name, "world_xy": final_xy.tolist(),
                    "yaw_deg": math.degrees(final_yaw),
                    "error_m": final_error, "yaw_error_deg": final_yaw_error,
                    "odom_stamp_s": float(current["stamp"])})
                report_path.write_text(json.dumps(report, indent=2) + "\n")
                print(f"arrived {name}: ({final_xy[0]:.3f}, {final_xy[1]:.3f})",
                      flush=True)
        report["status"] = "complete"
        result = 0
    except (Exception, KeyboardInterrupt) as exc:
        report.update(status="stopped", reason=str(exc) or type(exc).__name__)
        print(f"navigation stopped: {report['reason']}", flush=True)
    finally:
        if node is not None:
            previous = stamp(node.odom) if node.odom is not None else -1.0
            node.publisher.publish(Twist())
            if previous >= 0:
                node.wait_for(lambda: node.odom is not None and stamp(node.odom) > previous, 3)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        report_path.write_text(json.dumps(report, indent=2) + "\n")
    return result


if __name__ == "__main__":
    raise SystemExit(main())
