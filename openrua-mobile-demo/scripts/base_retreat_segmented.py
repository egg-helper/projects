#!/usr/bin/env python3
"""Retreat the base toward a world-x target in stop-and-check segments.

Each nonzero command is followed by a newer odometry sample.  Each segment is
ended by a zero command and another odometry sample.  The only nonzero command
field is body-frame linear.x, directed backward.
"""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist

from base_backward_once import Driver, odom_pose, odom_stamp


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--initial-x", type=float, required=True)
    parser.add_argument("--initial-y", type=float, required=True)
    parser.add_argument("--initial-yaw", type=float, required=True)
    parser.add_argument("--initial-stamp", type=float, required=True)
    parser.add_argument("--target-x", type=float, default=1.20)
    parser.add_argument("--segment", type=float, default=0.095)
    parser.add_argument("--speed", type=float, default=0.28)
    parser.add_argument("--cross-limit", type=float, default=0.03)
    parser.add_argument("--yaw-limit-deg", type=float, default=1.0)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not args.initial_x < args.target_x:
        parser.error("target-x must be greater than initial-x")
    if not 0.02 <= args.segment <= 0.095:
        parser.error("segment must be between 0.02 and 0.095 m")
    if not 0.05 <= args.speed <= 0.30:
        parser.error("speed must be between 0.05 and 0.30")

    backward = (-math.cos(args.initial_yaw), -math.sin(args.initial_yaw))
    left = (-math.sin(args.initial_yaw), math.cos(args.initial_yaw))
    if backward[0] < 0.95:
        parser.error("body backward is not sufficiently aligned with world +x")

    before = {
        "stamp_s": args.initial_stamp,
        "x_m": args.initial_x,
        "y_m": args.initial_y,
        "yaw_rad": args.initial_yaw,
        "yaw_deg": math.degrees(args.initial_yaw),
    }
    report: dict[str, object] = {
        "status": "not_started",
        "target_world_x_m": args.target_x,
        "segment_target_max_m": args.segment,
        "command_linear_x": -args.speed,
        "cross_track_limit_m": args.cross_limit,
        "yaw_limit_deg": args.yaw_limit_deg,
        "before": before,
        "segments": [],
    }
    rclpy.init()
    node: Driver | None = None
    drive_active = False
    result = 2
    try:
        node = Driver()
        if not node.wait_for(lambda: node.publisher.get_subscription_count() > 0, 5.0):
            report.update(status="not_moved", reason="no /cmd_vel subscriber")
            return result
        other_publishers = [
            endpoint
            for endpoint in node.get_publishers_info_by_topic("/cmd_vel")
            if endpoint.node_name != node.get_name()
        ]
        if other_publishers:
            names = sorted({f"{p.node_namespace}/{p.node_name}" for p in other_publishers})
            report.update(status="not_moved", reason=f"other /cmd_vel publisher(s): {names}")
            return result

        drive = Twist()
        drive.linear.x = -args.speed
        zero = Twist()
        last_stamp = args.initial_stamp
        current = before
        reason = "segment budget exhausted"
        status = "stopped"
        stop_all = False

        for segment_index in range(1, 11):
            sx, sy = float(current["x_m"]), float(current["y_m"])
            segment_goal_x = min(args.target_x, sx + args.segment)
            segment_before = dict(current)
            command_count = 0
            segment_reason = "command budget exhausted"

            for command_count in range(1, 501):
                drive_active = True
                if not node.publish_and_read(drive, last_stamp):
                    segment_reason = "no newer odometry after drive command"
                    stop_all = True
                    break
                drive_active = False
                assert node.odom is not None
                last_stamp = odom_stamp(node.odom)
                current = {"stamp_s": last_stamp, **odom_pose(node.odom)}
                x, y = float(current["x_m"]), float(current["y_m"])
                step_dx = x - sx if command_count == 1 else x - previous_x
                step_dy = y - sy if command_count == 1 else y - previous_y
                previous_x, previous_y = x, y
                total_dx = x - args.initial_x
                total_dy = y - args.initial_y
                step_backward = step_dx * backward[0] + step_dy * backward[1]
                cross_track = total_dx * left[0] + total_dy * left[1]
                yaw_delta = math.atan2(
                    math.sin(float(current["yaw_rad"]) - args.initial_yaw),
                    math.cos(float(current["yaw_rad"]) - args.initial_yaw),
                )

                if x >= segment_goal_x:
                    segment_reason = "segment x target reached"
                    break
                if step_backward <= 1e-6:
                    segment_reason = f"no backward progress after command {command_count}"
                    stop_all = True
                    break
                if math.hypot(step_dx, step_dy) > 0.01:
                    segment_reason = "unexpected per-command displacement"
                    stop_all = True
                    break
                if abs(cross_track) > args.cross_limit:
                    segment_reason = f"cross-track limit exceeded: {cross_track:.6f} m"
                    stop_all = True
                    break
                if abs(yaw_delta) > math.radians(args.yaw_limit_deg):
                    segment_reason = f"yaw drift limit exceeded: {math.degrees(yaw_delta):.6f} deg"
                    stop_all = True
                    break

            drive_active = True
            stop_feedback = node.publish_and_read(zero, last_stamp)
            drive_active = False
            if stop_feedback and node.odom is not None:
                last_stamp = odom_stamp(node.odom)
                current = {"stamp_s": last_stamp, **odom_pose(node.odom)}

            ex, ey = float(current["x_m"]), float(current["y_m"])
            segment_dx, segment_dy = ex - sx, ey - sy
            segment_distance = math.hypot(segment_dx, segment_dy)
            total_dx, total_dy = ex - args.initial_x, ey - args.initial_y
            cross_track = total_dx * left[0] + total_dy * left[1]
            yaw_delta = math.atan2(
                math.sin(float(current["yaw_rad"]) - args.initial_yaw),
                math.cos(float(current["yaw_rad"]) - args.initial_yaw),
            )
            segment_record = {
                "index": segment_index,
                "goal_world_x_m": segment_goal_x,
                "drive_commands": command_count,
                "before": segment_before,
                "after_zero": current,
                "world_dx_m": segment_dx,
                "world_dy_m": segment_dy,
                "planar_distance_m": segment_distance,
                "reason": segment_reason,
                "zero_feedback_received": stop_feedback,
            }
            report["segments"].append(segment_record)

            if not stop_feedback:
                reason = "no newer odometry after segment zero command"
                break
            if segment_distance > 0.10:
                reason = f"segment exceeded 0.10 m: {segment_distance:.6f} m"
                break
            if abs(cross_track) > args.cross_limit:
                reason = f"cross-track limit exceeded after zero: {cross_track:.6f} m"
                break
            if abs(yaw_delta) > math.radians(args.yaw_limit_deg):
                reason = f"yaw drift limit exceeded after zero: {math.degrees(yaw_delta):.6f} deg"
                break
            if stop_all:
                reason = segment_reason
                break
            if ex >= args.target_x:
                status = "complete"
                reason = "target world x reached"
                break

        x1, y1 = float(current["x_m"]), float(current["y_m"])
        dx, dy = x1 - args.initial_x, y1 - args.initial_y
        yaw_delta = math.atan2(
            math.sin(float(current["yaw_rad"]) - args.initial_yaw),
            math.cos(float(current["yaw_rad"]) - args.initial_yaw),
        )
        report.update(
            status=status,
            reason=reason,
            after=current,
            measured={
                "world_dx_m": dx,
                "world_dy_m": dy,
                "backward_m": dx * backward[0] + dy * backward[1],
                "left_m": dx * left[0] + dy * left[1],
                "planar_distance_m": math.hypot(dx, dy),
                "yaw_delta_rad": yaw_delta,
                "yaw_delta_deg": math.degrees(yaw_delta),
            },
        )
        result = 0 if status == "complete" else 3
        return result
    finally:
        if node is not None and drive_active:
            node.publisher.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.2)
            report["emergency_zero_published"] = True
        report["recorded_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
        encoded = json.dumps(report, indent=2, sort_keys=True) + "\n"
        print(encoded, end="", flush=True)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(encoded)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
