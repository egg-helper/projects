#!/usr/bin/env python3
"""Back the paused-simulation base by a short measured distance.

Each nonzero /cmd_vel publication is followed by a strictly newer /odom
sample before another command can be sent.  Linear y and every angular field
remain zero.  The caller supplies the read-only initial pose and timestamp so
the first odometry sample can be the response to the first drive command.
"""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def odom_stamp(message: Odometry) -> float:
    stamp = message.header.stamp
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def odom_pose(message: Odometry) -> dict[str, float | list[float]]:
    p = message.pose.pose.position
    q = message.pose.pose.orientation
    yaw = math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )
    return {
        "x_m": float(p.x),
        "y_m": float(p.y),
        "z_m": float(p.z),
        "yaw_rad": yaw,
        "yaw_deg": math.degrees(yaw),
        "quaternion_xyzw": [float(q.x), float(q.y), float(q.z), float(q.w)],
    }


class Driver(Node):
    def __init__(self) -> None:
        super().__init__("base_backward_once")
        self.odom: Odometry | None = None
        self.create_subscription(Odometry, "/odom", self._odom, 10)
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)

    def _odom(self, message: Odometry) -> None:
        self.odom = message

    def wait_for(self, predicate, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        return False

    def publish_and_read(self, command: Twist, after_stamp: float) -> bool:
        self.publisher.publish(command)
        return self.wait_for(
            lambda: self.odom is not None
            and odom_stamp(self.odom) > after_stamp + 1e-9,
            4.0,
        )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--initial-x", type=float, required=True)
    parser.add_argument("--initial-y", type=float, required=True)
    parser.add_argument("--initial-yaw", type=float, required=True)
    parser.add_argument("--initial-stamp", type=float, required=True)
    parser.add_argument("--distance", type=float, default=0.03)
    parser.add_argument("--speed", type=float, default=0.28)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not 0.005 <= args.distance <= 0.05:
        parser.error("distance must be between 0.005 and 0.05 m")
    if not 0.05 <= args.speed <= 0.30:
        parser.error("speed must be between 0.05 and 0.30")

    before = {
        "stamp_s": args.initial_stamp,
        "x_m": args.initial_x,
        "y_m": args.initial_y,
        "yaw_rad": args.initial_yaw,
        "yaw_deg": math.degrees(args.initial_yaw),
    }
    report: dict[str, object] = {
        "status": "not_started",
        "requested_backward_m": args.distance,
        "command_linear_x": -args.speed,
        "before": before,
    }
    node: Driver | None = None
    drive_sent = False
    zero_sent = False
    result = 2
    rclpy.init()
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
        backward = (-math.cos(args.initial_yaw), -math.sin(args.initial_yaw))
        left = (-math.sin(args.initial_yaw), math.cos(args.initial_yaw))
        last_stamp = args.initial_stamp
        previous = (args.initial_x, args.initial_y)
        last_pose = before
        reason = "command budget exhausted"
        status = "stopped"
        steps = 0

        for steps in range(1, 301):
            drive_sent = True
            if not node.publish_and_read(drive, last_stamp):
                reason = "no newer odometry after drive command"
                break
            assert node.odom is not None
            last_stamp = odom_stamp(node.odom)
            last_pose = {"stamp_s": last_stamp, **odom_pose(node.odom)}
            x, y = float(last_pose["x_m"]), float(last_pose["y_m"])
            dx, dy = x - args.initial_x, y - args.initial_y
            backward_m = dx * backward[0] + dy * backward[1]
            left_m = dx * left[0] + dy * left[1]
            step_distance = math.hypot(x - previous[0], y - previous[1])
            step_backward = (x - previous[0]) * backward[0] + (y - previous[1]) * backward[1]
            yaw_delta = math.atan2(
                math.sin(float(last_pose["yaw_rad"]) - args.initial_yaw),
                math.cos(float(last_pose["yaw_rad"]) - args.initial_yaw),
            )
            previous = (x, y)

            if backward_m >= args.distance:
                status, reason = "complete", "target backward displacement reached"
                break
            if step_backward <= 1e-6:
                reason = f"no backward progress after command {steps}"
                break
            if step_distance > 0.01:
                reason = f"unexpected per-command displacement: {step_distance:.6f} m"
                break
            if abs(left_m) > 0.005:
                reason = f"cross-track limit exceeded: {left_m:.6f} m"
                break
            if abs(yaw_delta) > math.radians(1.0):
                reason = f"yaw drift limit exceeded: {math.degrees(yaw_delta):.6f} deg"
                break

        zero_sent = True
        if not node.publish_and_read(zero, last_stamp):
            report["stop_feedback"] = "no newer odometry after zero command"
        elif node.odom is not None:
            last_stamp = odom_stamp(node.odom)
            last_pose = {"stamp_s": last_stamp, **odom_pose(node.odom)}

        x1, y1 = float(last_pose["x_m"]), float(last_pose["y_m"])
        dx, dy = x1 - args.initial_x, y1 - args.initial_y
        backward_m = dx * backward[0] + dy * backward[1]
        left_m = dx * left[0] + dy * left[1]
        yaw_delta = math.atan2(
            math.sin(float(last_pose["yaw_rad"]) - args.initial_yaw),
            math.cos(float(last_pose["yaw_rad"]) - args.initial_yaw),
        )
        report.update(
            status=status,
            reason=reason,
            drive_commands=steps,
            after=last_pose,
            measured={
                "world_dx_m": dx,
                "world_dy_m": dy,
                "backward_m": backward_m,
                "left_m": left_m,
                "planar_distance_m": math.hypot(dx, dy),
                "yaw_delta_rad": yaw_delta,
                "yaw_delta_deg": math.degrees(yaw_delta),
            },
        )
        result = 0 if status == "complete" else 3
        return result
    finally:
        if node is not None and drive_sent and not zero_sent:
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
