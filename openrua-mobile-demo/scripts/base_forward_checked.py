#!/usr/bin/env python3
"""Move the OpenRUA mobile base forward once, closed-loop on odometry.

This is intentionally narrow: it publishes only ``/cmd_vel``, begins with one
zero command when the paused simulator has not produced an odometry sample,
and exits without motion if the command subscriber or odometry is missing.

Dependencies: ROS 2 Humble Python packages (rclpy, geometry_msgs, nav_msgs).
Machine assumptions: /cmd_vel is body-frame Twist, /odom is world-frame base
odometry, and one command advances one simulator tick (see /robot/machine.yaml).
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


def pose(msg: Odometry) -> dict[str, float | list[float]]:
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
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


def stamp(msg: Odometry) -> float:
    value = msg.header.stamp
    return float(value.sec) + float(value.nanosec) * 1e-9


class Driver(Node):
    def __init__(self) -> None:
        super().__init__("base_forward_checked")
        self.odom: Odometry | None = None
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = msg

    def wait_for(self, predicate, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        return False

    def advance(self, command: Twist, previous_stamp: float, timeout_s: float = 4.0) -> bool:
        self.publisher.publish(command)
        return self.wait_for(
            lambda: self.odom is not None and stamp(self.odom) > previous_stamp + 1e-9,
            timeout_s,
        )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--distance", type=float, default=0.10)
    parser.add_argument("--speed", type=float, default=0.28)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not 0.02 <= args.distance <= 0.15:
        parser.error("distance must be between 0.02 and 0.15 m")
    if not 0.05 <= args.speed <= 0.30:
        parser.error("speed must be between 0.05 and 0.30")

    report: dict[str, object] = {
        "requested_distance_m": args.distance,
        "command_linear_x": args.speed,
        "status": "not_started",
    }
    rclpy.init()
    node = Driver()
    result = 2
    try:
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

        if not node.wait_for(lambda: node.odom is not None, 2.0):
            zero = Twist()
            node.publisher.publish(zero)
            if not node.wait_for(lambda: node.odom is not None, 4.0):
                report.update(status="not_moved", reason="no /odom after one zero command")
                return result

        assert node.odom is not None
        initial_msg = node.odom
        initial = pose(initial_msg)
        initial_stamp = stamp(initial_msg)
        report["before"] = {"stamp_s": initial_stamp, **initial}
        yaw0 = float(initial["yaw_rad"])
        x0 = float(initial["x_m"])
        y0 = float(initial["y_m"])
        forward = (math.cos(yaw0), math.sin(yaw0))
        left = (-math.sin(yaw0), math.cos(yaw0))

        command = Twist()
        command.linear.x = args.speed
        last_stamp = initial_stamp
        previous_xy = (x0, y0)
        steps = 0
        no_progress = 0
        reason = "step budget exhausted"
        status = "stopped"
        for steps in range(1, 901):
            if not node.advance(command, last_stamp):
                reason = "odometry did not advance after a drive command"
                break
            assert node.odom is not None
            last_stamp = stamp(node.odom)
            current = pose(node.odom)
            x = float(current["x_m"])
            y = float(current["y_m"])
            dx, dy = x - x0, y - y0
            along = dx * forward[0] + dy * forward[1]
            cross = dx * left[0] + dy * left[1]
            total = math.hypot(dx, dy)
            per_step = math.hypot(x - previous_xy[0], y - previous_xy[1])
            yaw_delta = math.atan2(
                math.sin(float(current["yaw_rad"]) - yaw0),
                math.cos(float(current["yaw_rad"]) - yaw0),
            )
            previous_xy = (x, y)
            no_progress = no_progress + 1 if per_step < 1e-5 else 0

            if along >= args.distance - 0.002:
                status, reason = "complete", "target displacement reached"
                break
            if per_step > 0.02:
                reason = f"unexpected per-step displacement: {per_step:.4f} m"
                break
            if abs(cross) > 0.03:
                reason = f"cross-track limit exceeded: {cross:.4f} m"
                break
            if abs(yaw_delta) > math.radians(5.0):
                reason = f"yaw limit exceeded: {math.degrees(yaw_delta):.3f} deg"
                break
            if total > args.distance + 0.02:
                reason = f"total displacement limit exceeded: {total:.4f} m"
                break
            if along < -0.01:
                reason = f"base moved backward unexpectedly: {along:.4f} m"
                break
            if no_progress >= 80:
                reason = "no measurable forward progress for 80 commands"
                break

        zero = Twist()
        stop_stamp = last_stamp
        if not node.advance(zero, stop_stamp):
            report["stop_feedback"] = "no newer odometry after zero command"
        assert node.odom is not None
        final = pose(node.odom)
        x1, y1 = float(final["x_m"]), float(final["y_m"])
        dx, dy = x1 - x0, y1 - y0
        yaw_delta = math.atan2(
            math.sin(float(final["yaw_rad"]) - yaw0),
            math.cos(float(final["yaw_rad"]) - yaw0),
        )
        report.update(
            status=status,
            reason=reason,
            commands=steps,
            after={"stamp_s": stamp(node.odom), **final},
            measured={
                "world_dx_m": dx,
                "world_dy_m": dy,
                "forward_m": dx * forward[0] + dy * forward[1],
                "left_m": dx * left[0] + dy * left[1],
                "planar_distance_m": math.hypot(dx, dy),
                "yaw_delta_rad": yaw_delta,
                "yaw_delta_deg": math.degrees(yaw_delta),
            },
        )
        result = 0 if status == "complete" else 3
        return result
    finally:
        report["recorded_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
        encoded = json.dumps(report, indent=2, sort_keys=True) + "\n"
        print(encoded, end="", flush=True)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(encoded)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
