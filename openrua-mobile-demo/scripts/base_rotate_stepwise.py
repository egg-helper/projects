#!/usr/bin/env python3
"""Rotate the mobile base in place with odometry-checked single commands.

This script never commands linear velocity and does not use any arm or gripper
interface. It is intended for the paused-clock OpenRUA simulation where each
Twist command advances one control tick.

Dependencies: ROS 2 Humble Python packages (rclpy, geometry_msgs, nav_msgs,
sensor_msgs, geometry_msgs, visualization_msgs).
"""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist, WrenchStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import MarkerArray


def yaw_from_odom(msg: Odometry) -> float:
    q = msg.pose.pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def angle_delta(new: float, old: float) -> float:
    return math.atan2(math.sin(new - old), math.cos(new - old))


def stamp_seconds(msg) -> float:
    stamp = msg.header.stamp
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class Monitor(Node):
    def __init__(self) -> None:
        super().__init__("base_rotate_stepwise_monitor")
        self.odom = None
        self.joints = None
        self.wrench = None
        self.contacts = None
        self.create_subscription(Odometry, "/odom", self._odom, 10)
        self.create_subscription(JointState, "/joint_states", self._joints, 10)
        self.create_subscription(
            WrenchStamped,
            "/franka_robot_state_broadcaster/external_wrench",
            self._wrench,
            10,
        )
        self.create_subscription(MarkerArray, "/display_contacts", self._contacts, 10)
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)

    def _odom(self, msg: Odometry) -> None:
        self.odom = msg

    def _joints(self, msg: JointState) -> None:
        self.joints = msg

    def _wrench(self, msg: WrenchStamped) -> None:
        self.wrench = msg

    def _contacts(self, msg: MarkerArray) -> None:
        self.contacts = msg

    def spin_until(self, predicate, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        return False

    def send(self, angular_z: float) -> None:
        msg = Twist()
        msg.linear.x = 0.0
        msg.linear.y = 0.0
        msg.linear.z = 0.0
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = angular_z
        self.publisher.publish(msg)


def joint_map(msg: JointState):
    return dict(zip(msg.name, msg.position))


def force_norm(msg: WrenchStamped) -> float:
    force = msg.wrench.force
    return math.sqrt(force.x * force.x + force.y * force.y + force.z * force.z)


def pose_dict(msg: Odometry):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    return {
        "stamp": stamp_seconds(msg),
        "x": p.x,
        "y": p.y,
        "z": p.z,
        "yaw_rad": yaw_from_odom(msg),
        "yaw_deg": math.degrees(yaw_from_odom(msg)),
        "quaternion_xyzw": [q.x, q.y, q.z, q.w],
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--degrees", type=float, default=5.0)
    parser.add_argument("--max-step-degrees", type=float, default=0.5)
    parser.add_argument("--max-angular-speed", type=float, default=0.10)
    parser.add_argument("--max-total-drift", type=float, default=0.02)
    parser.add_argument("--max-step-drift", type=float, default=0.008)
    parser.add_argument("--max-joint-drift", type=float, default=0.005)
    parser.add_argument("--max-force-change", type=float, default=20.0)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Monitor()
    records = []
    status = "not_started"
    reason = ""

    def record(kind, **values):
        row = {"kind": kind, **values}
        records.append(row)
        print(json.dumps(row, sort_keys=True), flush=True)

    try:
        if not node.spin_until(
            lambda: node.odom is not None
            and node.joints is not None
            and node.wrench is not None,
            8.0,
        ):
            status, reason = "stopped", "missing initial odom/joint/wrench data"
            return 2
        if not node.spin_until(lambda: node.count_subscribers("/cmd_vel") > 0, 5.0):
            status, reason = "stopped", "no /cmd_vel subscriber"
            return 2

        initial = node.odom
        initial_pose = pose_dict(initial)
        previous_x = initial_pose["x"]
        previous_y = initial_pose["y"]
        previous_yaw = initial_pose["yaw_rad"]
        previous_stamp = initial_pose["stamp"]
        initial_joints = joint_map(node.joints)
        initial_force = force_norm(node.wrench)
        initial_markers = len(node.contacts.markers) if node.contacts is not None else 0
        record(
            "initial",
            pose=initial_pose,
            force_norm=initial_force,
            contact_markers=initial_markers,
            cmd_vel_subscribers=node.count_subscribers("/cmd_vel"),
        )

        target = math.radians(args.degrees)
        tolerance = math.radians(0.08)
        max_step = math.radians(args.max_step_degrees)
        accumulated = 0.0
        effective_dt = 0.05
        no_progress = 0
        status = "running"

        for step in range(1, 80):
            remaining = target - accumulated
            if abs(remaining) <= tolerance:
                status, reason = "completed", "target reached within tolerance"
                break

            desired_step = math.copysign(min(abs(remaining), max_step), remaining)
            omega = desired_step / max(effective_dt, 1e-3)
            omega = max(-args.max_angular_speed, min(args.max_angular_speed, omega))
            before_stamp = previous_stamp
            node.send(omega)
            if not node.spin_until(
                lambda: node.odom is not None
                and stamp_seconds(node.odom) > before_stamp + 1e-9,
                5.0,
            ):
                status, reason = "stopped", "odometry timestamp did not advance after command"
                break

            # A queued zero command explicitly ends each individual step.
            motion_odom = node.odom
            motion_stamp = stamp_seconds(motion_odom)
            node.send(0.0)
            node.spin_until(
                lambda: node.odom is not None
                and stamp_seconds(node.odom) > motion_stamp + 1e-9,
                3.0,
            )
            current = node.odom
            current_pose = pose_dict(current)
            current_yaw = current_pose["yaw_rad"]
            delta = angle_delta(current_yaw, previous_yaw)
            accumulated += delta
            step_drift = math.hypot(
                current_pose["x"] - previous_x, current_pose["y"] - previous_y
            )
            total_drift = math.hypot(
                current_pose["x"] - initial_pose["x"],
                current_pose["y"] - initial_pose["y"],
            )
            current_joints = joint_map(node.joints)
            common = set(initial_joints).intersection(current_joints)
            max_joint_drift = max(
                (abs(current_joints[name] - initial_joints[name]) for name in common),
                default=0.0,
            )
            current_force = force_norm(node.wrench)
            force_change = abs(current_force - initial_force)
            contact_markers = len(node.contacts.markers) if node.contacts is not None else 0
            record(
                "step",
                step=step,
                commanded_angular_z=omega,
                pose=current_pose,
                delta_yaw_rad=delta,
                delta_yaw_deg=math.degrees(delta),
                accumulated_yaw_rad=accumulated,
                accumulated_yaw_deg=math.degrees(accumulated),
                step_translation_m=step_drift,
                total_translation_m=total_drift,
                max_joint_drift_rad=max_joint_drift,
                force_change=force_change,
                contact_markers=contact_markers,
            )

            if abs(delta) > math.radians(args.max_step_degrees * 1.8):
                status, reason = "stopped", "unexpected yaw jump"
                break
            if delta * target <= 0.0 or abs(delta) < math.radians(0.005):
                no_progress += 1
            else:
                no_progress = 0
                effective_dt = min(1.0, max(0.005, abs(delta / omega)))
            if no_progress >= 2:
                status, reason = "stopped", "no reliable yaw progress"
                break
            if step_drift > args.max_step_drift or total_drift > args.max_total_drift:
                status, reason = "stopped", "unexpected base translation"
                break
            if max_joint_drift > args.max_joint_drift:
                status, reason = "stopped", "arm or gripper joint position changed"
                break
            if force_change > args.max_force_change:
                status, reason = "stopped", "large wrist-force change"
                break
            if contact_markers > initial_markers:
                status, reason = "stopped", "new contact marker observed"
                break

            previous_x = current_pose["x"]
            previous_y = current_pose["y"]
            previous_yaw = current_yaw
            previous_stamp = current_pose["stamp"]
        else:
            status, reason = "stopped", "step budget exhausted"

        node.send(0.0)
        final_pose = pose_dict(node.odom)
        record(
            "final",
            status=status,
            reason=reason,
            pose=final_pose,
            actual_rotation_rad=accumulated,
            actual_rotation_deg=math.degrees(accumulated),
            total_translation_m=math.hypot(
                final_pose["x"] - initial_pose["x"],
                final_pose["y"] - initial_pose["y"],
            ),
        )
        return 0 if status == "completed" else 3
    finally:
        try:
            node.send(0.0)
            rclpy.spin_once(node, timeout_sec=0.2)
        except Exception:
            pass
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(
            json.dumps(
                {"status": status, "reason": reason, "records": records},
                indent=2,
                sort_keys=True,
            )
            + "\n"
        )
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
