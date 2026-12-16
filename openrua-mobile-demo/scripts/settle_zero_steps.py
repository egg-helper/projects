#!/usr/bin/env python3
"""Advance a paused simulation with zero base Twist commands and log settling.

Only `/cmd_vel` is published, and every component of every Twist is zero. No
arm, gripper, planning, camera-scan, or mapping interface is used.

Dependencies: ROS 2 Humble Python packages (rclpy, geometry_msgs, nav_msgs,
sensor_msgs).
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


ARM_JOINTS = [f"panda_joint{i}" for i in range(1, 8)]
FINGER_JOINTS = ["panda_right_finger_joint1", "panda_right_finger_joint2"]


def stamp(msg) -> float:
    value = msg.header.stamp
    return float(value.sec) + float(value.nanosec) * 1e-9


def yaw(msg: Odometry) -> float:
    q = msg.pose.pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def angle_delta(new: float, old: float) -> float:
    return math.atan2(math.sin(new - old), math.cos(new - old))


def vector_norm(x: float, y: float, z: float) -> float:
    return math.sqrt(x * x + y * y + z * z)


def joint_dict(msg: JointState, values):
    return {name: float(value) for name, value in zip(msg.name, values)}


class Monitor(Node):
    def __init__(self) -> None:
        super().__init__("settle_zero_steps_monitor")
        self.odom = None
        self.joints = None
        self.wrench = None
        self.create_subscription(Odometry, "/odom", self._odom, 10)
        self.create_subscription(JointState, "/joint_states", self._joints, 10)
        self.create_subscription(
            WrenchStamped,
            "/franka_robot_state_broadcaster/external_wrench",
            self._wrench,
            10,
        )
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)

    def _odom(self, msg: Odometry) -> None:
        self.odom = msg

    def _joints(self, msg: JointState) -> None:
        self.joints = msg

    def _wrench(self, msg: WrenchStamped) -> None:
        self.wrench = msg

    def wait_for(self, predicate, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        return False

    def publish_zero(self) -> None:
        self.publisher.publish(Twist())


def snapshot(node: Monitor):
    odom = node.odom
    joints = node.joints
    wrench = node.wrench
    p = odom.pose.pose.position
    q = odom.pose.pose.orientation
    linear = odom.twist.twist.linear
    angular = odom.twist.twist.angular
    force = wrench.wrench.force
    torque = wrench.wrench.torque
    return {
        "stamp": stamp(odom),
        "odom": {
            "x": p.x,
            "y": p.y,
            "z": p.z,
            "yaw_rad": yaw(odom),
            "yaw_deg": math.degrees(yaw(odom)),
            "quaternion_xyzw": [q.x, q.y, q.z, q.w],
            "linear_velocity": [linear.x, linear.y, linear.z],
            "angular_velocity": [angular.x, angular.y, angular.z],
        },
        "joints": {
            "position": joint_dict(joints, joints.position),
            "velocity": joint_dict(joints, joints.velocity),
            "effort": joint_dict(joints, joints.effort),
        },
        "wrench": {
            "force": [force.x, force.y, force.z],
            "torque": [torque.x, torque.y, torque.z],
            "force_norm": vector_norm(force.x, force.y, force.z),
            "torque_norm": vector_norm(torque.x, torque.y, torque.z),
        },
    }


def max_named_delta(current, previous, names):
    available = [name for name in names if name in current and name in previous]
    if not available:
        return 0.0, None
    name = max(available, key=lambda item: abs(current[item] - previous[item]))
    return abs(current[name] - previous[name]), name


def max_named_abs(values, names):
    available = [name for name in names if name in values]
    if not available:
        return 0.0, None
    name = max(available, key=lambda item: abs(values[item]))
    return abs(values[name]), name


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--steps", type=int, default=10)
    parser.add_argument("--warmup-steps", type=int, default=0,
                        help="initial samples to exclude from the drift trend check")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not 0 <= args.warmup_steps < args.steps:
        parser.error("--warmup-steps must be nonnegative and smaller than --steps")

    rclpy.init()
    node = Monitor()
    records = []
    status = "not_started"
    reason = ""

    def add_record(kind, **data):
        row = {"kind": kind, **data}
        records.append(row)
        print(json.dumps(row, sort_keys=True), flush=True)

    try:
        ready = node.wait_for(
            lambda: node.odom is not None
            and node.joints is not None
            and node.wrench is not None,
            8.0,
        )
        if not ready:
            status, reason = "stopped", "missing initial sensor data"
            return 2
        if not node.wait_for(lambda: node.count_subscribers("/cmd_vel") > 0, 5.0):
            status, reason = "stopped", "no /cmd_vel subscriber"
            return 2

        initial = snapshot(node)
        previous = initial
        add_record("initial", sample=initial)
        all_step_delta = []
        arm_delta_history = []
        finger_delta_history = []
        converged_count = 0
        status = "running"

        for step_index in range(1, args.steps + 1):
            previous_stamp = previous["stamp"]
            node.publish_zero()
            if not node.wait_for(
                lambda: node.odom is not None and stamp(node.odom) > previous_stamp + 1e-9,
                5.0,
            ):
                status, reason = "stopped", "odometry timestamp did not advance"
                break
            new_stamp = stamp(node.odom)
            synchronized = node.wait_for(
                lambda: stamp(node.joints) >= new_stamp - 1e-9
                and stamp(node.wrench) >= new_stamp - 1e-9,
                2.0,
            )
            if not synchronized:
                status, reason = "stopped", "joint/wrench samples did not synchronize"
                break

            current = snapshot(node)
            current_pos = current["joints"]["position"]
            previous_pos = previous["joints"]["position"]
            current_vel = current["joints"]["velocity"]
            arm_delta, arm_delta_joint = max_named_delta(
                current_pos, previous_pos, ARM_JOINTS
            )
            finger_delta, finger_delta_joint = max_named_delta(
                current_pos, previous_pos, FINGER_JOINTS
            )
            arm_speed, arm_speed_joint = max_named_abs(current_vel, ARM_JOINTS)
            finger_speed, finger_speed_joint = max_named_abs(current_vel, FINGER_JOINTS)
            dx = current["odom"]["x"] - initial["odom"]["x"]
            dy = current["odom"]["y"] - initial["odom"]["y"]
            translation = math.hypot(dx, dy)
            yaw_change = angle_delta(
                current["odom"]["yaw_rad"], initial["odom"]["yaw_rad"]
            )
            force_change = abs(
                current["wrench"]["force_norm"] - previous["wrench"]["force_norm"]
            )
            torque_change = abs(
                current["wrench"]["torque_norm"] - previous["wrench"]["torque_norm"]
            )
            metric = max(arm_delta, finger_delta)
            all_step_delta.append(metric)
            arm_delta_history.append(arm_delta)
            finger_delta_history.append(finger_delta)
            metrics = {
                "arm_max_step_delta_rad": arm_delta,
                "arm_max_step_delta_joint": arm_delta_joint,
                "finger_max_step_delta_rad": finger_delta,
                "finger_max_step_delta_joint": finger_delta_joint,
                "arm_max_abs_velocity": arm_speed,
                "arm_max_abs_velocity_joint": arm_speed_joint,
                "finger_max_abs_velocity": finger_speed,
                "finger_max_abs_velocity_joint": finger_speed_joint,
                "base_translation_from_initial_m": translation,
                "base_yaw_from_initial_rad": yaw_change,
                "base_yaw_from_initial_deg": math.degrees(yaw_change),
                "force_norm_step_change": force_change,
                "torque_norm_step_change": torque_change,
            }
            add_record("step", step=step_index, sample=current, metrics=metrics)

            if translation > 0.002:
                status, reason = "stopped", "unexpected base translation on zero command"
                break
            if abs(yaw_change) > math.radians(0.05):
                status, reason = "stopped", "unexpected base rotation on zero command"
                break
            if arm_delta > 0.10 or finger_delta > 0.05:
                status, reason = "stopped", "abrupt joint-position change"
                break
            if current["wrench"]["force_norm"] > 50.0 or force_change > 20.0:
                status, reason = "stopped", "abnormal wrist-force change"
                break
            if current["wrench"]["torque_norm"] > 10.0 or torque_change > 5.0:
                status, reason = "stopped", "abnormal wrist-torque change"
                break

            arm_settled = arm_delta < 1e-4 and arm_speed < 1e-3
            fingers_settled = finger_delta < 5e-4 and finger_speed < 5e-3
            if arm_settled and fingers_settled:
                converged_count += 1
            else:
                converged_count = 0
            if converged_count >= 2:
                status, reason = "converged", "two consecutive settled samples"
                previous = current
                break

            # Stop when three recent joint increments fail to decrease and remain
            # materially nonzero. This avoids advancing a continuously drifting scene.
            if len(all_step_delta) >= max(4, args.warmup_steps + 3):
                recent = all_step_delta[-3:]
                if min(recent) > 1e-3 and recent[-1] >= recent[0] * 0.95:
                    status, reason = "stopped", "joint drift is not decreasing"
                    previous = current
                    break

            previous = current
        else:
            status, reason = "step_limit", "maximum zero-command steps reached"

        add_record(
            "final",
            status=status,
            reason=reason,
            steps_completed=len(arm_delta_history),
            arm_delta_history_rad=arm_delta_history,
            finger_delta_history_rad=finger_delta_history,
            final_sample=previous,
        )
        return 0 if status == "converged" else 3
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(
            json.dumps(
                {"status": status, "reason": reason, "max_steps": args.steps,
                 "warmup_steps": args.warmup_steps, "records": records},
                indent=2,
                sort_keys=True,
            )
            + "\n"
        )
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
