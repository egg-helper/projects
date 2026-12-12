#!/usr/bin/env python3
"""Rotate the base in small single-tick steps with safety checks and JSON log.

Only `/cmd_vel` is published. Linear velocity is always exactly zero. The
script does not call arm, gripper, planning, or mapping interfaces. Each
angular command advances one control tick on the paused OpenRUA simulation;
the next command is sent only after synchronized odometry, joint-state, and
wrench samples pass the checks.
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


def norm3(x: float, y: float, z: float) -> float:
    return math.sqrt(x * x + y * y + z * z)


def named(values, names):
    return {name: float(value) for name, value in zip(names, values)}


class Monitor(Node):
    def __init__(self) -> None:
        super().__init__("base_rotate_checked_monitor")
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

    def command_rotation(self, angular_z: float) -> None:
        command = Twist()
        command.linear.x = 0.0
        command.linear.y = 0.0
        command.linear.z = 0.0
        command.angular.x = 0.0
        command.angular.y = 0.0
        command.angular.z = angular_z
        self.publisher.publish(command)


def sample(node: Monitor):
    odom = node.odom
    joints = node.joints
    wrench = node.wrench
    position = odom.pose.pose.position
    orientation = odom.pose.pose.orientation
    linear = odom.twist.twist.linear
    angular = odom.twist.twist.angular
    force = wrench.wrench.force
    torque = wrench.wrench.torque
    return {
        "stamp": stamp(odom),
        "odom": {
            "x": position.x,
            "y": position.y,
            "z": position.z,
            "yaw_rad": yaw(odom),
            "yaw_deg": math.degrees(yaw(odom)),
            "quaternion_xyzw": [
                orientation.x,
                orientation.y,
                orientation.z,
                orientation.w,
            ],
            "linear_velocity": [linear.x, linear.y, linear.z],
            "angular_velocity": [angular.x, angular.y, angular.z],
        },
        "joints": {
            "position": named(joints.position, joints.name),
            "velocity": named(joints.velocity, joints.name),
            "effort": named(joints.effort, joints.name),
        },
        "wrench": {
            "force": [force.x, force.y, force.z],
            "torque": [torque.x, torque.y, torque.z],
            "force_norm": norm3(force.x, force.y, force.z),
            "torque_norm": norm3(torque.x, torque.y, torque.z),
        },
    }


def largest_delta(current, previous, names):
    available = [name for name in names if name in current and name in previous]
    if not available:
        return 0.0, None
    joint = max(available, key=lambda name: abs(current[name] - previous[name]))
    return abs(current[joint] - previous[joint]), joint


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--degrees", type=float, default=5.0)
    parser.add_argument("--max-angular-speed", type=float, default=0.10)
    parser.add_argument("--max-steps", type=int, default=60)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Monitor()
    records = []
    status = "not_started"
    reason = ""

    def record(kind, **data):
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

        initial = sample(node)
        previous = initial
        target = math.radians(args.degrees)
        direction = 1.0 if target >= 0.0 else -1.0
        accumulated = 0.0
        response_gain = 0.02  # radians of yaw per rad/s command, updated online
        no_progress = 0
        arm_initial = initial["joints"]["position"]
        record("initial", target_degrees=args.degrees, sample=initial)
        status = "running"

        for step_index in range(1, args.max_steps + 1):
            remaining = target - accumulated
            if abs(remaining) <= math.radians(0.08):
                status, reason = "completed", "target reached within 0.08 degree"
                break

            desired_step = min(math.radians(0.45), abs(remaining) * 0.65)
            omega = desired_step / max(response_gain, 0.002)
            omega = direction * min(args.max_angular_speed, max(0.01, omega))
            previous_stamp = previous["stamp"]
            node.command_rotation(omega)
            if not node.wait_for(
                lambda: node.odom is not None and stamp(node.odom) > previous_stamp + 1e-9,
                5.0,
            ):
                status, reason = "stopped", "odometry timestamp did not advance"
                break
            new_stamp = stamp(node.odom)
            if not node.wait_for(
                lambda: stamp(node.joints) >= new_stamp - 1e-9
                and stamp(node.wrench) >= new_stamp - 1e-9,
                2.0,
            ):
                status, reason = "stopped", "joint/wrench samples did not synchronize"
                break

            current = sample(node)
            delta_yaw = angle_delta(
                current["odom"]["yaw_rad"], previous["odom"]["yaw_rad"]
            )
            accumulated += delta_yaw
            step_translation = math.hypot(
                current["odom"]["x"] - previous["odom"]["x"],
                current["odom"]["y"] - previous["odom"]["y"],
            )
            total_translation = math.hypot(
                current["odom"]["x"] - initial["odom"]["x"],
                current["odom"]["y"] - initial["odom"]["y"],
            )
            arm_step, arm_step_joint = largest_delta(
                current["joints"]["position"],
                previous["joints"]["position"],
                ARM_JOINTS,
            )
            finger_step, finger_step_joint = largest_delta(
                current["joints"]["position"],
                previous["joints"]["position"],
                FINGER_JOINTS,
            )
            arm_total, arm_total_joint = largest_delta(
                current["joints"]["position"], arm_initial, ARM_JOINTS
            )
            force_change = abs(
                current["wrench"]["force_norm"] - previous["wrench"]["force_norm"]
            )
            torque_change = abs(
                current["wrench"]["torque_norm"] - previous["wrench"]["torque_norm"]
            )
            metrics = {
                "commanded_angular_z": omega,
                "delta_yaw_rad": delta_yaw,
                "delta_yaw_deg": math.degrees(delta_yaw),
                "accumulated_yaw_rad": accumulated,
                "accumulated_yaw_deg": math.degrees(accumulated),
                "remaining_yaw_deg": math.degrees(target - accumulated),
                "step_translation_m": step_translation,
                "total_translation_m": total_translation,
                "arm_max_step_delta_rad": arm_step,
                "arm_max_step_delta_joint": arm_step_joint,
                "arm_max_total_delta_rad": arm_total,
                "arm_max_total_delta_joint": arm_total_joint,
                "finger_max_step_delta_rad": finger_step,
                "finger_max_step_delta_joint": finger_step_joint,
                "force_norm_step_change": force_change,
                "torque_norm_step_change": torque_change,
            }
            record("step", step=step_index, sample=current, metrics=metrics)

            if abs(delta_yaw) > math.radians(0.75):
                status, reason = "stopped", "unexpected yaw jump"
                previous = current
                break
            if delta_yaw * direction <= math.radians(0.002):
                no_progress += 1
            else:
                no_progress = 0
                observed_gain = abs(delta_yaw / omega)
                response_gain = 0.5 * response_gain + 0.5 * observed_gain
            if no_progress >= 2:
                status, reason = "stopped", "no reliable yaw progress"
                previous = current
                break
            if step_translation > 0.001 or total_translation > 0.005:
                status, reason = "stopped", "unexpected base translation"
                previous = current
                break
            if arm_step > 0.002 or arm_total > 0.005:
                status, reason = "stopped", "unexpected arm-joint change"
                previous = current
                break
            if finger_step > 0.003:
                status, reason = "stopped", "unexpected finger-joint change"
                previous = current
                break
            if current["wrench"]["force_norm"] > 50.0 or force_change > 10.0:
                status, reason = "stopped", "abnormal wrist-force change"
                previous = current
                break
            if current["wrench"]["torque_norm"] > 10.0 or torque_change > 5.0:
                status, reason = "stopped", "abnormal wrist-torque change"
                previous = current
                break
            if accumulated * direction > abs(target) + math.radians(0.25):
                status, reason = "stopped", "rotation overshoot exceeded 0.25 degree"
                previous = current
                break

            previous = current
        else:
            status, reason = "stopped", "maximum step count reached"

        final = previous
        record(
            "final",
            status=status,
            reason=reason,
            steps_completed=len([r for r in records if r["kind"] == "step"]),
            actual_rotation_rad=accumulated,
            actual_rotation_deg=math.degrees(accumulated),
            total_translation_m=math.hypot(
                final["odom"]["x"] - initial["odom"]["x"],
                final["odom"]["y"] - initial["odom"]["y"],
            ),
            final_sample=final,
        )
        return 0 if status == "completed" else 3
    finally:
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
