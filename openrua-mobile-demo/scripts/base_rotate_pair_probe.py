#!/usr/bin/env python3
"""Probe PandaOmron yaw response with one or two contiguous 2-tick bursts.

Only `/cmd_vel` is published. Each command has zero linear velocity and
`angular.z = 0.10 rad/s`. Two messages are published back-to-back so the
simulator's queued base controller can process contiguous ticks without the
per-tick queue-drain pause used by earlier tests. Synchronized odometry,
joint-state, and wrist-wrench samples are retained for every simulation tick.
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


def stamp_ns(msg) -> int:
    value = msg.header.stamp
    return int(value.sec) * 1_000_000_000 + int(value.nanosec)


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


def keyed(names, values):
    return {name: float(value) for name, value in zip(names, values)}


class Recorder(Node):
    def __init__(self) -> None:
        super().__init__("base_rotate_pair_probe")
        self.odometry = {}
        self.joints = {}
        self.wrenches = {}
        self.create_subscription(Odometry, "/odom", self._odom, 20)
        self.create_subscription(JointState, "/joint_states", self._joints, 20)
        self.create_subscription(
            WrenchStamped,
            "/franka_robot_state_broadcaster/external_wrench",
            self._wrench,
            20,
        )
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)

    def _odom(self, msg: Odometry) -> None:
        self.odometry[stamp_ns(msg)] = msg

    def _joints(self, msg: JointState) -> None:
        self.joints[stamp_ns(msg)] = msg

    def _wrench(self, msg: WrenchStamped) -> None:
        self.wrenches[stamp_ns(msg)] = msg

    def common_stamps(self):
        return sorted(set(self.odometry) & set(self.joints) & set(self.wrenches))

    def wait_for(self, predicate, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def publish_pair(self, angular_z: float) -> None:
        first = Twist()
        first.angular.z = angular_z
        second = Twist()
        second.angular.z = angular_z
        self.publisher.publish(first)
        self.publisher.publish(second)


def snapshot(node: Recorder, time_ns: int):
    odom = node.odometry[time_ns]
    joints = node.joints[time_ns]
    wrench = node.wrenches[time_ns]
    p = odom.pose.pose.position
    q = odom.pose.pose.orientation
    linear = odom.twist.twist.linear
    angular = odom.twist.twist.angular
    force = wrench.wrench.force
    torque = wrench.wrench.torque
    return {
        "stamp_ns": time_ns,
        "stamp": time_ns / 1e9,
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
            "position": keyed(joints.name, joints.position),
            "velocity": keyed(joints.name, joints.velocity),
            "effort": keyed(joints.name, joints.effort),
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
    parser.add_argument("--angular-z", type=float, default=0.10)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Recorder()
    records = []
    status = "not_started"
    reason = ""

    def record(kind, **data):
        row = {"kind": kind, **data}
        records.append(row)
        print(json.dumps(row, sort_keys=True), flush=True)

    try:
        if not node.wait_for(lambda: len(node.common_stamps()) >= 1, 8.0):
            status, reason = "stopped", "missing synchronized initial sample"
            return 2
        if not node.wait_for(lambda: node.count_subscribers("/cmd_vel") > 0, 5.0):
            status, reason = "stopped", "no /cmd_vel subscriber"
            return 2

        initial_stamp = node.common_stamps()[-1]
        initial = snapshot(node, initial_stamp)
        previous = initial
        arm_initial = initial["joints"]["position"]
        accumulated_yaw = 0.0
        status = "running"
        record(
            "initial",
            command={"linear_xyz": [0.0, 0.0, 0.0], "angular_z": args.angular_z},
            thresholds={
                "step_translation_m": 0.00030,
                "total_translation_m": 0.0020,
                "coupling_m_per_rad": 0.05,
                "coupling_check_after_yaw_deg": 0.20,
                "step_yaw_deg": 0.60,
                "arm_step_rad": 0.001,
                "arm_total_rad": 0.003,
                "finger_step_rad": 0.001,
                "force_step_n": 2.0,
                "torque_step_nm": 0.5,
            },
            sample=initial,
        )

        step_number = 0
        for burst_number in (1, 2):
            before_burst_stamp = previous["stamp_ns"]
            node.publish_pair(args.angular_z)
            if not node.wait_for(
                lambda: len(
                    [value for value in node.common_stamps() if value > before_burst_stamp]
                )
                >= 2,
                8.0,
            ):
                status, reason = "stopped", "did not receive two synchronized ticks"
                break

            new_stamps = [
                value for value in node.common_stamps() if value > before_burst_stamp
            ][:2]
            burst_stop_reason = ""
            for time_ns in new_stamps:
                step_number += 1
                current = snapshot(node, time_ns)
                delta_yaw = angle_delta(
                    current["odom"]["yaw_rad"], previous["odom"]["yaw_rad"]
                )
                accumulated_yaw += delta_yaw
                step_translation = math.hypot(
                    current["odom"]["x"] - previous["odom"]["x"],
                    current["odom"]["y"] - previous["odom"]["y"],
                )
                total_translation = math.hypot(
                    current["odom"]["x"] - initial["odom"]["x"],
                    current["odom"]["y"] - initial["odom"]["y"],
                )
                coupling = (
                    total_translation / abs(accumulated_yaw)
                    if abs(accumulated_yaw) > 1e-12
                    else None
                )
                arm_step, arm_step_joint = largest_delta(
                    current["joints"]["position"],
                    previous["joints"]["position"],
                    ARM_JOINTS,
                )
                arm_total, arm_total_joint = largest_delta(
                    current["joints"]["position"], arm_initial, ARM_JOINTS
                )
                finger_step, finger_step_joint = largest_delta(
                    current["joints"]["position"],
                    previous["joints"]["position"],
                    FINGER_JOINTS,
                )
                force_change = abs(
                    current["wrench"]["force_norm"]
                    - previous["wrench"]["force_norm"]
                )
                torque_change = abs(
                    current["wrench"]["torque_norm"]
                    - previous["wrench"]["torque_norm"]
                )
                metrics = {
                    "burst": burst_number,
                    "delta_yaw_rad": delta_yaw,
                    "delta_yaw_deg": math.degrees(delta_yaw),
                    "accumulated_yaw_rad": accumulated_yaw,
                    "accumulated_yaw_deg": math.degrees(accumulated_yaw),
                    "step_translation_m": step_translation,
                    "total_translation_m": total_translation,
                    "coupling_m_per_rad": coupling,
                    "arm_max_step_delta_rad": arm_step,
                    "arm_max_step_delta_joint": arm_step_joint,
                    "arm_max_total_delta_rad": arm_total,
                    "arm_max_total_delta_joint": arm_total_joint,
                    "finger_max_step_delta_rad": finger_step,
                    "finger_max_step_delta_joint": finger_step_joint,
                    "force_norm_step_change": force_change,
                    "torque_norm_step_change": torque_change,
                }
                record("step", step=step_number, sample=current, metrics=metrics)

                reasons = []
                if step_translation > 0.00030:
                    reasons.append("per-tick translation exceeded 0.30 mm")
                if total_translation > 0.0020:
                    reasons.append("total translation exceeded 2.0 mm")
                if (
                    abs(accumulated_yaw) >= math.radians(0.20)
                    and coupling is not None
                    and coupling > 0.05
                ):
                    reasons.append("translation/yaw coupling exceeded 0.05 m/rad")
                if abs(delta_yaw) > math.radians(0.60):
                    reasons.append("per-tick yaw exceeded 0.60 degree")
                if delta_yaw <= 0.0:
                    reasons.append("yaw direction was non-positive")
                if arm_step > 0.001 or arm_total > 0.003:
                    reasons.append("arm-joint threshold exceeded")
                if finger_step > 0.001:
                    reasons.append("finger-joint threshold exceeded")
                if force_change > 2.0:
                    reasons.append("wrist-force step change exceeded 2 N")
                if torque_change > 0.5:
                    reasons.append("wrist-torque step change exceeded 0.5 Nm")
                if reasons and not burst_stop_reason:
                    burst_stop_reason = "; ".join(reasons)
                previous = current

            if burst_stop_reason:
                status, reason = "stopped_threshold", burst_stop_reason
                break
            if burst_number == 1:
                record("burst_decision", burst=1, decision="second pair permitted")
        else:
            status, reason = "completed_probe", "four-tick probe completed"

        record(
            "final",
            status=status,
            reason=reason,
            steps_completed=step_number,
            actual_rotation_rad=accumulated_yaw,
            actual_rotation_deg=math.degrees(accumulated_yaw),
            total_translation_m=math.hypot(
                previous["odom"]["x"] - initial["odom"]["x"],
                previous["odom"]["y"] - initial["odom"]["y"],
            ),
            final_sample=previous,
        )
        return 0 if status == "completed_probe" else 3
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
