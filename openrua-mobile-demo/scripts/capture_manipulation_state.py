#!/usr/bin/env python3
"""Capture a read-only manipulation state snapshot as JSON.

This script subscribes to joint state, external wrist wrench, and odometry,
then records fresh TF lookups for the hand, base, and all camera optical
frames.  It never publishes commands or changes the planning scene.

Dependencies: ROS 2 Humble, rclpy, tf2_ros, PyYAML.
"""

import argparse
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import WrenchStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener


def stamp_dict(msg):
    stamp = msg.header.stamp
    return {"sec": int(stamp.sec), "nanosec": int(stamp.nanosec)}


def stamp_ns(msg):
    value = msg.header.stamp
    return int(value.sec) * 1_000_000_000 + int(value.nanosec)


def vector3(value):
    return [float(value.x), float(value.y), float(value.z)]


def quaternion(value):
    return [float(value.x), float(value.y), float(value.z), float(value.w)]


def named(values, names):
    return {name: float(value) for name, value in zip(names, values)}


def norm(values):
    return math.sqrt(sum(value * value for value in values))


class Snapshot(Node):
    def __init__(self):
        super().__init__("capture_manipulation_state")
        self.joints = None
        self.wrench = None
        self.odom = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(JointState, "/joint_states", self._joints, 10)
        self.create_subscription(
            WrenchStamped,
            "/franka_robot_state_broadcaster/external_wrench",
            self._wrench,
            10,
        )
        self.create_subscription(Odometry, "/odom", self._odom, 10)

    def _joints(self, msg):
        self.joints = msg

    def _wrench(self, msg):
        self.wrench = msg

    def _odom(self, msg):
        self.odom = msg

    def wait_for(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        return False


def transform_dict(value, requested_ns):
    transform = value.transform
    returned_ns = stamp_ns(value)
    return {
        "target_frame": value.header.frame_id,
        "source_frame": value.child_frame_id,
        "requested_stamp": {
            "sec": requested_ns // 1_000_000_000,
            "nanosec": requested_ns % 1_000_000_000,
        },
        "returned_stamp": stamp_dict(value),
        "static": returned_ns == 0,
        "translation_xyz": vector3(transform.translation),
        "quaternion_xyzw": quaternion(transform.rotation),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=15.0)
    args = parser.parse_args()

    manifest = yaml.safe_load(Path("/robot/machine.yaml").read_text())
    world = manifest["frames"]["world"]
    frames = {
        "hand": manifest["frames"]["hand"],
        "base": manifest["frames"]["base"],
        "base_footprint": "base_footprint",
    }
    for sensor in manifest.get("sensors", []):
        if sensor.get("kind") == "camera":
            frames[sensor["name"]] = f"{sensor['name']}_optical_frame"

    rclpy.init()
    node = Snapshot()
    try:
        if not node.wait_for(
            lambda: node.joints is not None
            and node.wrench is not None
            and node.odom is not None,
            args.timeout,
        ):
            raise RuntimeError("missing joint, wrench, or odometry sample")

        sample_ns = min(
            stamp_ns(node.joints), stamp_ns(node.wrench), stamp_ns(node.odom)
        )
        requested = Time(nanoseconds=sample_ns)
        transforms = {}
        for label, frame in frames.items():
            if not node.wait_for(
                lambda f=frame: node.tf_buffer.can_transform(
                    world, f, requested, timeout=Duration(seconds=0.0)
                ),
                args.timeout,
            ):
                raise RuntimeError(f"no TF {world} <- {frame} at {sample_ns}")
            try:
                value = node.tf_buffer.lookup_transform(
                    world, frame, requested, timeout=Duration(seconds=2.0)
                )
            except TransformException as exc:
                raise RuntimeError(f"TF lookup failed for {frame}: {exc}") from exc
            transforms[label] = transform_dict(value, sample_ns)

        force = vector3(node.wrench.wrench.force)
        torque = vector3(node.wrench.wrench.torque)
        pose = node.odom.pose.pose
        twist = node.odom.twist.twist
        output = {
            "status": "success",
            "operation": "read_only_snapshot",
            "captured_utc": datetime.now(timezone.utc).isoformat(),
            "sample_stamp": {
                "sec": sample_ns // 1_000_000_000,
                "nanosec": sample_ns % 1_000_000_000,
            },
            "source_stamps": {
                "joint_states": stamp_dict(node.joints),
                "external_wrench": stamp_dict(node.wrench),
                "odometry": stamp_dict(node.odom),
            },
            "joints": {
                "position": named(node.joints.position, node.joints.name),
                "velocity": named(node.joints.velocity, node.joints.name),
                "effort": named(node.joints.effort, node.joints.name),
            },
            "wrench": {
                "frame_id": node.wrench.header.frame_id,
                "force_xyz": force,
                "torque_xyz": torque,
                "force_norm": norm(force),
                "torque_norm": norm(torque),
            },
            "odometry": {
                "frame_id": node.odom.header.frame_id,
                "child_frame_id": node.odom.child_frame_id,
                "position_xyz": vector3(pose.position),
                "quaternion_xyzw": quaternion(pose.orientation),
                "linear_velocity_xyz": vector3(twist.linear),
                "angular_velocity_xyz": vector3(twist.angular),
            },
            "transforms": transforms,
        }
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(output, indent=2, sort_keys=True) + "\n")
        print(json.dumps(output, indent=2, sort_keys=True))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
