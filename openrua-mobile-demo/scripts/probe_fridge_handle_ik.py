#!/usr/bin/env python3
"""Read-only IK and Cartesian-path probe for a refrigerator handle.

The pose convention assumes a vertical handle on an x-constant door plane:
hand +Z approaches along world +X, and the Panda fingers close along world Y.
The script queries MoveIt services only. It does not publish motion, execute a
trajectory, command the gripper, or modify the planning scene.

Dependencies: ROS 2 Humble, rclpy, moveit_msgs, sensor_msgs, PyYAML.
"""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Pose
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetCartesianPath, GetPlanningScene, GetPositionIK, GetStateValidity
from rclpy.node import Node
from sensor_msgs.msg import JointState


ARM_JOINTS = [f"panda_joint{i}" for i in range(1, 8)]


class Probe(Node):
    def __init__(self):
        super().__init__("probe_fridge_handle_ik")
        self.joints = None
        self.create_subscription(JointState, "/joint_states", self._joints, 10)
        self.ik = self.create_client(GetPositionIK, "/compute_ik")
        self.cartesian = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.validity = self.create_client(GetStateValidity, "/check_state_validity")
        self.scene = self.create_client(GetPlanningScene, "/get_planning_scene")

    def _joints(self, msg):
        self.joints = msg

    def wait_for(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        return False

    def call(self, client, request, timeout=30.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result()


def pose(x, y, z):
    value = Pose()
    value.position.x = float(x)
    value.position.y = float(y)
    value.position.z = float(z)
    # +90 degrees about hand/world Y: hand +Z -> world +X,
    # hand +Y -> world +Y, hand +X -> world -Z.
    value.orientation.y = math.sqrt(0.5)
    value.orientation.w = math.sqrt(0.5)
    return value


def state(positions):
    value = RobotState()
    value.joint_state.name = list(ARM_JOINTS)
    value.joint_state.position = [float(positions[name]) for name in ARM_JOINTS]
    value.is_diff = True
    return value


def pose_dict(value):
    return {
        "position_xyz": [value.position.x, value.position.y, value.position.z],
        "quaternion_xyzw": [
            value.orientation.x,
            value.orientation.y,
            value.orientation.z,
            value.orientation.w,
        ],
    }


def positions_dict(message):
    values = dict(zip(message.name, message.position))
    return {name: float(values[name]) for name in ARM_JOINTS}


def ik_request(seed, target):
    request = GetPositionIK.Request()
    request.ik_request.group_name = "panda_arm"
    request.ik_request.ik_link_name = "panda_hand"
    request.ik_request.robot_state = state(seed)
    request.ik_request.pose_stamped.header.frame_id = ""
    request.ik_request.pose_stamped.pose = target
    request.ik_request.avoid_collisions = True
    request.ik_request.timeout.sec = 2
    return request


def validity_request(solution):
    request = GetStateValidity.Request()
    request.robot_state = state(solution)
    request.group_name = "panda_arm"
    return request


def cartesian_request(start, target):
    request = GetCartesianPath.Request()
    request.header.frame_id = ""
    request.start_state = state(start)
    request.group_name = "panda_arm"
    request.link_name = "panda_hand"
    request.waypoints = [target]
    request.max_step = 0.005
    request.jump_threshold = 2.0
    request.revolute_jump_threshold = 0.25
    request.avoid_collisions = True
    request.max_velocity_scaling_factor = 0.1
    request.max_acceleration_scaling_factor = 0.1
    return request


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--handle-x", type=float, default=3.526)
    parser.add_argument("--handle-y", nargs="+", type=float, default=[-2.954, -2.853])
    parser.add_argument(
        "--heights", nargs="+", type=float, default=[1.08, 1.12, 1.16, 1.20, 1.24]
    )
    parser.add_argument("--tcp-offset", type=float, default=0.1034)
    args = parser.parse_args()

    manifest = yaml.safe_load(Path("/robot/machine.yaml").read_text())
    limits = dict(zip(ARM_JOINTS, manifest["actuators"][0]["limits_rad"]))
    phases_tcp_x = {
        "pregrasp": args.handle_x - 0.14,
        "grasp": args.handle_x,
        "pull_10cm": args.handle_x - 0.10,
    }

    rclpy.init()
    node = Probe()
    try:
        if not node.wait_for(lambda: node.joints is not None, 10.0):
            raise RuntimeError("no /joint_states")
        for client, label in (
            (node.ik, "IK"),
            (node.cartesian, "Cartesian path"),
            (node.validity, "state validity"),
            (node.scene, "planning scene"),
        ):
            if not client.wait_for_service(timeout_sec=10.0):
                raise RuntimeError(f"{label} service unavailable")
        current = dict(zip(node.joints.name, node.joints.position))
        current = {name: float(current[name]) for name in ARM_JOINTS}
        candidates = []
        for handle_y in args.handle_y:
            for height in args.heights:
                seed = current
                phase_results = {}
                solutions = {}
                for phase, tcp_x in phases_tcp_x.items():
                    hand_target = pose(tcp_x - args.tcp_offset, handle_y, height)
                    response = node.call(node.ik, ik_request(seed, hand_target))
                    entry = {
                        "tcp_position_xyz_m": [tcp_x, handle_y, height],
                        "hand_pose": pose_dict(hand_target),
                        "ik_response": response is not None,
                        "ik_error_code": None if response is None else int(response.error_code.val),
                        "ik_success": bool(response is not None and response.error_code.val == 1),
                    }
                    if entry["ik_success"]:
                        solution = positions_dict(response.solution.joint_state)
                        solutions[phase] = solution
                        seed = solution
                        validity = node.call(node.validity, validity_request(solution))
                        entry["solution"] = solution
                        entry["self_collision_valid"] = (
                            None if validity is None else bool(validity.valid)
                        )
                        entry["contacts"] = (
                            None
                            if validity is None
                            else [
                                [contact.contact_body_1, contact.contact_body_2]
                                for contact in validity.contacts
                            ]
                        )
                        entry["min_joint_limit_margin_rad"] = min(
                            min(solution[name] - limits[name][0], limits[name][1] - solution[name])
                            for name in ARM_JOINTS
                        )
                    phase_results[phase] = entry

                cartesian = {}
                for label, start_name, end_name in (
                    ("pregrasp_to_grasp", "pregrasp", "grasp"),
                    ("grasp_to_pull_10cm", "grasp", "pull_10cm"),
                ):
                    if start_name not in solutions or end_name not in solutions:
                        cartesian[label] = {"available": False, "reason": "missing endpoint IK"}
                        continue
                    end_tcp_x = phases_tcp_x[end_name]
                    target = pose(end_tcp_x - args.tcp_offset, handle_y, height)
                    response = node.call(
                        node.cartesian, cartesian_request(solutions[start_name], target)
                    )
                    cartesian[label] = {
                        "available": response is not None,
                        "error_code": None if response is None else int(response.error_code.val),
                        "fraction": None if response is None else float(response.fraction),
                        "trajectory_points": (
                            None
                            if response is None
                            else len(response.solution.joint_trajectory.points)
                        ),
                    }
                candidates.append(
                    {
                        "handle_y_m": handle_y,
                        "height_m": height,
                        "phases": phase_results,
                        "cartesian_paths": cartesian,
                    }
                )

        scene_request = GetPlanningScene.Request()
        scene_request.components.components = 16
        scene_response = node.call(node.scene, scene_request)
        world_ids = (
            []
            if scene_response is None
            else [obj.id for obj in scene_response.scene.world.collision_objects]
        )
        result = {
            "status": "read_only_probe",
            "planning_scene_world_object_ids": world_ids,
            "warning": (
                "world collision objects were included in avoid-collisions checks"
                if world_ids
                else "collision checks cover robot self-collision only; world geometry is absent"
            ),
            "handle_x_m": args.handle_x,
            "tcp_offset_m": args.tcp_offset,
            "orientation_convention": "hand +Z = world +X; finger closing axis = world Y",
            "phases_tcp_x_m": phases_tcp_x,
            "current_arm_positions_rad": current,
            "candidates": candidates,
        }
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
        print(json.dumps(result, indent=2, sort_keys=True))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
