#!/usr/bin/env python3
"""Plan, but do not execute, from the current arm state to one pregrasp.

The target joint state is read from probe_fridge_handle_ik.py output. This
script calls MoveIt's motion-planning and state-validity services only and
saves the exact returned trajectory for review. It never publishes commands.
"""

import argparse
import json
import time
from pathlib import Path

import rclpy
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetMotionPlan, GetPlanningScene, GetStateValidity
from rclpy.node import Node
from sensor_msgs.msg import JointState


ARM_JOINTS = [f"panda_joint{i}" for i in range(1, 8)]


class Planner(Node):
    def __init__(self):
        super().__init__("probe_fridge_pregrasp_plan")
        self.joints = None
        self.create_subscription(JointState, "/joint_states", self._joints, 10)
        self.plan = self.create_client(GetMotionPlan, "/plan_kinematic_path")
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

    def call(self, client, request, timeout):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result()


def robot_state(positions):
    value = RobotState()
    value.joint_state.name = list(ARM_JOINTS)
    value.joint_state.position = [float(positions[name]) for name in ARM_JOINTS]
    value.is_diff = True
    return value


def select_target(document, handle_y, height):
    for candidate in document["candidates"]:
        if abs(candidate["handle_y_m"] - handle_y) < 1e-6 and abs(
            candidate["height_m"] - height
        ) < 1e-6:
            return candidate["phases"]["pregrasp"]["solution"]
    raise RuntimeError("requested handle/height candidate not found in IK probe")


def duration_dict(value):
    return {"sec": int(value.sec), "nanosec": int(value.nanosec)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("ik_probe", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--handle-y", type=float, default=-2.954)
    parser.add_argument("--height", type=float, default=1.20)
    args = parser.parse_args()

    target = select_target(json.loads(args.ik_probe.read_text()), args.handle_y, args.height)
    rclpy.init()
    node = Planner()
    try:
        if not node.wait_for(lambda: node.joints is not None, 10.0):
            raise RuntimeError("no /joint_states")
        if not node.plan.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("motion planning service unavailable")
        if not node.validity.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("state validity service unavailable")
        if not node.scene.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("planning scene service unavailable")
        live = dict(zip(node.joints.name, node.joints.position))
        current = {name: float(live[name]) for name in ARM_JOINTS}

        goal = Constraints()
        goal.name = "fridge_pregrasp_joint_goal"
        for name in ARM_JOINTS:
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(target[name])
            constraint.tolerance_above = 0.01
            constraint.tolerance_below = 0.01
            constraint.weight = 1.0
            goal.joint_constraints.append(constraint)

        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name = "panda_arm"
        motion.start_state = robot_state(current)
        motion.goal_constraints = [goal]
        motion.num_planning_attempts = 5
        motion.allowed_planning_time = 10.0
        motion.max_velocity_scaling_factor = 0.10
        motion.max_acceleration_scaling_factor = 0.10
        response = node.call(node.plan, request, 20.0)
        if response is None:
            raise RuntimeError("motion planning service timed out")
        plan = response.motion_plan_response
        trajectory = plan.trajectory.joint_trajectory
        points = []
        all_valid = True
        for index, point in enumerate(trajectory.points):
            values = dict(zip(trajectory.joint_names, point.positions))
            positions = {name: float(values[name]) for name in ARM_JOINTS}
            validity_request = GetStateValidity.Request()
            validity_request.robot_state = robot_state(positions)
            validity_request.group_name = "panda_arm"
            validity = node.call(node.validity, validity_request, 5.0)
            point_valid = None if validity is None else bool(validity.valid)
            all_valid = all_valid and point_valid is True
            points.append(
                {
                    "index": index,
                    "positions": positions,
                    "velocities": list(point.velocities),
                    "accelerations": list(point.accelerations),
                    "time_from_start": duration_dict(point.time_from_start),
                    "self_collision_valid": point_valid,
                }
            )
        scene_request = GetPlanningScene.Request()
        scene_request.components.components = 16
        scene_response = node.call(node.scene, scene_request, 10.0)
        world_ids = (
            []
            if scene_response is None
            else [obj.id for obj in scene_response.scene.world.collision_objects]
        )
        result = {
            "status": "read_only_plan_probe",
            "planning_scene_world_object_ids": world_ids,
            "warning": (
                "returned plan and validity checks included listed world collision objects"
                if world_ids
                else "planning scene world is empty; validity covers robot self-collision only"
            ),
            "handle_y_m": args.handle_y,
            "height_m": args.height,
            "current": current,
            "target": target,
            "error_code": int(plan.error_code.val),
            "planning_time_s": float(plan.planning_time),
            "trajectory_joint_names": list(trajectory.joint_names),
            "trajectory_point_count": len(points),
            "all_trajectory_points_self_collision_valid": all_valid,
            "trajectory": points,
        }
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
        print(json.dumps({key: value for key, value in result.items() if key != "trajectory"}, indent=2, sort_keys=True))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
