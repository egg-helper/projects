#!/usr/bin/env python3
"""Execute one saved MoveIt joint plan with live safety monitoring.

The script accepts only a previously saved successful plan whose trajectory
points all passed state validity. It verifies the same MoveIt world-object IDs
are still present, checks the live start state, time-stretches the trajectory,
and cancels on wrench, base motion, tracking-error, velocity, or joint-limit
thresholds. It never commands the base or gripper.
"""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import WrenchStamped
from moveit_msgs.srv import GetPlanningScene
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


ARM_JOINTS = [f"panda_joint{i}" for i in range(1, 8)]


def stamp(msg):
    value = msg.header.stamp
    return float(value.sec) + float(value.nanosec) * 1e-9


def vector3(value):
    return [float(value.x), float(value.y), float(value.z)]


def norm(values):
    return math.sqrt(sum(value * value for value in values))


def seconds(value):
    return float(value["sec"]) + float(value["nanosec"]) * 1e-9


def duration(value):
    whole = int(value)
    nanos = int(round((value - whole) * 1e9))
    if nanos >= 1_000_000_000:
        whole += 1
        nanos -= 1_000_000_000
    return Duration(sec=whole, nanosec=nanos)


class Executor(Node):
    def __init__(self):
        super().__init__("execute_monitored_joint_plan")
        self.joints = None
        self.wrench = None
        self.odom = None
        self.feedback = None
        self.create_subscription(JointState, "/joint_states", self._joints, 20)
        self.create_subscription(
            WrenchStamped,
            "/franka_robot_state_broadcaster/external_wrench",
            self._wrench,
            20,
        )
        self.create_subscription(Odometry, "/odom", self._odom, 20)
        self.action = ActionClient(
            self, FollowJointTrajectory, "/panda_arm_controller/follow_joint_trajectory"
        )
        self.scene = self.create_client(GetPlanningScene, "/get_planning_scene")

    def _joints(self, msg):
        self.joints = msg

    def _wrench(self, msg):
        self.wrench = msg

    def _odom(self, msg):
        self.odom = msg

    def _feedback(self, msg):
        self.feedback = msg.feedback

    def wait_for(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        return False


def named_positions(msg):
    return {name: float(value) for name, value in zip(msg.name, msg.position)}


def odom_position(msg):
    value = msg.pose.pose.position
    return [float(value.x), float(value.y), float(value.z)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("plan", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--time-scale", type=float, default=1.5)
    parser.add_argument("--max-force-delta", type=float, default=8.0)
    parser.add_argument("--max-torque-delta", type=float, default=0.8)
    parser.add_argument("--max-base-translation", type=float, default=0.02)
    parser.add_argument("--max-tracking-error", type=float, default=0.20)
    parser.add_argument("--max-joint-velocity", type=float, default=1.2)
    args = parser.parse_args()

    plan = json.loads(args.plan.read_text())
    if plan.get("error_code") != 1 or not plan.get(
        "all_trajectory_points_self_collision_valid"
    ):
        raise SystemExit("refusing plan that did not pass planning and validity checks")
    expected_world = set(plan.get("planning_scene_world_object_ids", []))
    if not expected_world:
        raise SystemExit("refusing plan with no recorded world collision objects")
    trajectory = plan["trajectory"]
    target = trajectory[-1]["positions"]
    manifest = yaml.safe_load(Path("/robot/machine.yaml").read_text())
    limits = dict(zip(ARM_JOINTS, manifest["actuators"][0]["limits_rad"]))

    log = {
        "status": "not_started",
        "reason": "",
        "plan": str(args.plan),
        "time_scale": args.time_scale,
        "thresholds": {
            "max_force_delta_n": args.max_force_delta,
            "max_torque_delta_nm": args.max_torque_delta,
            "max_base_translation_m": args.max_base_translation,
            "max_tracking_error_rad": args.max_tracking_error,
            "max_joint_velocity_rad_s": args.max_joint_velocity,
        },
        "samples": [],
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = Executor()
    goal_handle = None
    try:
        if not node.wait_for(
            lambda: node.joints is not None and node.wrench is not None and node.odom is not None,
            10.0,
        ):
            raise RuntimeError("missing initial joint, wrench, or odometry data")
        if not node.action.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("trajectory action unavailable")
        if not node.scene.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("planning-scene service unavailable")

        scene_request = GetPlanningScene.Request()
        scene_request.components.components = 16
        future = node.scene.call_async(scene_request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        scene_response = future.result()
        live_world = (
            set()
            if scene_response is None
            else {obj.id for obj in scene_response.scene.world.collision_objects}
        )
        if not expected_world.issubset(live_world):
            raise RuntimeError(
                f"planning-scene objects changed: expected {sorted(expected_world)}, "
                f"live {sorted(live_world)}"
            )

        initial_positions = named_positions(node.joints)
        start = trajectory[0]["positions"]
        start_error = max(abs(initial_positions[name] - start[name]) for name in ARM_JOINTS)
        if start_error > 0.03:
            raise RuntimeError(f"live start differs from plan by {start_error:.4f} rad")
        initial_force = vector3(node.wrench.wrench.force)
        initial_torque = vector3(node.wrench.wrench.torque)
        initial_odom = odom_position(node.odom)
        initial_stamp = stamp(node.joints)
        log["initial"] = {
            "stamp": initial_stamp,
            "positions": {name: initial_positions[name] for name in ARM_JOINTS},
            "force_xyz_n": initial_force,
            "torque_xyz_nm": initial_torque,
            "odom_xyz_m": initial_odom,
            "planning_scene_world_object_ids": sorted(live_world),
            "start_error_rad": start_error,
        }

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(ARM_JOINTS)
        for saved in trajectory[1:]:
            point = JointTrajectoryPoint()
            point.positions = [saved["positions"][name] for name in ARM_JOINTS]
            point.time_from_start = duration(seconds(saved["time_from_start"]) * args.time_scale)
            goal.trajectory.points.append(point)
        send = node.action.send_goal_async(goal, feedback_callback=node._feedback)
        rclpy.spin_until_future_complete(node, send, timeout_sec=10.0)
        goal_handle = send.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("trajectory goal rejected")
        log["status"] = "running"
        result_future = goal_handle.get_result_async()
        last_stamp = None
        stop_reason = None
        while not result_future.done():
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.joints is None or node.wrench is None or node.odom is None:
                continue
            current_stamp = stamp(node.joints)
            if last_stamp is not None and current_stamp <= last_stamp:
                continue
            last_stamp = current_stamp
            positions = named_positions(node.joints)
            velocities = {
                name: float(value) for name, value in zip(node.joints.name, node.joints.velocity)
            }
            force = vector3(node.wrench.wrench.force)
            torque = vector3(node.wrench.wrench.torque)
            odom = odom_position(node.odom)
            force_delta = norm([b - a for a, b in zip(initial_force, force)])
            torque_delta = norm([b - a for a, b in zip(initial_torque, torque)])
            base_delta = norm([b - a for a, b in zip(initial_odom, odom)])
            max_velocity = max(abs(velocities.get(name, 0.0)) for name in ARM_JOINTS)
            min_limit_margin = min(
                min(positions[name] - limits[name][0], limits[name][1] - positions[name])
                for name in ARM_JOINTS
            )
            tracking_error = 0.0
            if node.feedback is not None and node.feedback.error.positions:
                tracking_error = max(abs(value) for value in node.feedback.error.positions)
            sample = {
                "stamp": current_stamp,
                "force_xyz_n": force,
                "torque_xyz_nm": torque,
                "force_delta_n": force_delta,
                "torque_delta_nm": torque_delta,
                "base_translation_m": base_delta,
                "max_joint_velocity_rad_s": max_velocity,
                "min_joint_limit_margin_rad": min_limit_margin,
                "max_tracking_error_rad": tracking_error,
                "positions": {name: positions[name] for name in ARM_JOINTS},
            }
            log["samples"].append(sample)
            if force_delta > args.max_force_delta:
                stop_reason = f"force delta {force_delta:.3f} N exceeded threshold"
            elif torque_delta > args.max_torque_delta:
                stop_reason = f"torque delta {torque_delta:.3f} Nm exceeded threshold"
            elif base_delta > args.max_base_translation:
                stop_reason = f"base translation {base_delta:.4f} m exceeded threshold"
            elif tracking_error > args.max_tracking_error:
                stop_reason = f"tracking error {tracking_error:.3f} rad exceeded threshold"
            elif max_velocity > args.max_joint_velocity:
                stop_reason = f"joint velocity {max_velocity:.3f} rad/s exceeded threshold"
            elif min_limit_margin < 0.02:
                stop_reason = f"joint limit margin {min_limit_margin:.4f} rad below threshold"
            if stop_reason:
                cancel = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
                log["status"] = "stopped"
                log["reason"] = stop_reason
                break

        if stop_reason is None:
            outcome = result_future.result()
            if outcome is None:
                raise RuntimeError("trajectory result unavailable")
            log["action_status"] = int(outcome.status)
            log["action_error_code"] = int(outcome.result.error_code)
            log["action_error_string"] = outcome.result.error_string
            if outcome.status != GoalStatus.STATUS_SUCCEEDED or outcome.result.error_code != 0:
                raise RuntimeError(
                    f"trajectory failed: status={outcome.status}, "
                    f"error={outcome.result.error_code}"
                )
            # Read the final state after the action result.
            node.wait_for(lambda: stamp(node.joints) >= (last_stamp or initial_stamp), 2.0)
            final_positions = named_positions(node.joints)
            final_error = max(abs(final_positions[name] - target[name]) for name in ARM_JOINTS)
            log["final"] = {
                "stamp": stamp(node.joints),
                "positions": {name: final_positions[name] for name in ARM_JOINTS},
                "target_error_rad": final_error,
                "force_xyz_n": vector3(node.wrench.wrench.force),
                "torque_xyz_nm": vector3(node.wrench.wrench.torque),
                "odom_xyz_m": odom_position(node.odom),
            }
            if final_error > 0.06:
                raise RuntimeError(f"final target error {final_error:.4f} rad")
            log["status"] = "completed"
            log["reason"] = "trajectory succeeded and final state verified"
        print(json.dumps({key: value for key, value in log.items() if key != "samples"}, indent=2))
    except Exception as exc:
        if log["status"] not in ("stopped", "completed"):
            log["status"] = "failed"
            log["reason"] = str(exc)
        print(json.dumps({key: value for key, value in log.items() if key != "samples"}, indent=2))
    finally:
        args.output.write_text(json.dumps(log, indent=2, sort_keys=True) + "\n")
        node.destroy_node()
        rclpy.shutdown()
    return 0 if log["status"] == "completed" else 2


if __name__ == "__main__":
    raise SystemExit(main())
