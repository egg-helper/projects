#!/usr/bin/env python3
"""Add or remove conservative refrigerator-area boxes in MoveIt's scene.

The geometry is derived from the current 2026-12-14 stereo RGB-D capture:
the refrigerator front plane is x~=3.5825 m, its visible y extent is about
[-3.35, -2.60] m, and the robot approaches from lower x.  The refrigerator
box begins 2.75 cm in front of the measured plane (x=3.555 m), deliberately
including the door skin and handle standoffs while leaving the front handle
bar at x~=3.526 m reachable.  Neighbor and floor boxes conservatively cover
the visible cabinet/wall regions outside the selected handle corridor.

This changes only MoveIt's abstract planning scene; it never changes MuJoCo.
"""

import argparse
import json
from pathlib import Path

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive


OBJECTS = {
    "fridge_rgbd_body": {
        "center": [4.005, -2.975, 1.10],
        "size": [0.900, 0.800, 2.20],
        "bounds": {"x": [3.555, 4.455], "y": [-3.375, -2.575], "z": [0.0, 2.2]},
    },
    "fridge_neighbor_upper_y_counter": {
        "center": [3.8775, -1.9875, 0.475],
        "size": [1.155, 1.175, 0.950],
        "bounds": {"x": [3.300, 4.455], "y": [-2.575, -1.400], "z": [0.0, 0.95]},
    },
    "fridge_neighbor_lower_y_wall": {
        "center": [3.8775, -3.9375, 1.10],
        "size": [1.155, 1.125, 2.20],
        "bounds": {"x": [3.300, 4.455], "y": [-4.500, -3.375], "z": [0.0, 2.2]},
    },
    "fridge_area_floor": {
        "center": [3.25, -2.95, -0.05],
        "size": [2.50, 3.10, 0.10],
        "bounds": {"x": [2.0, 4.5], "y": [-4.5, -1.4], "z": [-0.1, 0.0]},
    },
}


def collision_object(name, spec, operation):
    obj = CollisionObject()
    obj.header.frame_id = "world"
    obj.id = name
    obj.operation = operation
    if operation == CollisionObject.ADD:
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(value) for value in spec["size"]]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = spec["center"]
        pose.orientation.w = 1.0
        obj.primitives = [primitive]
        obj.primitive_poses = [pose]
    return obj


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--remove", action="store_true")
    args = parser.parse_args()

    rclpy.init()
    node = Node("manage_fridge_collision_scene")
    apply_client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    get_client = node.create_client(GetPlanningScene, "/get_planning_scene")
    try:
        if not apply_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("/apply_planning_scene unavailable")
        if not get_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("/get_planning_scene unavailable")
        operation = CollisionObject.REMOVE if args.remove else CollisionObject.ADD
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [
            collision_object(name, spec, operation) for name, spec in OBJECTS.items()
        ]
        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = apply_client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError("MoveIt rejected planning-scene update")

        verify_request = GetPlanningScene.Request()
        verify_request.components.components = 16  # WORLD_OBJECT_GEOMETRY
        future = get_client.call_async(verify_request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        verify = future.result()
        if verify is None:
            raise RuntimeError("could not verify planning scene")
        live_ids = [obj.id for obj in verify.scene.world.collision_objects]
        expected = set(OBJECTS)
        verified = expected.isdisjoint(live_ids) if args.remove else expected.issubset(live_ids)
        result = {
            "status": "success" if verified else "verification_failed",
            "operation": "remove" if args.remove else "add",
            "moveit_only": True,
            "mujoco_state_changed": False,
            "geometry_source": "current stereo RGB-D; front plane x~=3.5825 m",
            "objects": OBJECTS,
            "live_world_object_ids": live_ids,
            "verified": verified,
        }
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
        print(json.dumps(result, indent=2, sort_keys=True))
        if not verified:
            raise RuntimeError("planning-scene object verification failed")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
