#!/usr/bin/env python3
"""Capture synchronized left/right RGB-D and robot masks; fuse a clean PLY.

Read-only robot operation: subscribes to camera and TF topics only. It never
publishes motion, arm, gripper, planning, or mapping commands.

Requirements:
- left and right color, depth, CameraInfo, and robot masks share one exact stamp;
- all four streams have matching frame ids per camera;
- an exact-time world <- optical-frame TF is available for each camera;
- a dynamic TF must report the requested camera stamp; a static TF (stamp 0)
  is accepted as time-invariant.

Dependencies: rclpy, tf2_ros, sensor_msgs, cv_bridge, numpy, OpenCV, PyYAML.
"""

import argparse
import json
import math
import os
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener


CAMERAS = ("robot0_agentview_left", "robot0_agentview_right")


def stamp_ns(msg) -> int:
    stamp = msg.header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def stamp_dict(ns: int):
    return {"sec": ns // 1_000_000_000, "nanosec": ns % 1_000_000_000}


def quaternion_matrix(x: float, y: float, z: float, w: float):
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not np.isfinite(norm) or norm < 1e-12:
        raise ValueError("invalid zero/non-finite TF quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


class Capture(Node):
    def __init__(self, entries) -> None:
        super().__init__("capture_stereo_robot_filtered")
        self.entries = entries
        self.messages = {
            name: {"color": {}, "depth": {}, "info": {}, "mask": {}} for name in CAMERAS
        }
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._camera_subscriptions = []
        for name in CAMERAS:
            entry = entries[name]
            self._camera_subscriptions.append(
                self.create_subscription(
                    Image,
                    entry["color"],
                    lambda msg, n=name: self.messages[n]["color"].__setitem__(
                        stamp_ns(msg), msg
                    ),
                    5,
                )
            )
            self._camera_subscriptions.append(
                self.create_subscription(
                    Image,
                    entry["depth"],
                    lambda msg, n=name: self.messages[n]["depth"].__setitem__(
                        stamp_ns(msg), msg
                    ),
                    5,
                )
            )
            self._camera_subscriptions.append(
                self.create_subscription(
                    CameraInfo,
                    entry["info"],
                    lambda msg, n=name: self.messages[n]["info"].__setitem__(
                        stamp_ns(msg), msg
                    ),
                    5,
                )
            )
            self._camera_subscriptions.append(
                self.create_subscription(
                    Image,
                    f"/{name}/segmentation/robot_mask",
                    lambda msg, n=name: self.messages[n]["mask"].__setitem__(
                        stamp_ns(msg), msg
                    ),
                    5,
                )
            )

    def matching_stamps(self, name):
        streams = self.messages[name]
        return sorted(set(streams["color"]) & set(streams["depth"])
                      & set(streams["info"]) & set(streams["mask"]))

    def common_camera_stamp(self):
        return sorted(set(self.matching_stamps(CAMERAS[0])) & set(self.matching_stamps(CAMERAS[1])))

    def spin_until(self, predicate, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        return False


def load_manifest():
    materials = Path(os.environ.get("OPENRUA_MATERIALS", "/robot"))
    manifest = yaml.safe_load((materials / "machine.yaml").read_text())
    world = manifest.get("frames", {}).get("world")
    if not world:
        raise RuntimeError("machine manifest has no frames.world")
    entries = {}
    for sensor in manifest.get("sensors", []):
        if sensor.get("kind") == "camera" and sensor.get("name") in CAMERAS:
            entries[sensor["name"]] = sensor
    missing = [name for name in CAMERAS if name not in entries]
    if missing:
        raise RuntimeError(f"camera entries missing from manifest: {missing}")
    for name, entry in entries.items():
        if not entry.get("depth_aligned", False):
            raise RuntimeError(f"{name} depth is not declared aligned to color")
        if entry.get("depth_encoding") not in ("32FC1", "16UC1"):
            raise RuntimeError(f"unsupported manifest depth encoding for {name}")
    return world, entries


def camera_info_dict(msg: CameraInfo):
    return {
        "stamp": stamp_dict(stamp_ns(msg)),
        "frame_id": msg.header.frame_id,
        "height": msg.height,
        "width": msg.width,
        "distortion_model": msg.distortion_model,
        "d": list(msg.d),
        "k": list(msg.k),
        "r": list(msg.r),
        "p": list(msg.p),
        "binning_x": msg.binning_x,
        "binning_y": msg.binning_y,
        "roi": {
            "x_offset": msg.roi.x_offset,
            "y_offset": msg.roi.y_offset,
            "height": msg.roi.height,
            "width": msg.roi.width,
            "do_rectify": msg.roi.do_rectify,
        },
    }


def transform_dict(transform, requested_stamp_ns: int):
    t = transform.transform.translation
    q = transform.transform.rotation
    returned_ns = stamp_ns(transform)
    rotation = quaternion_matrix(q.x, q.y, q.z, q.w)
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = [t.x, t.y, t.z]
    return matrix, {
        "target_frame": transform.header.frame_id,
        "source_frame": transform.child_frame_id,
        "requested_stamp": stamp_dict(requested_stamp_ns),
        "returned_stamp": stamp_dict(returned_ns),
        "static": returned_ns == 0,
        "translation_xyz": [t.x, t.y, t.z],
        "quaternion_xyzw": [q.x, q.y, q.z, q.w],
        "matrix_row_major": matrix.tolist(),
    }


def depth_to_meters(depth, encoding: str):
    if encoding == "32FC1":
        return np.asarray(depth, dtype=np.float32)
    if encoding == "16UC1":
        return np.asarray(depth, dtype=np.float32) * 0.001
    raise ValueError(f"unsupported depth encoding {encoding!r}")


def project(depth_m, rgb_bgr, info: CameraInfo, world_from_camera, robot_mask):
    if depth_m.shape != (info.height, info.width):
        raise ValueError("depth dimensions do not match CameraInfo")
    if rgb_bgr.shape[:2] != depth_m.shape:
        raise ValueError("RGB and aligned depth dimensions do not match")
    if robot_mask.shape != depth_m.shape:
        raise ValueError("robot mask dimensions do not match aligned depth")
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    if not all(np.isfinite([fx, fy, cx, cy])) or fx <= 0 or fy <= 0:
        raise ValueError("invalid CameraInfo intrinsics")
    valid = np.isfinite(depth_m) & (depth_m > 0.0) & (robot_mask == 0)
    rows, cols = np.nonzero(valid)
    z = depth_m[rows, cols].astype(np.float64)
    x = (cols.astype(np.float64) - cx) * z / fx
    y = (rows.astype(np.float64) - cy) * z / fy
    camera_points = np.column_stack((x, y, z))
    world_points = camera_points @ world_from_camera[:3, :3].T + world_from_camera[:3, 3]
    colors_rgb = rgb_bgr[rows, cols, ::-1].astype(np.uint8)
    return world_points.astype(np.float32), colors_rgb, valid


def write_binary_ply(path: Path, points, colors, comments):
    if len(points) != len(colors):
        raise ValueError("point/color count mismatch")
    header = [
        "ply",
        "format binary_little_endian 1.0",
        *[f"comment {comment}" for comment in comments],
        f"element vertex {len(points)}",
        "property float x",
        "property float y",
        "property float z",
        "property uchar red",
        "property uchar green",
        "property uchar blue",
        "end_header",
        "",
    ]
    vertices = np.empty(
        len(points),
        dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
               ("red", "u1"), ("green", "u1"), ("blue", "u1")],
    )
    vertices["x"], vertices["y"], vertices["z"] = points.T
    vertices["red"], vertices["green"], vertices["blue"] = colors.T
    with path.open("wb") as stream:
        stream.write("\n".join(header).encode("ascii"))
        vertices.tofile(stream)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=20.0)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    metadata_path = args.output_dir / "metadata.json"
    metadata = {
        "status": "started",
        "scope": "current-view local point cloud, not a complete room map",
    }

    node = None
    rclpy.init()
    try:
        world, entries = load_manifest()
        node = Capture(entries)
        if not node.spin_until(lambda: len(node.common_camera_stamp()) > 0, args.timeout):
            raise RuntimeError(
                "no exact common stamp across left/right RGB, depth, CameraInfo, and robot masks"
            )
        common_stamp_ns = node.common_camera_stamp()[-1]
        captures = {}
        frames = {}
        for name in CAMERAS:
            streams = node.messages[name]
            color = streams["color"][common_stamp_ns]
            depth = streams["depth"][common_stamp_ns]
            info = streams["info"][common_stamp_ns]
            mask = streams["mask"][common_stamp_ns]
            if not (
                color.header.frame_id == depth.header.frame_id
                == info.header.frame_id == mask.header.frame_id
            ):
                raise RuntimeError(
                    f"{name} frame mismatch: color={color.header.frame_id!r}, "
                    f"depth={depth.header.frame_id!r}, info={info.header.frame_id!r}, "
                    f"mask={mask.header.frame_id!r}"
                )
            if mask.encoding != "mono8":
                raise RuntimeError(f"{name} mask encoding is {mask.encoding}, expected mono8")
            if depth.encoding != entries[name]["depth_encoding"]:
                raise RuntimeError(
                    f"{name} depth encoding mismatch: live={depth.encoding}, "
                    f"manifest={entries[name]['depth_encoding']}"
                )
            captures[name] = (color, depth, info, mask)
            frames[name] = info.header.frame_id

        requested_time = Time(nanoseconds=common_stamp_ns)
        transforms = {}
        for name in CAMERAS:
            frame = frames[name]
            if not node.spin_until(
                lambda f=frame: node.tf_buffer.can_transform(
                    world, f, requested_time, timeout=Duration(seconds=0.0)
                ),
                args.timeout,
            ):
                raise RuntimeError(
                    f"no exact TF available for {world} <- {frame} at "
                    f"{stamp_dict(common_stamp_ns)}"
                )
            try:
                transform = node.tf_buffer.lookup_transform(
                    world, frame, requested_time, timeout=Duration(seconds=2.0)
                )
            except TransformException as exc:
                raise RuntimeError(
                    f"exact TF lookup failed for {world} <- {frame}: {exc}"
                ) from exc
            returned_ns = stamp_ns(transform)
            if returned_ns not in (0, common_stamp_ns):
                raise RuntimeError(
                    f"TF timestamp mismatch for {name}: requested "
                    f"{common_stamp_ns}, returned {returned_ns}"
                )
            transforms[name] = transform_dict(transform, common_stamp_ns)

        bridge = CvBridge()
        all_points = []
        all_colors = []
        camera_metadata = {}
        for name in CAMERAS:
            color_msg, depth_msg, info_msg, mask_msg = captures[name]
            rgb_bgr = bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
            raw_depth = bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
            robot_mask = bridge.imgmsg_to_cv2(mask_msg, desired_encoding="mono8")
            if not np.isin(robot_mask, (0, 255)).all():
                raise RuntimeError(f"{name} robot mask contains values beyond 0 and 255")
            depth_m = depth_to_meters(raw_depth, depth_msg.encoding)
            matrix, tf_metadata = transforms[name]
            points, colors, valid = project(depth_m, rgb_bgr, info_msg, matrix, robot_mask)
            if not np.isfinite(points).all():
                raise RuntimeError(f"{name} projection produced non-finite world points")

            prefix = "left" if name.endswith("left") else "right"
            if not cv2.imwrite(str(args.output_dir / f"{prefix}_rgb.png"), rgb_bgr):
                raise RuntimeError(f"could not write {prefix}_rgb.png")
            np.save(args.output_dir / f"{prefix}_depth_raw.npy", raw_depth)
            if not cv2.imwrite(str(args.output_dir / f"{prefix}_robot_mask.png"), robot_mask):
                raise RuntimeError(f"could not write {prefix}_robot_mask.png")
            (args.output_dir / f"{prefix}_camera_info.json").write_text(
                json.dumps(camera_info_dict(info_msg), indent=2, sort_keys=True) + "\n"
            )

            valid_depth_mask = np.isfinite(depth_m) & (depth_m > 0.0)
            valid_depth = depth_m[valid_depth_mask]
            camera_metadata[name] = {
                "topics": {
                    "color": entries[name]["color"],
                    "depth": entries[name]["depth"],
                    "camera_info": entries[name]["info"],
                    "robot_mask": f"/{name}/segmentation/robot_mask",
                },
                "stamp": stamp_dict(common_stamp_ns),
                "frame_id": info_msg.header.frame_id,
                "color_encoding_live": color_msg.encoding,
                "depth_encoding_live": depth_msg.encoding,
                "raw_depth_file": f"{prefix}_depth_raw.npy",
                "rgb_file": f"{prefix}_rgb.png",
                "camera_info_file": f"{prefix}_camera_info.json",
                "image_pixels": int(depth_m.size),
                "valid_depth_points": int(valid_depth_mask.sum()),
                "retained_non_robot_points": int(valid.sum()),
                "robot_mask_pixels": int(np.count_nonzero(robot_mask)),
                "invalid_depth_points": int(depth_m.size - valid_depth_mask.sum()),
                "depth_m_min": float(valid_depth.min()),
                "depth_m_max": float(valid_depth.max()),
                "transform": tf_metadata,
            }
            all_points.append(points)
            all_colors.append(colors)

        fused_points = np.concatenate(all_points, axis=0)
        fused_colors = np.concatenate(all_colors, axis=0)
        ply_path = args.output_dir / "left_right_local_world_no_robot.ply"
        write_binary_ply(
            ply_path,
            fused_points,
            fused_colors,
            [
                "OpenRUA current-view local point cloud; NOT a complete room map",
                f"frame {world}",
                f"stamp {common_stamp_ns // 1_000_000_000}."
                f"{common_stamp_ns % 1_000_000_000:09d}",
                "filter finite positive depth and robot mask; no crop, voxel, or deduplication",
            ],
        )
        bbox_min = fused_points.min(axis=0).astype(float).tolist()
        bbox_max = fused_points.max(axis=0).astype(float).tolist()
        metadata.update(
            {
                "status": "success",
                "world_frame": world,
                "common_stamp": stamp_dict(common_stamp_ns),
                "cameras": camera_metadata,
                "fusion": {
                    "method": "concatenate exact-time world-frame points from both aligned RGB-D cameras",
                    "ply_file": ply_path.name,
                    "ply_format": "binary_little_endian 1.0, XYZ float32 + RGB uint8",
                    "input_valid_points": int(sum(len(points) for points in all_points)),
                    "output_points": int(len(fused_points)),
                    "bounding_box_world_min_xyz": bbox_min,
                    "bounding_box_world_max_xyz": bbox_max,
                    "overlap_deduplicated": False,
                    "voxel_downsampled": False,
                },
                "filtering": {
                    "kept": "finite depth strictly greater than zero, robot mask 0",
                    "removed": "NaN, +/-Inf, depth <= 0, and robot mask 255",
                    "range_crop": None,
                    "spatial_crop": None,
                    "robot_self_filter": "exact-stamp MuJoCo geom ancestry mask, 255 excluded",
                    "outlier_filter": False,
                    "voxel_size": None,
                },
            }
        )
        metadata_path.write_text(json.dumps(metadata, indent=2, sort_keys=True) + "\n")
        print(json.dumps(metadata, indent=2, sort_keys=True))
        return 0
    except Exception as exc:
        metadata.update({"status": "failed", "error": str(exc)})
        metadata_path.write_text(json.dumps(metadata, indent=2, sort_keys=True) + "\n")
        print(json.dumps(metadata, indent=2, sort_keys=True))
        return 3
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
