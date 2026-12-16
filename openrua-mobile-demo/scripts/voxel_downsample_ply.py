#!/usr/bin/env python3
"""Voxel-downsample an XYZRGB binary little-endian PLY without semantic filtering.

For each occupied world-aligned voxel, writes the centroid of its input XYZ
points and the rounded mean RGB color. The input is read-only and retained.
"""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


VERTEX_DTYPE = np.dtype(
    [
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("red", "u1"),
        ("green", "u1"),
        ("blue", "u1"),
    ]
)


EXPECTED_PROPERTIES = [
    "property float x",
    "property float y",
    "property float z",
    "property uchar red",
    "property uchar green",
    "property uchar blue",
]


def sha256(path: Path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def read_ply(path: Path):
    with path.open("rb") as stream:
        header = []
        while True:
            line = stream.readline()
            if not line:
                raise ValueError("PLY ended before end_header")
            decoded = line.decode("ascii").rstrip("\r\n")
            header.append(decoded)
            if decoded == "end_header":
                break
        if not header or header[0] != "ply":
            raise ValueError("not a PLY file")
        if "format binary_little_endian 1.0" not in header:
            raise ValueError("only binary_little_endian PLY 1.0 is supported")
        vertex_lines = [line for line in header if line.startswith("element vertex ")]
        if len(vertex_lines) != 1:
            raise ValueError("expected exactly one vertex element")
        count = int(vertex_lines[0].split()[-1])
        first_property = next(i for i, line in enumerate(header) if line.startswith("property "))
        properties = [line for line in header[first_property:] if line.startswith("property ")]
        if properties != EXPECTED_PROPERTIES:
            raise ValueError(f"unexpected PLY vertex properties: {properties}")
        vertices = np.fromfile(stream, dtype=VERTEX_DTYPE)
    if len(vertices) != count:
        raise ValueError(f"declared {count} vertices but read {len(vertices)}")
    return vertices, header


def downsample(vertices, voxel_size: float):
    points = np.column_stack((vertices["x"], vertices["y"], vertices["z"])).astype(
        np.float64
    )
    colors = np.column_stack(
        (vertices["red"], vertices["green"], vertices["blue"])
    ).astype(np.float64)
    if not np.isfinite(points).all():
        raise ValueError("input contains non-finite XYZ coordinates")
    voxel_index = np.floor(points / voxel_size).astype(np.int64)
    order = np.lexsort((voxel_index[:, 2], voxel_index[:, 1], voxel_index[:, 0]))
    sorted_index = voxel_index[order]
    boundaries = np.any(np.diff(sorted_index, axis=0) != 0, axis=1)
    starts = np.concatenate(([0], np.flatnonzero(boundaries) + 1))
    ends = np.concatenate((starts[1:], [len(order)]))
    counts = ends - starts
    sorted_points = points[order]
    sorted_colors = colors[order]
    centroids = np.add.reduceat(sorted_points, starts, axis=0) / counts[:, None]
    mean_colors = np.add.reduceat(sorted_colors, starts, axis=0) / counts[:, None]
    mean_colors = np.clip(np.rint(mean_colors), 0, 255).astype(np.uint8)

    output = np.empty(len(starts), dtype=VERTEX_DTYPE)
    output["x"], output["y"], output["z"] = centroids.astype(np.float32).T
    output["red"], output["green"], output["blue"] = mean_colors.T
    return output, counts


def write_ply(path: Path, vertices, voxel_size: float, input_name: str):
    comments = [
        "OpenRUA current-view local point cloud; NOT a complete room map or semantic map",
        f"source {input_name}",
        f"world-aligned voxel size {voxel_size:.6f} m",
        "XYZ is voxel centroid; RGB is rounded mean color",
        "no semantic, instance, robot-self, crop, color, or bounding-box filtering",
        "points belonging to the robot may remain",
    ]
    header = [
        "ply",
        "format binary_little_endian 1.0",
        *[f"comment {comment}" for comment in comments],
        f"element vertex {len(vertices)}",
        *EXPECTED_PROPERTIES,
        "end_header",
        "",
    ]
    with path.open("wb") as stream:
        stream.write("\n".join(header).encode("ascii"))
        vertices.tofile(stream)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--voxel-size", type=float, default=0.01)
    parser.add_argument("--capture-metadata", type=Path, help="acquisition metadata for the input PLY")
    parser.add_argument("--metadata", type=Path, required=True)
    args = parser.parse_args()
    if args.voxel_size <= 0:
        raise SystemExit("voxel size must be positive")
    if args.input.resolve() == args.output.resolve():
        raise SystemExit("output must differ from input; the original is retained")

    source_filter = None
    if args.capture_metadata:
        capture = json.loads(args.capture_metadata.read_text())
        if capture.get("status") != "success" or capture.get("fusion", {}).get("ply_file") != args.input.name:
            parser.error("capture metadata does not identify the input PLY")
        cameras = capture.get("cameras", {})
        if cameras and all(camera.get("topics", {}).get("robot_mask") for camera in cameras.values()):
            source_filter = capture.get("filtering", {}).get("robot_self_filter")

    input_hash_before = sha256(args.input)
    vertices, input_header = read_ply(args.input)
    output, counts = downsample(vertices, args.voxel_size)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_ply(args.output, output, args.voxel_size, args.input.name)
    input_hash_after = sha256(args.input)
    if input_hash_before != input_hash_after:
        raise RuntimeError("input checksum changed unexpectedly")

    output_check, output_header = read_ply(args.output)
    if len(output_check) != len(output):
        raise RuntimeError("output PLY verification count mismatch")
    points = np.column_stack((output["x"], output["y"], output["z"]))
    metadata = {
        "status": "success",
        "scope": "current-view local point cloud; not a complete room map or semantic map",
        "input": {
            "path": str(args.input),
            "points": int(len(vertices)),
            "sha256_before": input_hash_before,
            "sha256_after": input_hash_after,
            "retained_unchanged": True,
        },
        "output": {
            "path": str(args.output),
            "points": int(len(output)),
            "sha256": sha256(args.output),
            "format": "binary_little_endian PLY 1.0, XYZ float32 + RGB uint8",
            "verified_vertex_count": int(len(output_check)),
            "bounding_box_min_xyz": points.min(axis=0).astype(float).tolist(),
            "bounding_box_max_xyz": points.max(axis=0).astype(float).tolist(),
        },
        "voxel_filter": {
            "voxel_size_m": args.voxel_size,
            "coordinate_frame": "world",
            "grid_origin_xyz": [0.0, 0.0, 0.0],
            "voxel_index": "floor(XYZ / voxel_size)",
            "output_xyz": "centroid of all input points in each occupied voxel",
            "output_rgb": "rounded arithmetic mean of uint8 RGB in each occupied voxel",
            "occupied_voxels": int(len(output)),
            "mean_input_points_per_voxel": float(counts.mean()),
            "max_input_points_in_voxel": int(counts.max()),
        },
        "robot_self_filter": {
            "applied": False,
            "reason": "No simulator segmentation labels or timestamped complete PandaOmron body geometry were stored with this observation. The PLY contains only XYZRGB. Color or arbitrary spatial boxes are not reliable robot identifiers.",
            "points_that_may_remain": "Any visible robot surface, including Panda arm links, wrist/hand, gripper, and any visible mobile-base surface.",
        },
        "other_filters": {
            "semantic_filter": False,
            "instance_filter": False,
            "color_filter": False,
            "bounding_box_filter": False,
            "outlier_filter": False,
            "range_filter": False,
        },
        "input_header": input_header,
        "output_header": output_header,
    }
    if source_filter:
        metadata["robot_self_filter"] = {
            "applied": True,
            "stage": "input acquisition",
            "method": source_filter,
        }
    args.metadata.write_text(json.dumps(metadata, indent=2, sort_keys=True) + "\n")
    print(json.dumps(metadata, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
