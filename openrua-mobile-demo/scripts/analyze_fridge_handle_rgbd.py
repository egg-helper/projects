#!/usr/bin/env python3
"""Analyze a saved synchronized stereo RGB-D capture around a refrigerator.

The script projects both views into world coordinates, reports the dominant
front-facing depth layers in a configurable refrigerator crop, and exports a
colored crop PLY.  It is deliberately diagnostic: it does not invent a handle
pose when the visible 3-D points do not isolate one unambiguously.

Dependencies: Python 3, NumPy, OpenCV.
"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def project(prefix, root, metadata):
    info = json.loads((root / f"{prefix}_camera_info.json").read_text())
    depth = np.load(root / f"{prefix}_depth_raw.npy").astype(np.float64)
    rgb = cv2.imread(str(root / f"{prefix}_rgb.png"), cv2.IMREAD_COLOR)
    mask = cv2.imread(str(root / f"{prefix}_robot_mask.png"), cv2.IMREAD_GRAYSCALE)
    name = "robot0_agentview_left" if prefix == "left" else "robot0_agentview_right"
    matrix = np.asarray(
        metadata["cameras"][name]["transform"]["matrix_row_major"], dtype=np.float64
    )
    fx, fy, cx, cy = info["k"][0], info["k"][4], info["k"][2], info["k"][5]
    valid = np.isfinite(depth) & (depth > 0.0) & (mask == 0)
    rows, cols = np.nonzero(valid)
    z = depth[rows, cols]
    points_camera = np.column_stack(
        ((cols - cx) * z / fx, (rows - cy) * z / fy, z)
    )
    points_world = points_camera @ matrix[:3, :3].T + matrix[:3, 3]
    colors = rgb[rows, cols, ::-1]
    pixels = np.column_stack((cols, rows))
    return points_world, colors, pixels


def write_ply(path, points, colors):
    header = [
        "ply",
        "format binary_little_endian 1.0",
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
        dtype=[
            ("x", "<f4"),
            ("y", "<f4"),
            ("z", "<f4"),
            ("red", "u1"),
            ("green", "u1"),
            ("blue", "u1"),
        ],
    )
    vertices["x"], vertices["y"], vertices["z"] = points.T
    vertices["red"], vertices["green"], vertices["blue"] = colors.T
    with path.open("wb") as stream:
        stream.write("\n".join(header).encode("ascii"))
        vertices.tofile(stream)


def histogram_peaks(values, low, high, bin_size):
    edges = np.arange(low, high + bin_size, bin_size)
    counts, edges = np.histogram(values, bins=edges)
    order = np.argsort(counts)[::-1]
    peaks = []
    for index in order:
        center = 0.5 * (edges[index] + edges[index + 1])
        if any(abs(center - peak["center_m"]) < 2.5 * bin_size for peak in peaks):
            continue
        peaks.append(
            {
                "center_m": float(center),
                "count": int(counts[index]),
                "range_m": [float(edges[index]), float(edges[index + 1])],
            }
        )
        if len(peaks) == 8:
            break
    return peaks


def connected_components_yz(points, voxel=0.01, min_points=20):
    """Return simple 8-connected YZ voxel components with metric bounds."""
    if len(points) == 0:
        return []
    cells = np.floor(points[:, 1:3] / voxel).astype(np.int64)
    unique, inverse = np.unique(cells, axis=0, return_inverse=True)
    lookup = {tuple(cell): index for index, cell in enumerate(unique)}
    unseen = set(range(len(unique)))
    components = []
    while unseen:
        seed = unseen.pop()
        stack = [seed]
        cell_indices = [seed]
        while stack:
            current = stack.pop()
            cy, cz = unique[current]
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    if dy == 0 and dz == 0:
                        continue
                    neighbor = lookup.get((int(cy + dy), int(cz + dz)))
                    if neighbor is not None and neighbor in unseen:
                        unseen.remove(neighbor)
                        stack.append(neighbor)
                        cell_indices.append(neighbor)
        selected = np.isin(inverse, cell_indices)
        component = points[selected]
        if len(component) < min_points:
            continue
        components.append(
            {
                "point_count": int(len(component)),
                "centroid_xyz_m": component.mean(axis=0).tolist(),
                "median_xyz_m": np.median(component, axis=0).tolist(),
                "min_xyz_m": component.min(axis=0).tolist(),
                "max_xyz_m": component.max(axis=0).tolist(),
                "extent_xyz_m": np.ptp(component, axis=0).tolist(),
                "yz_voxel_m": voxel,
            }
        )
    return sorted(components, key=lambda item: item["point_count"], reverse=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("capture", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--x", nargs=2, type=float, default=(3.0, 3.8))
    parser.add_argument("--y", nargs=2, type=float, default=(-3.7, -2.6))
    parser.add_argument("--z", nargs=2, type=float, default=(0.7, 2.2))
    parser.add_argument("--bin", type=float, default=0.005)
    args = parser.parse_args()

    metadata = json.loads((args.capture / "metadata.json").read_text())
    projected = [project(prefix, args.capture, metadata) for prefix in ("left", "right")]
    points = np.concatenate([item[0] for item in projected])
    colors = np.concatenate([item[1] for item in projected])
    crop_mask = (
        (points[:, 0] >= args.x[0])
        & (points[:, 0] <= args.x[1])
        & (points[:, 1] >= args.y[0])
        & (points[:, 1] <= args.y[1])
        & (points[:, 2] >= args.z[0])
        & (points[:, 2] <= args.z[1])
    )
    crop = points[crop_mask]
    crop_colors = colors[crop_mask]
    if len(crop) == 0:
        raise RuntimeError("configured refrigerator crop contains no RGB-D points")

    # The robot is on the lower-x side and faces approximately +x.  Handles
    # should therefore be a small, isolated lower-x layer in front of the
    # broad door plane.  We only report layers here; semantic selection remains
    # a separate, reviewable decision.
    protrusion_mask = (
        (crop[:, 0] >= 3.50)
        & (crop[:, 0] <= 3.555)
        & (crop[:, 2] >= 1.05)
        & (crop[:, 2] <= 1.72)
    )
    protrusions = crop[protrusion_mask]
    result = {
        "status": "diagnostic_only",
        "capture": str(args.capture),
        "crop_bounds_world_m": {"x": args.x, "y": args.y, "z": args.z},
        "crop_point_count": int(len(crop)),
        "crop_min_xyz_m": crop.min(axis=0).tolist(),
        "crop_max_xyz_m": crop.max(axis=0).tolist(),
        "x_histogram_bin_m": args.bin,
        "dominant_x_layers": histogram_peaks(crop[:, 0], args.x[0], args.x[1], args.bin),
        "protrusion_candidate_rule": {
            "x_m": [3.50, 3.555],
            "z_m": [1.05, 1.72],
            "note": "lower-x layers 2.5-8 cm in front of the broad x~=3.5825 m door plane",
        },
        "protrusion_candidate_count": int(len(protrusions)),
        "protrusion_components_yz": connected_components_yz(protrusions),
        "handle_pose_validated": False,
        "reason": "depth-layer report alone cannot assign door versus handle semantics",
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_ply(args.output.with_suffix(".ply"), crop, crop_colors)
    args.output.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
