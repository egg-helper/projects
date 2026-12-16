#!/usr/bin/env python3
"""Build a conservative 2D ROS occupancy map from a completed kitchen scan.

Observed floor is free, observed low obstacles are occupied, and unseen cells
remain unknown. Cells traversed by the measured base trajectory are free.
This is a map preview for later navigation integration, not a Nav2 controller.
"""

import argparse
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np

from voxel_downsample_ply import read_ply

RESOLUTION = 0.05
MARGIN = 0.25
MIN_HITS = 3


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def make_map(scan_dir, output):
    report = json.loads((scan_dir / "scan.json").read_text())
    if report.get("status") != "complete":
        raise ValueError("scan is not complete")
    cloud_path = scan_dir / "mobile_expanded_world_1cm.ply"
    cloud, _ = read_ply(cloud_path)
    if not len(cloud):
        raise ValueError("point cloud is empty")
    x = cloud["x"].astype(np.float64)
    y = cloud["y"].astype(np.float64)
    z = cloud["z"].astype(np.float64)
    if not (np.isfinite(x).all() and np.isfinite(y).all() and np.isfinite(z).all()):
        raise ValueError("point cloud has non-finite coordinates")
    origin_x = math.floor((float(x.min()) - MARGIN) / RESOLUTION) * RESOLUTION
    origin_y = math.floor((float(y.min()) - MARGIN) / RESOLUTION) * RESOLUTION
    width = math.ceil((float(x.max()) + MARGIN - origin_x) / RESOLUTION)
    height = math.ceil((float(y.max()) + MARGIN - origin_y) / RESOLUTION)
    if width * height > 4_000_000:
        raise ValueError("unreasonably large occupancy grid")
    col = np.floor((x - origin_x) / RESOLUTION).astype(np.int32)
    row = np.floor((y - origin_y) / RESOLUTION).astype(np.int32)
    inside = (col >= 0) & (col < width) & (row >= 0) & (row < height)
    linear = row * width + col
    floor_hits = np.bincount(linear[inside & (z >= 0) & (z < 0.08)], minlength=width * height)
    obstacle_hits = np.bincount(linear[inside & (z >= 0.10) & (z < 0.80)], minlength=width * height)
    grid = np.full(width * height, -1, dtype=np.int8)
    grid[floor_hits >= MIN_HITS] = 0
    grid[obstacle_hits >= MIN_HITS] = 100
    trajectory = []
    with (scan_dir / "drive.jsonl").open() as stream:
        for line in stream:
            state = json.loads(line)["state"]["odom"]
            cx = int(math.floor((state["x"] - origin_x) / RESOLUTION))
            cy = int(math.floor((state["y"] - origin_y) / RESOLUTION))
            if not (0 <= cx < width and 0 <= cy < height):
                raise ValueError("measured robot pose is outside occupancy grid")
            grid[cy * width + cx] = 0
            trajectory.append((cx, cy))
    if not trajectory:
        raise ValueError("drive log has no robot trajectory")
    station_cells = []
    for view in report["views"]:
        pose = view["odom"]
        cx = int(math.floor((pose["x"] - origin_x) / RESOLUTION))
        cy = int(math.floor((pose["y"] - origin_y) / RESOLUTION))
        if not (0 <= cx < width and 0 <= cy < height):
            raise ValueError("station pose is outside occupancy grid")
        station_cells.append({"name": view["name"], "grid_xy": [cx, cy],
                              "occupancy": int(grid[cy * width + cx])})
    if any(s["occupancy"] != 0 for s in station_cells):
        raise ValueError("a visited station is not marked free")
    occupancy = grid.reshape(height, width)
    image = np.full((height, width), 205, dtype=np.uint8)
    image[occupancy == 0] = 254
    image[occupancy == 100] = 0
    image = np.flipud(image)
    output.mkdir(parents=True, exist_ok=False)
    if not cv2.imwrite(str(output / "map.pgm"), image):
        raise OSError("could not write map.pgm")
    (output / "map.yaml").write_text(
        f"image: map.pgm\nmode: trinary\nresolution: {RESOLUTION}\n"
        f"origin: [{origin_x:.4f}, {origin_y:.4f}, 0.0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )
    preview = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    for cx, cy in trajectory[::10]:
        cv2.circle(preview, (cx, height - 1 - cy), 1, (255, 180, 0), -1)
    for station in station_cells:
        cx, cy = station["grid_xy"]
        cv2.circle(preview, (cx, height - 1 - cy), 2, (0, 0, 255), -1)
    cv2.imwrite(str(output / "preview.png"), cv2.resize(preview, None, fx=5, fy=5, interpolation=cv2.INTER_NEAREST))
    summary = {"source_scan": str(scan_dir), "source_ply_sha256": sha256(cloud_path),
               "frame": "world", "resolution_m": RESOLUTION, "origin_xy": [origin_x, origin_y],
               "width": width, "height": height, "unknown_cells": int(np.count_nonzero(grid == -1)),
               "free_cells": int(np.count_nonzero(grid == 0)),
               "occupied_cells": int(np.count_nonzero(grid == 100)),
               "trajectory_ticks": len(trajectory), "stations": station_cells,
               "method": "floor z=[0,0.08), obstacle z=[0.10,0.80), >=3 cloud points per cell; measured base trajectory free",
               "scope": "preliminary observed-area map; no robot-footprint inflation or Nav2 controller"}
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan_dir", type=Path)
    parser.add_argument("output_dir", type=Path)
    args = parser.parse_args()
    summary = make_map(args.scan_dir.resolve(), args.output_dir.resolve())
    print(f"Map: {summary['width']}x{summary['height']} at {RESOLUTION} m/cell")
    print(f"free={summary['free_cells']} occupied={summary['occupied_cells']} unknown={summary['unknown_cells']}")
    print(f"Saved {args.output_dir.resolve()}/map.yaml and preview.png")


if __name__ == "__main__":
    main()
