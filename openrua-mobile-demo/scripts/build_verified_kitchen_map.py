#!/usr/bin/env python3
"""Reconcile a kitchen occupancy map with the measured mobile-base sweep.

The resulting map and route graph describe one fixed RoboCasa scene. A recorded
collision-free base pose is stronger evidence about its footprint than sparse
RGB-D obstacle points. Unknown cells outside the sweep stay unknown.
"""

import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
import yaml


def footprint(xml_path):
    root = ET.parse(xml_path).getroot()
    body = root.find('.//body[@name="wheeled_base"]')
    if body is None:
        raise ValueError("Omron wheeled_base body missing")
    geom = body.find('./geom[@name="pedestal_feet_col"]')
    if geom is None or geom.get("type") != "box":
        raise ValueError("Omron collision box missing")
    offset = np.fromstring(body.get("pos", ""), sep=" ")
    center = np.fromstring(geom.get("pos", "0 0 0"), sep=" ")
    half = np.fromstring(geom.get("size", ""), sep=" ")
    if offset.size != 3 or center.size != 3 or half.size != 3:
        raise ValueError("invalid Omron collision geometry")
    xy = offset[:2] + center[:2]
    return [float(xy[0] - half[0]), float(xy[0] + half[0]),
            float(xy[1] - half[1]), float(xy[1] + half[1])]


def cell(config, shape, x, y):
    ox, oy = config["origin"][:2]
    resolution = float(config["resolution"])
    col = math.floor((x - ox) / resolution)
    row = math.floor((y - oy) / resolution)
    if not (0 <= col < shape[1] and 0 <= row < shape[0]):
        raise ValueError(f"pose ({x:.3f}, {y:.3f}) outside map")
    return col, row


def sweep_mask(shape, config, poses, bounds):
    height, width = shape
    ox, oy = config["origin"][:2]
    resolution = float(config["resolution"])
    radius = math.hypot(max(abs(bounds[0]), abs(bounds[1])),
                        max(abs(bounds[2]), abs(bounds[3]))) + resolution
    mask = np.zeros(shape, dtype=np.uint8)
    for pose in poses:
        x, y, yaw = float(pose["x"]), float(pose["y"]), float(pose["yaw_rad"])
        c0 = max(0, math.floor((x - radius - ox) / resolution))
        c1 = min(width, math.ceil((x + radius - ox) / resolution) + 1)
        r0 = max(0, math.floor((y - radius - oy) / resolution))
        r1 = min(height, math.ceil((y + radius - oy) / resolution) + 1)
        rows, cols = np.mgrid[r0:r1, c0:c1]
        dx = ox + (cols + 0.5) * resolution - x
        dy = oy + (rows + 0.5) * resolution - y
        c, s = math.cos(yaw), math.sin(yaw)
        local_x = c * dx + s * dy
        local_y = -s * dx + c * dy
        covered = ((bounds[0] <= local_x) & (local_x <= bounds[1]) &
                   (bounds[2] <= local_y) & (local_y <= bounds[3]))
        mask[r0:r1, c0:c1] |= covered.astype(np.uint8)
    return mask.astype(bool)


def load_poses(scan_dir, views):
    poses = [view["odom"] for view in views]
    trace = []
    with (scan_dir / "drive.jsonl").open() as stream:
        for line in stream:
            state = json.loads(line)["state"]
            poses.append(state["odom"])
            trace.append(state)
    if len(poses) < 100:
        raise ValueError("measured drive trajectory is missing")
    return poses, trace


def stamp(view):
    value = view["stamp"]
    return float(value["sec"]) + float(value["nanosec"]) * 1e-9


def build_graph(views, semantic, trace):
    nodes = []
    for view in views:
        odom = view["odom"]
        nodes.append({"name": view["name"],
                      "world_xy": [round(float(odom["x"]), 4), round(float(odom["y"]), 4)],
                      "yaw_rad": round(float(odom["yaw_rad"]), 5),
                      "observed_cloud_points": view["points"]})
    by_name = {node["name"]: node for node in nodes}
    edges = []
    for index, (a, b) in enumerate(zip(nodes, nodes[1:])):
        start_time, end_time = stamp(views[index]), stamp(views[index + 1])
        measured = [a["world_xy"]]
        measured.extend([state["odom"]["x"], state["odom"]["y"]]
                        for state in trace if start_time < state["stamp"] <= end_time)
        measured.append(b["world_xy"])
        if len(measured) < 3:
            raise ValueError(f"no measured motion between {a['name']} and {b['name']}")
        length = sum(math.dist(p, q) for p, q in zip(measured, measured[1:]))
        sampled = [measured[0]]
        for point in measured[1:-1]:
            if math.dist(sampled[-1], point) >= 0.05:
                sampled.append(point)
        sampled.append(measured[-1])
        edges.append({"from": a["name"], "to": b["name"],
                      "length_m": round(length, 4),
                      "measured_path_xy": [[round(float(x), 4), round(float(y), 4)]
                                           for x, y in sampled],
                      "evidence": "measured route, forward direction"})
    targets = []
    for obj in semantic["objects"]:
        evidence = [row for row in semantic["observations"]
                    if row["label"] == obj["label"] and
                    math.dist(row["world_xyz"], obj["world_xyz"]) <= 0.5]
        stations = sorted({row["station"] for row in evidence if row["station"] in by_name})
        if not stations:
            continue
        station = min(stations, key=lambda name:
                      math.dist(by_name[name]["world_xy"], obj["world_xyz"][:2]))
        targets.append({"id": obj["id"], "label": obj["label"],
                        "object_surface_xyz": obj["world_xyz"],
                        "observation_station": station,
                        "supporting_views": len(evidence),
                        "score_max": obj["score_max"],
                        "note": "navigate to observed station, never to object surface"})
    return {"frame": "world", "nodes": nodes, "edges": edges, "targets": targets,
            "scope": "historically traversed waypoint graph; no arbitrary-goal planner or live obstacle avoidance"}


def plan(graph, label):
    matches = [target for target in graph["targets"] if target["label"] == label]
    if not matches:
        raise ValueError(f"label {label!r} has no observed station")
    target = max(matches, key=lambda item: (item["supporting_views"], item["score_max"]))
    start = graph["nodes"][0]["name"]
    goal = target["observation_station"]
    distances = {start: 0.0}
    parents = {}
    remaining = set(node["name"] for node in graph["nodes"])
    while remaining:
        reachable = [name for name in remaining if name in distances]
        if not reachable:
            break
        current = min(reachable, key=distances.get)
        remaining.remove(current)
        if current == goal:
            break
        for edge in graph["edges"]:
            if edge["from"] == current and edge["to"] in remaining:
                candidate = distances[current] + edge["length_m"]
                if candidate < distances.get(edge["to"], math.inf):
                    distances[edge["to"]] = candidate
                    parents[edge["to"]] = current
    if goal not in distances:
        raise ValueError(f"no measured forward route to {goal}")
    route = [goal]
    while route[-1] != start:
        route.append(parents[route[-1]])
    route.reverse()
    return {"target_label": label, "target_id": target["id"],
            "goal_station": goal, "station_route": route,
            "measured_edge_distance_m": round(distances[goal], 3),
            "requires_start_pose_check": True,
            "execution": "plan only; controller not started"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan", type=Path, required=True)
    parser.add_argument("--nav-map", type=Path, required=True)
    parser.add_argument("--semantic", type=Path, required=True)
    parser.add_argument("--base-xml", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--target", default="refrigerator")
    args = parser.parse_args()
    scan, nav, output = args.scan.resolve(), args.nav_map.resolve(), args.output.resolve()
    if output.exists():
        parser.error(f"output exists: {output}")
    report = json.loads((scan / "scan.json").read_text())
    if report.get("status") != "complete":
        raise ValueError("scan is incomplete")
    semantic = json.loads(args.semantic.read_text())
    if Path(semantic["navigation_map"]).resolve() != nav:
        raise ValueError("semantic landmarks and occupancy map refer to different runs")
    config = yaml.safe_load((nav / "map.yaml").read_text())
    image = cv2.imread(str(nav / config["image"]), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError("map.pgm unreadable")
    grid = np.flipud(image).copy()
    bounds = footprint(args.base_xml)
    poses, trace = load_poses(scan, report["views"])
    swept = sweep_mask(grid.shape, config, poses, bounds)
    prior = grid.copy()
    grid[swept] = 254
    for view in report["views"]:
        col, row = cell(config, grid.shape, view["odom"]["x"], view["odom"]["y"])
        if grid[row, col] != 254:
            raise ValueError(f"visited station {view['name']} is not free")
    graph = build_graph(report["views"], semantic, trace)
    route = plan(graph, args.target)
    output.mkdir(parents=True)
    if not cv2.imwrite(str(output / "map.pgm"), np.flipud(grid)):
        raise OSError("could not write verified map")
    (output / "map.yaml").write_text((nav / "map.yaml").read_text())
    (output / "route_graph.json").write_text(json.dumps(graph, indent=2) + "\n")
    (output / f"plan_{args.target.replace(' ', '_')}.json").write_text(json.dumps(route, indent=2) + "\n")
    preview = cv2.cvtColor(np.flipud(grid), cv2.COLOR_GRAY2BGR)
    for edge in graph["edges"]:
        pixels = []
        for point in edge["measured_path_xy"]:
            col, row = cell(config, grid.shape, *point)
            pixels.append((col, grid.shape[0]-1-row))
        for a, b in zip(pixels, pixels[1:]):
            cv2.line(preview, a, b, (255, 180, 0), 1)
    for target in graph["targets"]:
        try:
            col, row = cell(config, grid.shape, *target["object_surface_xyz"][:2])
        except ValueError:
            continue
        cv2.circle(preview, (col, grid.shape[0]-1-row), 2, (180, 0, 180), -1)
    for node in graph["nodes"]:
        col, row = cell(config, grid.shape, *node["world_xy"])
        cv2.circle(preview, (col, grid.shape[0]-1-row), 2, (0, 0, 255), -1)
    cv2.imwrite(str(output / "preview.png"), cv2.resize(preview, None, fx=5, fy=5,
                                                          interpolation=cv2.INTER_NEAREST))
    summary = {"source_scan": str(scan), "source_occupancy": str(nav),
               "source_semantics": str(args.semantic.resolve()),
               "footprint_box_local_xy_m": bounds, "measured_poses": len(poses),
               "swept_cells": int(swept.sum()),
               "previously_marked_occupied_in_sweep": int(((prior == 0) & swept).sum()),
               "previously_unknown_in_sweep": int(((prior == 205) & swept).sum()),
               "free_cells": int((grid == 254).sum()),
               "occupied_cells": int((grid == 0).sum()),
               "unknown_cells": int((grid == 205).sum()),
               "scope": "fixed scene map corrected by measured robot footprint; offline route plan only"}
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps({"summary": summary, "plan": route}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
