#!/usr/bin/env python3
"""Detect named objects in exported RGB-D frames and place observations in world XY.

This is a small semantic landmark demo. A detection box gives an approximate
surface point, not an object instance mask or a collision-free navigation goal.
"""

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np


def locate_box(box, depth_mm, intrinsic, world_from_camera):
    """Return a robust foreground surface point near the box center."""
    height, width = depth_mm.shape
    x1, y1, x2, y2 = (float(v) for v in box)
    x1, x2 = sorted((max(0.0, x1), min(float(width), x2)))
    y1, y2 = sorted((max(0.0, y1), min(float(height), y2)))
    if x2 - x1 < 4 or y2 - y1 < 4:
        return None
    # Avoid edges because boxes may include background around the target.
    pad_x, pad_y = (x2 - x1) * 0.2, (y2 - y1) * 0.2
    left, right = math.ceil(x1 + pad_x), math.floor(x2 - pad_x)
    top, bottom = math.ceil(y1 + pad_y), math.floor(y2 - pad_y)
    if left >= right or top >= bottom:
        return None
    patch = depth_mm[top:bottom, left:right]
    vv, uu = np.nonzero(patch)
    depths = patch[vv, uu].astype(np.float64) / 1000.0
    valid = np.isfinite(depths) & (depths >= 0.1) & (depths <= 8.0)
    if valid.sum() < 12:
        return None
    uu, vv, depths = uu[valid] + left, vv[valid] + top, depths[valid]
    near = float(np.quantile(depths, 0.25))
    foreground = depths <= near + 0.12
    if foreground.sum() < 12:
        return None
    u, v, z = (float(np.median(a[foreground])) for a in (uu, vv, depths))
    fx, fy = intrinsic[0, 0], intrinsic[1, 1]
    cx, cy = intrinsic[0, 2], intrinsic[1, 2]
    point_camera = np.array([(u - cx) * z / fx, (v - cy) * z / fy, z, 1.0])
    point_world = world_from_camera @ point_camera
    if not np.isfinite(point_world).all() or abs(point_world[3] - 1.0) > 1e-5:
        return None
    return [round(float(x), 4) for x in point_world[:3]], int(foreground.sum())


def read_occupancy(nav_dir):
    import yaml
    config = yaml.safe_load((nav_dir / "map.yaml").read_text())
    image = cv2.imread(str(nav_dir / config["image"]), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError("navigation map image could not be read")
    return config, image


def merge_observations(observations, radius_m=0.5):
    groups = []
    for row in observations:
        point = np.asarray(row["world_xyz"], dtype=np.float64)
        candidates = [(float(np.linalg.norm(point - np.median(
            [np.asarray(item["world_xyz"]) for item in group], axis=0))), index)
                      for index, group in enumerate(groups) if group[0]["label"] == row["label"]]
        if candidates and min(candidates)[0] <= radius_m:
            groups[min(candidates)[1]].append(row)
        else:
            groups.append([row])
    objects = []
    for index, group in enumerate(groups, 1):
        median = np.median([row["world_xyz"] for row in group], axis=0)
        objects.append({"id": index, "label": group[0]["label"],
                        "world_xyz": [round(float(value), 4) for value in median],
                        "observations": len(group),
                        "score_max": round(max(row["score"] for row in group), 4),
                        "frames": sorted({row["frame"] for row in group})})
    return objects


def mark_map(nav_dir, observations, output):
    config, gray = read_occupancy(nav_dir)
    canvas = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    origin_x, origin_y = config["origin"][:2]
    scale = float(config["resolution"])
    height, width = gray.shape
    colors = [(0, 0, 255), (200, 0, 180), (255, 80, 0), (0, 180, 0), (0, 180, 220)]
    names = sorted({r["label"] for r in observations})
    for row in observations:
        x, y = row["world_xyz"][:2]
        col = math.floor((x - origin_x) / scale)
        grid_row = math.floor((y - origin_y) / scale)
        if not (0 <= col < width and 0 <= grid_row < height):
            row["map_cell"] = None
            continue
        row["map_cell"] = [col, grid_row]
        color = colors[names.index(row["label"]) % len(colors)]
        pixel = (col, height - 1 - grid_row)
        cv2.circle(canvas, pixel, 2, color, -1)
    enlarged = cv2.resize(canvas, None, fx=5, fy=5, interpolation=cv2.INTER_NEAREST)
    for row in observations:
        cell = row["map_cell"]
        if cell is None:
            continue
        color = colors[names.index(row["label"]) % len(colors)]
        x, y = cell[0] * 5, (height - 1 - cell[1]) * 5
        cv2.putText(enlarged, row["label"], (x + 5, y - 5), cv2.FONT_HERSHEY_SIMPLEX, .38, color, 1)
    if not cv2.imwrite(str(output), enlarged):
        raise OSError("could not save map preview")


def write_landmarks_ply(observations, output):
    names = sorted({row["label"] for row in observations})
    colors = [(255, 0, 0), (180, 0, 200), (0, 80, 255), (0, 180, 0), (220, 180, 0)]
    header = ("ply\nformat ascii 1.0\n" + f"element vertex {len(observations)}\n"
              "property float x\nproperty float y\nproperty float z\n"
              "property uchar red\nproperty uchar green\nproperty uchar blue\n"
              "property int label_index\nend_header\n")
    with output.open("w") as stream:
        stream.write(header)
        for row in observations:
            index = names.index(row["label"])
            x, y, z = row["world_xyz"]
            r, g, b = colors[index % len(colors)]
            stream.write(f"{x} {y} {z} {r} {g} {b} {index}\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, required=True, help="ScanNet-style RGB-D export")
    parser.add_argument("--nav-map", type=Path, required=True, help="Existing map.yaml directory")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--labels", default="refrigerator,potted plant")
    parser.add_argument("--model", default="yolov8s-worldv2.pt")
    parser.add_argument("--confidence", type=float, default=0.35)
    parser.add_argument("--max-frames", type=int, default=22)
    parser.add_argument("--indices", help="Comma-separated frame indices for a quick run, e.g. 12,14,16")
    parser.add_argument("--device", help="Inference device: cpu or 0 for the first GPU")
    parser.add_argument("--detections-json", type=Path, help="Use saved detections to verify projection without a model")
    args = parser.parse_args()
    scene, nav_dir, output = args.scene.resolve(), args.nav_map.resolve(), args.output.resolve()
    if output.exists():
        parser.error(f"output exists: {output}")
    if not 0 < args.confidence < 1 or args.max_frames < 1:
        parser.error("confidence must be in (0,1) and max-frames positive")
    manifest = json.loads((scene / "manifest.json").read_text())
    if manifest.get("frame") != "world" or manifest.get("depth_scale") != 1000:
        parser.error("expected world-frame poses and millimetre depth")
    frames = manifest["frames"][:args.max_frames]
    if args.indices:
        wanted = {int(value.strip()) for value in args.indices.split(",")}
        frames = [frame for frame in manifest["frames"] if frame["index"] in wanted]
        if len(frames) != len(wanted):
            parser.error("one or more requested frame indices do not exist")
    intrinsic = np.loadtxt(scene / "intrinsic" / "intrinsic_depth.txt")
    if intrinsic.shape != (4, 4) or intrinsic[0, 0] <= 0 or intrinsic[1, 1] <= 0:
        parser.error("invalid camera intrinsics")
    replay = None
    if args.detections_json:
        replay = json.loads(args.detections_json.read_text())
    else:
        from ultralytics import YOLOWorld
        model = YOLOWorld(args.model)
        labels = [x.strip() for x in args.labels.split(",") if x.strip()]
        if not labels:
            parser.error("no labels")
        # YOLO-World weights include the COCO vocabulary. Custom prompts can be
        # enabled later; avoiding them makes the first run smaller and repeatable.
        vocabulary = model.names.values() if isinstance(model.names, dict) else model.names
        unknown = [x for x in labels if x not in vocabulary]
        if unknown:
            parser.error(f"labels absent from model vocabulary: {unknown}; use COCO labels")
    output.mkdir(parents=True)
    (output / "frames").mkdir()
    observations = []
    for frame in frames:
        index = frame["index"]
        color = cv2.imread(str(scene / "color" / f"{index}.jpg"), cv2.IMREAD_COLOR)
        depth = cv2.imread(str(scene / "depth" / f"{index}.png"), cv2.IMREAD_UNCHANGED)
        pose = np.loadtxt(scene / "pose" / f"{index}.txt")
        if color is None or depth is None or depth.dtype != np.uint16 or pose.shape != (4, 4):
            raise ValueError(f"invalid RGB-D or pose for frame {index}")
        if color.shape[:2] != depth.shape:
            raise ValueError(f"RGB-D dimensions differ for frame {index}")
        if replay is None:
            result = model.predict(color, conf=args.confidence, imgsz=640,
                                   device=args.device, verbose=False)[0]
            detections = []
            for box in result.boxes:
                label = result.names[int(box.cls[0])]
                if label in labels:
                    detections.append({"label": label, "score": float(box.conf[0]),
                                       "box_xyxy": [float(x) for x in box.xyxy[0].tolist()]})
        else:
            detections = replay.get(str(index), [])
        for detection in detections:
            located = locate_box(detection["box_xyxy"], depth, intrinsic, pose)
            if located is None:
                continue
            world_xyz, sample_count = located
            row = {"frame": index, "station": frame["station"], "camera": frame["camera"],
                   "label": detection["label"], "score": round(float(detection["score"]), 4),
                   "box_xyxy": [round(float(x), 1) for x in detection["box_xyxy"]],
                   "world_xyz": world_xyz, "depth_sample_count": sample_count}
            observations.append(row)
            x1, y1, x2, y2 = (int(v) for v in detection["box_xyxy"])
            cv2.rectangle(color, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(color, f"{row['label']} {row['score']:.2f}", (x1, max(14, y1 - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 255, 0), 1)
        cv2.imwrite(str(output / "frames" / f"{index:02d}.jpg"), color)
        print(f"frame {index}: {len(detections)} boxes", flush=True)
    objects = merge_observations(observations)
    mark_map(nav_dir, objects, output / "semantic_preview.png")
    write_landmarks_ply(objects, output / "semantic_landmarks.ply")
    report = {"source_scene": str(scene), "navigation_map": str(nav_dir),
              "model": "replay" if replay is not None else args.model,
              "frames_processed": len(frames), "observation_count": len(observations),
              "object_count": len(objects), "objects": objects, "observations": observations,
              "scope": "detected box foreground surface points, clustered within 0.5 m by class; approximate landmarks, not instance masks or navigation goals"}
    (output / "observations.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    print(f"Saved {len(observations)} observations, {len(objects)} landmarks to {output}")


if __name__ == "__main__":
    main()
