#!/usr/bin/env python3
"""Export an OpenRUA stereo scan as a ScanNet-style OVI-MAP input scene.

The exported sequence contains one left and one right frame per scan waypoint.
Depth is converted from metres to uint16 millimetres; robot pixels are zeroed.
Camera poses are world_from_optical_frame matrices saved in the simulator world.
"""

import argparse
import json
from pathlib import Path
import shutil

import cv2
import numpy as np


def read_json(path):
    return json.loads(path.read_text())


def export(scan_dir: Path, output: Path):
    report = read_json(scan_dir / "scan.json")
    if report.get("status") != "complete" or not report.get("views"):
        raise ValueError("scan.json must describe a completed scan")
    if output.exists():
        raise FileExistsError(f"output already exists: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    staging = output.with_name(output.name + ".partial")
    if staging.exists():
        raise FileExistsError(f"partial output already exists: {staging}")
    (staging / "color").mkdir(parents=True)
    (staging / "depth").mkdir()
    (staging / "pose").mkdir()
    (staging / "intrinsic").mkdir()
    manifest = []
    reference_k = None
    reference_size = None
    try:
        for view in report["views"]:
            source = scan_dir / view["name"]
            metadata = read_json(source / "metadata.json")
            if metadata.get("status") != "success" or metadata.get("world_frame") != "world":
                raise ValueError(f"invalid frame metadata: {source}")
            if metadata.get("common_stamp") != view["stamp"]:
                raise ValueError(f"timestamp mismatch: {source}")
            for side in ("left", "right"):
                camera_name = f"robot0_agentview_{side}"
                camera = metadata["cameras"][camera_name]
                info = read_json(source / camera["camera_info_file"])
                width, height = info["width"], info["height"]
                k = np.asarray(info["k"], dtype=np.float64).reshape(3, 3)
                if reference_k is None:
                    reference_k, reference_size = k, (width, height)
                elif (width, height) != reference_size or not np.allclose(k, reference_k, atol=1e-6):
                    raise ValueError("OVI-MAP ScanNet loader requires one shared camera intrinsic")
                if np.any(np.asarray(info["d"], dtype=np.float64)):
                    raise ValueError("camera distortion is nonzero; undistortion is required")
                rgb = cv2.imread(str(source / camera["rgb_file"]), cv2.IMREAD_COLOR)
                depth_m = np.load(source / camera["raw_depth_file"])
                mask = cv2.imread(str(source / f"{side}_robot_mask.png"), cv2.IMREAD_GRAYSCALE)
                if rgb is None or mask is None or rgb.shape[:2] != (height, width):
                    raise ValueError(f"invalid RGB or robot mask: {source}/{side}")
                if depth_m.shape != (height, width) or mask.shape != (height, width):
                    raise ValueError(f"invalid depth or robot mask shape: {source}/{side}")
                if not np.isin(mask, (0, 255)).all():
                    raise ValueError(f"robot mask has unexpected values: {source}/{side}")
                valid = np.isfinite(depth_m) & (depth_m > 0) & (depth_m < 65.535) & (mask == 0)
                depth_mm = np.zeros(depth_m.shape, dtype=np.uint16)
                depth_mm[valid] = np.rint(depth_m[valid] * 1000).astype(np.uint16)
                pose = np.asarray(camera["transform"]["matrix_row_major"], dtype=np.float64)
                if pose.shape != (4, 4) or not np.allclose(pose[3], [0, 0, 0, 1], atol=1e-6):
                    raise ValueError(f"invalid camera pose: {source}/{side}")
                if camera["transform"]["target_frame"] != "world":
                    raise ValueError(f"pose is not in world: {source}/{side}")
                index = len(manifest)
                if not cv2.imwrite(str(staging / "color" / f"{index}.jpg"), rgb, [cv2.IMWRITE_JPEG_QUALITY, 95]):
                    raise OSError("could not write RGB frame")
                if not cv2.imwrite(str(staging / "depth" / f"{index}.png"), depth_mm):
                    raise OSError("could not write depth frame")
                np.savetxt(staging / "pose" / f"{index}.txt", pose, fmt="%.10f")
                manifest.append({"index": index, "station": view["name"], "camera": camera_name,
                                 "stamp": view["stamp"], "valid_depth_pixels": int(valid.sum()),
                                 "source": str(source.resolve())})
        intrinsic = np.eye(4, dtype=np.float64)
        intrinsic[:3, :3] = reference_k
        for name in ("intrinsic_color.txt", "intrinsic_depth.txt"):
            np.savetxt(staging / "intrinsic" / name, intrinsic, fmt="%.10f")
        (staging / "manifest.json").write_text(json.dumps({
            "source_scan": str(scan_dir.resolve()), "frame": "world",
            "depth_scale": 1000, "depth_unit": "uint16 millimetres",
            "robot_mask": "excluded with zero depth", "frames": manifest,
        }, indent=2) + "\n")
        staging.rename(output)
    except Exception:
        shutil.rmtree(staging)
        raise
    return len(manifest)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan_dir", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    count = export(args.scan_dir.resolve(), args.output.resolve())
    print(f"Exported {count} camera frames to {args.output.resolve()}")


if __name__ == "__main__":
    main()
