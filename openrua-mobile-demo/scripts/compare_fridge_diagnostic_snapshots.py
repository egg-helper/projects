#!/usr/bin/env python3
"""Compare two saved refrigerator diagnostic snapshots without robot access."""

import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def vector_delta(a, b):
    av = np.asarray(a, dtype=np.float64)
    bv = np.asarray(b, dtype=np.float64)
    return {
        "delta": (bv - av).tolist(),
        "norm": float(np.linalg.norm(bv - av)),
        "max_abs": float(np.max(np.abs(bv - av))),
    }


def image_compare(before, after):
    a = cv2.imread(str(before), cv2.IMREAD_UNCHANGED)
    b = cv2.imread(str(after), cv2.IMREAD_UNCHANGED)
    if a is None or b is None or a.shape != b.shape:
        return {"same_shape": False}
    diff = np.abs(a.astype(np.int32) - b.astype(np.int32))
    return {
        "same_shape": True,
        "shape": list(a.shape),
        "changed_values": int(np.count_nonzero(diff)),
        "max_abs_value_difference": int(diff.max(initial=0)),
        "sha256_before": sha256(before),
        "sha256_after": sha256(after),
        "sha256_equal": sha256(before) == sha256(after),
    }


def depth_compare(before, after):
    a = np.load(before)
    b = np.load(after)
    if a.shape != b.shape:
        return {"same_shape": False}
    diff = np.abs(a.astype(np.float64) - b.astype(np.float64))
    finite = np.isfinite(diff)
    return {
        "same_shape": True,
        "shape": list(a.shape),
        "changed_values": int(np.count_nonzero(diff[finite])),
        "max_abs_m": float(diff[finite].max(initial=0.0)),
        "sha256_before": sha256(before),
        "sha256_after": sha256(after),
        "sha256_equal": sha256(before) == sha256(after),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("before", type=Path)
    parser.add_argument("after", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    before_meta = json.loads((args.before / "metadata.json").read_text())
    after_meta = json.loads((args.after / "metadata.json").read_text())
    before_state = json.loads((args.before / "robot_state.json").read_text())
    after_state = json.loads((args.after / "robot_state.json").read_text())
    result = {
        "status": "success",
        "before": str(args.before),
        "after": str(args.after),
        "common_stamp_before": before_meta["common_stamp"],
        "common_stamp_after": after_meta["common_stamp"],
        "rgb": {},
        "depth": {},
        "camera_tf_translation": {},
    }
    for side in ("left", "right"):
        result["rgb"][side] = image_compare(
            args.before / f"{side}_rgb.png", args.after / f"{side}_rgb.png"
        )
        result["depth"][side] = depth_compare(
            args.before / f"{side}_depth_raw.npy",
            args.after / f"{side}_depth_raw.npy",
        )
        name = f"robot0_agentview_{side}"
        result["camera_tf_translation"][side] = vector_delta(
            before_meta["cameras"][name]["transform"]["translation_xyz"],
            after_meta["cameras"][name]["transform"]["translation_xyz"],
        )

    before_joints = before_state["joints"]["position"]
    after_joints = after_state["joints"]["position"]
    joint_delta = {
        name: float(after_joints[name] - before_joints[name]) for name in before_joints
    }
    result["joint_position_delta_rad_or_m"] = joint_delta
    result["joint_position_max_abs_delta"] = max(abs(value) for value in joint_delta.values())
    result["hand_tf_translation"] = vector_delta(
        before_state["transforms"]["hand"]["translation_xyz"],
        after_state["transforms"]["hand"]["translation_xyz"],
    )
    result["odometry_position"] = vector_delta(
        before_state["odometry"]["position_xyz"],
        after_state["odometry"]["position_xyz"],
    )
    result["wrench_force"] = vector_delta(
        before_state["wrench"]["force_xyz"], after_state["wrench"]["force_xyz"]
    )
    result["wrench_torque"] = vector_delta(
        before_state["wrench"]["torque_xyz"], after_state["wrench"]["torque_xyz"]
    )
    result["no_observed_change"] = bool(
        all(item["sha256_equal"] for item in result["rgb"].values())
        and all(item["sha256_equal"] for item in result["depth"].values())
        and result["joint_position_max_abs_delta"] == 0.0
        and result["hand_tf_translation"]["norm"] == 0.0
        and result["odometry_position"]["norm"] == 0.0
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
