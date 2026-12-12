# Left/right current-view local point cloud — 2026-12-12T04:39:30Z

## Scope

This is a **current-view local point cloud from the two fixed side cameras**. It is **not a complete room map** and was not produced by moving, scanning, or mapping the robot. Occluded and out-of-view space is absent. Robot geometry visible to the cameras is retained.

No base, arm, gripper, planning, or mapping command was sent during acquisition.

## Synchronization and frames

- Common RGB/depth/CameraInfo timestamp for both cameras: `4.249999999 s` (`sec=4`, `nanosec=249999999`).
- Left optical frame: `robot0_agentview_left_optical_frame`.
- Right optical frame: `robot0_agentview_right_optical_frame`.
- Output frame: `world`.
- Both transforms were dynamic TF transforms requested at exactly `4.249999999 s` and returned with exactly the same timestamp. No latest-time TF, guessed transform, or timestamp substitution was used.
- Per camera, RGB, depth and CameraInfo frame ids matched exactly.

Exact `world <- left_optical` transform:

```text
[ 0.1789700833,  0.5302634172, -0.8287281928,  1.3041481555 ]
[ 0.9837613650, -0.0848586843,  0.1581536609, -2.5528865925 ]
[ 0.0135383166, -0.8435755521, -0.5368398289,  1.7500102876 ]
[ 0,             0,             0,             1            ]
```

Exact `world <- right_optical` transform:

```text
[-0.2248661566,  0.5257051222, -0.8204080303,  1.2877449062 ]
[ 0.9742956042,  0.1096101181, -0.1968087846, -1.8530788093 ]
[-0.0135383650, -0.8435755725, -0.5368397956,  1.7500102876 ]
[ 0,             0,             0,             1            ]
```

The full transform translations, quaternions and matrices are also preserved in `metadata.json`.

## Projection and filtering

- Depth encoding: `32FC1`, metres; depth is declared aligned to color.
- Back-projection in each optical frame used CameraInfo intrinsics:
  - `X = (u-cx) * Z / fx`
  - `Y = (v-cy) * Z / fy`
  - `Z = depth`
- Optical-frame points were transformed by the exact 4x4 matrices above and then concatenated.
- Kept: finite depth values strictly greater than zero.
- Removed: NaN, positive/negative infinity, and depth `<= 0`.
- No range crop, world-space crop, self-filter, statistical outlier filter, voxel downsampling, or overlap deduplication was applied.

## Counts and extent

- Left: 307,200 valid / 307,200 pixels; depth range `0.380971–1.788042 m`.
- Right: 307,200 valid / 307,200 pixels; depth range `0.479509–1.708676 m`.
- Fused PLY: **614,400 points**.
- World-frame bounding box minimum `(x,y,z)`: `(-0.002253, -3.363210, 0.003048) m`.
- World-frame bounding box maximum `(x,y,z)`: `(0.896448, -1.001281, 1.731844) m`.
- PLY format: binary little-endian, XYZ float32 plus RGB uint8.

## Files

- `left_right_local_world.ply`: fused world-frame local point cloud.
- `metadata.json`: full acquisition, synchronization, transforms, counts, filters and bounds.
- `left_rgb.png`, `right_rgb.png`: RGB frames used for color.
- `left_depth_raw.npy`, `right_depth_raw.npy`: native raw depth arrays.
- `left_camera_info.json`, `right_camera_info.json`: complete CameraInfo values.
- `/workspace/scripts/capture_stereo_world_cloud.py`: acquisition and fusion entry point.

The PLY was independently re-read after writing: its header declares 614,400 vertices, exactly 614,400 records were present, and all XYZ coordinates were finite.

