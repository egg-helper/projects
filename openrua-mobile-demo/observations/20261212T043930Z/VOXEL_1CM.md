# 1 cm voxel-downsampled local point cloud

## Scope

This processed cloud remains a **current-view local point cloud**. It is **not a complete room map or a semantic map**.

Processing was entirely offline. No robot command or sensor reacquisition was performed.

## Input and output

- Input: `left_right_local_world.ply`
- Input points: 614,400
- Output: `left_right_local_world_voxel_1cm.ply`
- Output points / occupied voxels: 44,090
- Retained fraction: 7.1761%
- Reduction: 92.8239%
- Output format: binary little-endian PLY, XYZ float32 and RGB uint8
- The original SHA-256 was identical before and after processing, confirming that it was retained unchanged.

## Voxel method

- Frame: `world`
- Voxel size: 0.01 m on each axis
- Grid origin: `(0, 0, 0)` in `world`
- Index: `floor(XYZ / 0.01)`
- Output XYZ: centroid of all input points in each occupied voxel
- Output RGB: component-wise arithmetic mean, rounded to uint8
- Mean input points per occupied voxel: 13.9351
- Maximum input points in one voxel: 156

No range crop, spatial crop, color threshold, arbitrary bounding box, outlier filter, overlap deduplication, or semantic/instance filter was applied.

## Robot self-filter decision

Robot self-filtering was **not applied**.

The stored PLY has only XYZ and RGB properties. The observation directory contains RGB, depth, CameraInfo and camera TF metadata, but no simulator semantic/instance labels, segmentation masks or per-pixel body IDs. It also does not contain a timestamped complete PandaOmron geometry set covering the mobile base, arm, hand and gripper with all per-link transforms. The runtime configuration names some bodies and frames but does not supply enough saved geometry to classify individual PLY points reliably.

Consequently, color rules or hand-drawn spatial boxes would risk deleting scene points and were not used. Points from any visible robot surface may remain, including Panda arm links, wrist/hand, gripper, and any mobile-base surface visible in the source cameras.

Full checksums, headers, bounds and processing parameters are in `voxel_1cm_metadata.json`.

