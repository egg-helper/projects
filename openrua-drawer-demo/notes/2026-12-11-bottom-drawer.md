# Bottom drawer task — 2026-12-11

## Outcome

Completed again after a fresh scene reset at about 2026-12-11 14:55 UTC. The
bottom drawer of the three-drawer cabinet is open by **0.1734 m of measured
drawer travel**. The upper two drawers remain closed. The gripper was opened
and moved outward in world +Y, clear of the handle; the drawer remained open
without robot support.

This retry supersedes the prior 14:44 attempt for benchmark evidence. That
attempt's 0.18–0.20 m figure was only a visual estimate, despite looking open,
and benchmark verification failed. The retry measured a matched point on the
drawer handle against the fixed cabinet with the same calibrated fixed camera
before and after the pull; it did not use commanded or measured TCP travel as
drawer travel.

Final released-state color observations were acquired at 14:44:36 UTC in
`observations/20261211T144429Z/`. `agentview_color.png`,
`birdview_color.png`, and `robot0_robotview_color.png` show the open bottom
drawer most clearly. Initial closed-state color/depth captures and intermediate
grasp/pull evidence are under `observations/20261211T143735Z/`.

The authoritative retry observations are in
`observations/20261211T144849Z/`. In particular,
`before_agentview_color.png`/`before_agentview_depth.npy` are the closed state,
and `released_agentview_color.png`/`released_agentview_depth.npy` are the final
released state. `released_birdview_color.png`, `released_sideview_color.png`,
and `released_robotview_color.png` provide independent visual confirmation.

## Fresh-reset retry: calibrated displacement measurement

The fixed calibrated `agentview` camera was used for both endpoints. Pixel
coordinates are `(u, v)` in its 640x480 aligned color/depth image, and the
listed points were transformed through `agentview_optical_frame -> world` by
`/robot/tools/perception/px2world.py`.

- Closed handle surface at pixel `(217, 300)`:
  world `(0.0664, -0.1477, 1.0215)` m.
- Released handle surface at pixel `(338, 300)`:
  world `(0.0695, +0.0257, 1.0246)` m.
- Fixed cabinet reference at pixel `(120, 300)`:
  world `(0.1462, -0.2481, 1.1009)` m both before and after.
- Handle-to-cabinet Y offset changed from `0.1004` m to `0.2738` m, so actual
  drawer travel was `0.2738 - 0.1004 = 0.1734` m (17.34 cm). The matched
  handle samples agree in X/Z within about 3 mm, supporting that they are the
  same axial location and visible cylinder surface.

The measurement was repeated only after opening the fingers and retreating in
world +Y, so it is the released final state rather than a held-state or TCP
estimate. The unchanged cabinet reference also checks that the calibrated
camera/world measurement remained stable.

### Retry motion commands

The successful command sequence was:

```bash
python3 /robot/tools/action/gripper_cmd.py open
python3 /robot/tools/action/ik_move.py 0.050 -0.100 1.016 0.7071068 0 0 0.7071068 4 --at tcp
# The first large move returned controller lag -5; identical retry converged.
python3 /robot/tools/action/ik_move.py 0.050 -0.100 1.016 0.7071068 0 0 0.7071068 4 --at tcp
python3 /robot/tools/action/ik_move.py 0.050 -0.150 1.016 0.7071068 0 0 0.7071068 3 --at tcp
python3 /robot/tools/action/gripper_cmd.py closed
python3 /robot/tools/action/ik_move.py 0.050 0.050 1.016 0.7071068 0 0 0.7071068 5 --at tcp
python3 /robot/tools/action/gripper_cmd.py open
# Repeating the +Y target after release cleared the fingers without pushing.
python3 /robot/tools/action/ik_move.py 0.050 0.050 1.016 0.7071068 0 0 0.7071068 3 --at tcp
```

The retry grasp stopped at finger positions about `+0.00769/-0.00967` m with
opposing effort, confirming capture of the handle. In the final released state
the fingers were open at about `+0.03888/-0.04004` m. The final arm joints were
approximately `[0.52662, 1.42939, -0.33629, -0.76862, -1.03281, 1.36206,
1.38216]` rad.

## Prior 14:44 attempt — machine and geometry

- Franka Panda, fixed base at world `(-0.660, 0.000, 0.912)`; ROS 2 interfaces
  and limits are those in `/robot/machine.yaml`.
- Initial bottom-handle cylinder center was approximately world
  `(x=0.050, y=-0.150, z=1.016)` m. The bar runs along world X. The drawer
  opens along world +Y.
- Successful gripper orientation (hand/TCP quaternion xyzw) was
  `(0.7071068, 0, 0, 0.7071068)`: hand +Z approaches along world -Y and finger
  closing motion is vertical in world Z.
- The successful pull kept TCP X/Z near `(0.050, 1.016)` and moved TCP Y from
  `-0.150` to about `+0.05` m. The measured final pose fell a few centimetres
  short on the first pull-to-`+0.05` command; repeating that target after
  releasing gave a clear retreat while preserving the open drawer.

These are observations of this scene, not reusable constants. Re-observe and
remeasure before any later manipulation.

## Prior 14:44 attempt — commands and verification

The runtime entry points used were:

- Camera/depth: `python3 /robot/tools/perception/cam_snap.py ...`
- Pixel to world: `python3 /robot/tools/perception/px2world.py ...`
- Cartesian target through IK: `python3 /robot/tools/action/ik_move.py ... --at tcp`
- Gripper: `python3 /robot/tools/action/gripper_cmd.py open|closed`
- State checks: `/joint_states`, TF `world -> panda_hand`, and
  `/franka_robot_state_broadcaster/external_wrench`.

Dependencies are the connected ROS 2 runtime plus the Python packages already
used by `/robot/tools` (`rclpy`, MoveIt messages, NumPy, and PyYAML). No packages
were installed and no project script is required to reproduce the method.

Verification details:

- Close on the handle stopped at finger joint magnitudes about 0.0074 and
  0.0099 m with opposing efforts, rather than reaching zero: positive grasp
  evidence.
- The first 0.10 m pull visibly translated only the bottom drawer. A second
  pull produced an approximately 0.18–0.20 m total extension in fixed views.
- After `gripper_cmd.py open`, finger joints returned to about +0.0389 and
  -0.0400 m. Final fixed views show open fingers clear of the handle and the
  drawer still extended.
- One initial large pre-grasp trajectory aborted with controller error `-5`
  and a 0.3546 rad joint-4 lag; resending the same Cartesian target converged
  (documented simulated-controller behavior). A requested retreat to TCP
  Y=0.120 m returned IK error `-31` and caused no motion; retreat to Y=0.050 m
  succeeded.
- The gripper action result prints `position=0.0000 m` even when open because
  this simulated pair reports opposite-signed finger positions; use named
  `/joint_states` values and images as the authoritative check.

## Prior 14:44 attempt — final robot state

At the final check of the prior attempt the arm joints were approximately
`[0.48396, 1.42023, -0.23314, -0.76134, -1.12939, 1.32759, 1.39534]` rad and
the fingers were open at approximately `+0.03885/-0.04004` m. Any later
session should use the retry's state and measurement above, and take fresh
images before acting because the scene may have changed.
