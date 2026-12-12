# Stepwise in-place base rotation — 2026-12-12T04:05:17Z

## Outcome

The requested +5 degree counter-clockwise in-place rotation was stopped after the first motion step. Final measured rotation was only **+0.067505979 degrees**. No arm, gripper, MoveIt, or grasp interface was called.

The stop trigger was unexpected arm/gripper joint motion after the simulation advanced: the first monitored step already exceeded the 0.005 rad joint-drift limit. The final read showed the largest change on `panda_joint6`: **-0.070624223 rad (-4.04647 degrees)**. This likely reflects the initially unsettled paused simulation advancing when base command ticks were applied; it still violates the requirement that the arm and gripper not move, so no retry or correction was attempted.

## Base measurements

- Command convention: counter-clockwise (`angular.z > 0`), linear x/y/z exactly zero.
- Initial odometry: `(x, y) = (0.7999241912, -2.2180643377)` m; yaw `179.9730862181` degrees; simulation time `0.5` s.
- Final odometry: `(x, y) = (0.7996511876, -2.2178939221)` m; wrapped yaw `-179.9594078028` degrees; simulation time `0.7` s.
- Unwrapped actual rotation: `+0.0011782016` rad = `+0.0675059791` degrees.
- Translation drift: `0.0003218268` m (0.322 mm).
- Final reported linear and angular twist: zero.
- `/cmd_vel` had zero publishers after the script exited.

The step used `angular.z = 0.10 rad/s`, followed immediately by a queued zero Twist. The log's first post-step sample at simulation time 0.6 s measured +0.06699 degrees; a later final zero-command tick produced the final +0.06751-degree measurement above.

## Anomaly and collision checks

- MoveIt `/display_contacts`: zero markers before and after the motion step.
- Wrist resultant force: about 4.785 N before; step-time change about 0.986 N; no configured force threshold was exceeded.
- No obvious penetration or gross collision is visible in the before/after RGB-D frames.
- There is no dedicated base contact/bumper sensor in the live manifest. `/display_contacts` is a MoveIt visualization topic, not authoritative simulator contact feedback. Therefore absence of contact markers cannot prove collision-free motion.
- Because significant uncommanded arm/gripper joint changes occurred, the run was stopped conservatively regardless of the other signals.

Final joint changes from the pre-run sample:

- `panda_joint1`: -0.000289885 rad
- `panda_joint2`: +0.010681364 rad
- `panda_joint3`: -0.000987242 rad
- `panda_joint4`: +0.035025367 rad
- `panda_joint5`: -0.001725514 rad
- `panda_joint6`: -0.070624223 rad
- `panda_joint7`: -0.018715554 rad
- right finger 1: +0.009179590 rad
- right finger 2: -0.009316954 rad

## Files

- `before/`: left/right RGB PNG, depth visualization PNG, and raw 32FC1 depth NPY.
- `after/`: corresponding post-stop RGB-D files.
- `rotation_log.json`: machine-readable per-step odometry and anomaly checks.
- `/workspace/scripts/base_rotate_stepwise.py`: ROS 2 entry point used for the run. Dependencies are documented in its module docstring.

