# Checked stepwise base rotation — 2026-12-12T04:19:55Z

## Outcome

The requested approximate +5 degree counter-clockwise in-place rotation was attempted with 60 individually checked control ticks. The run stopped at the configured step limit with an actual measured rotation of **+1.251358638 degrees**. It was not continued because the base had accumulated **0.004643146 m (4.643 mm)** of translation despite every commanded linear velocity being exactly zero; this was already close to the 5 mm total-translation anomaly threshold while 3.749 degrees of rotation remained.

No reverse correction, higher-speed retry, arm command, gripper command, planning command, mapping command, or scan was issued.

## Commands and checks

- Every command was a single `geometry_msgs/msg/Twist` tick on `/cmd_vel`.
- `linear.x`, `linear.y`, `linear.z`, `angular.x`, and `angular.y` were zero.
- `angular.z` was +0.10 rad/s.
- After every tick, the script waited for synchronized odometry, joint state, and wrist-wrench samples before deciding whether to continue.
- The simulator's queued one-tick base command semantics stop the base after each message; no unlogged zero-command tick was added.

## Odometry

- Initial: `(x, y) = (0.7996511891, -2.2178941258)` m; yaw `-179.9594126300` degrees; simulation time 1.05 s.
- Final: `(x, y) = (0.7961665333, -2.2148255797)` m; yaw `-178.7080539924` degrees; simulation time 4.05 s.
- Unwrapped actual rotation: `+1.2513586377` degrees.
- Translation magnitude: `4.6431457 mm`.
- Per-step yaw increments: `+0.0117762` to `+0.0545425` degrees.
- Maximum per-step translation: `0.223863 mm`.
- Final odometry linear and angular velocities: zero.
- `/cmd_vel` had zero publishers after the monitor exited.

## Joint and wrench checks

- Maximum arm-joint change in any one step: `9.5853e-06 rad`.
- Maximum cumulative arm-joint change: `1.6529e-05 rad`.
- Maximum finger-joint change in one step: `7.7760e-05 rad`.
- Maximum wrist force-norm change in one step: `0.02403 N`.
- Wrist force norm: `5.1011994 N` initially and `5.1011734 N` finally.
- Maximum wrist torque-norm change in one step: `0.03450 Nm`.
- No joint or wrench anomaly threshold was reached.

## RGB-D

- `before/` and `after/` each contain left/right RGB PNGs, depth visualization PNGs, and raw aligned 32FC1 depth arrays.
- All 307,200 pixels in each raw depth image were finite.
- The views show the expected small base/arm pose change with no obvious gross penetration or corrupted rendering. They do not provide authoritative physical-contact sensing.

## Files and entry point

- `rotation_log.json`: complete initial sample, all 60 per-step samples and metrics, and final result.
- `/workspace/scripts/base_rotate_checked.py`: ROS 2 entry point used for this run; dependencies and command scope are documented in its module docstring.

