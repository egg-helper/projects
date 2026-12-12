# Zero-command settling check — 2026-12-12T04:14:01Z

## Outcome

The paused simulation was advanced with seven recorded `/cmd_vel` messages. Every component of every `geometry_msgs/msg/Twist` was exactly zero. No rotation, translation, arm, gripper, planning, camera-scan, or mapping command was sent.

The run stopped automatically with status **converged** after two consecutive samples met the settling thresholds. Simulation time advanced from 0.70 s to 1.05 s (0.05 s per zero command).

## Convergence evidence

Maximum arm-joint position change per step, radians:

`[3.467e-08, 1.862e-09, 1.191e-09, 7.162e-10, 1.112e-09, 8.220e-10, 1.575e-10]`

The largest cumulative change among arm joints 1–7 was `panda_joint6 = -3.808e-08 rad`. Final arm-joint velocities were all below `4.1e-09 rad/s`, so the seven arm joints were effectively stationary throughout this check.

Maximum finger-joint position change per step, radians:

`[0.0036766, 0.0024441, 0.0013805, 0.0007731, 0.0004325, 0.0002418, 0.0001352]`

The finger increments decreased monotonically. Over all seven steps, finger 1 moved `+0.00908375 rad` and finger 2 moved `-0.00901851 rad`; final speeds were approximately `+0.002016/-0.002003 rad/s`. The fingers were still moving slightly, but both their per-step increments and speeds satisfied the configured settled thresholds for two consecutive samples. This is decaying settling, not sustained drift.

## Base and wrist checks

- Base translation over the run: `2.037e-07 m` (0.000204 mm).
- Base yaw change: `-4.827e-06 degrees`.
- Final odometry linear and angular velocities: zero.
- Wrist force norm: `5.1011776 N` to `5.1011994 N` (change `+2.178e-05 N`).
- Wrist torque norm: `0.0247425 Nm` to `0.0248376 Nm`.
- No base or wrist anomaly threshold was approached.
- `/cmd_vel` had zero publishers after the monitor exited.

## Files and entry point

- `zero_step_log.json`: full joint positions, velocities and efforts; odometry; wrench; and derived metrics for every sample.
- `/workspace/scripts/settle_zero_steps.py`: the ROS 2 entry point used. It depends only on the ROS 2 Python packages listed in its module docstring.

No mapping or scan was started after this check.

