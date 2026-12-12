# Read-only simulation observation — 2026-12-12T03:51:15Z

No motion, gripper, planning, or control commands were sent during this check.

## Connection and ROS graph

- OpenRUA runtime status: `ready` (`connection ready; acquire current observations`).
- Live nodes included `robot_bridge`, `robot_state_publisher`, and MoveIt nodes.
- Left RGB and depth topics each had one publisher from `robot_bridge`.
- Measured on-demand rates: RGB about 2.0 Hz; depth about 2.0 Hz.
- MoveIt planning/IK/FK services were present, but `ros2 action list -t` returned no action servers. The trajectory, gripper, and MoveIt action endpoints declared by `/robot/machine.yaml` were therefore not live at observation time.
- Simulation clock remained at 0.5 s, consistent with the manifest's paused-clock simulation mode.

## Left camera

- RGB: `left_rgb.png`, 640x480, optical frame `robot0_agentview_left_optical_frame`.
- Depth visualization: `left_depth.png`; raw metres: `left_depth.npy`, 480x640 float32.
- Depth validity: 307200/307200 finite pixels, no zeros, NaNs, or infinities; range 0.3810–1.8182 m; median 0.7535 m.
- Visual content: kitchen cabinetry/counter and cooking range/oven, with the robot arm occupying much of the right foreground. RGB and depth silhouettes were aligned; no blank/corrupt frame was observed.

## Robot pose and state

- Base odometry (`world -> base_footprint`): position `(0.799924, -2.218064, 0.0)` m; quaternion `(0, 0, -0.999999972, -0.000234867)`; zero reported twist.
- Base TF (`world -> panda_link0`): translation `(0.800, -2.218, 0.700)` m; RPY approximately `(0, 0, 3.141)` rad.
- Hand TF (`world -> panda_hand`): translation `(0.659, -2.219, 1.651)` m; quaternion `(-0.289, 0.957, 0.011, -0.039)`; RPY approximately `(3.098, -0.068, -2.554)` rad.
- Arm joint positions (rad), joints 1–7: `[-0.002197, -0.215934, 0.001294, -0.508721, 0.005876, 0.373472, 0.203553]`.
- A repeated read returned identical positions and odometry. Joint-state velocity fields were nonzero but the simulation timestamp was unchanged; these are stale values from the paused simulation tick, not evidence of wall-clock motion.

