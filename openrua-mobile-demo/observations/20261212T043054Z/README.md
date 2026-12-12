# Contiguous two-pair yaw probe — 2026-12-12T04:30:54Z

## Commands

Two `angular.z = +0.10 rad/s` commands with zero linear velocity were published back-to-back. Because the first pair stayed below the absolute translation, joint, and wrench thresholds, a second back-to-back pair was published. No arm or gripper command was sent.

## Timing limitation

The first pair produced synchronized samples at simulation times 4.10 and 4.15 s and is fully recorded in `pair_probe_log.json`. The second pair did not produce synchronized samples within the monitor's 8-second wall-clock timeout, so the monitor stopped and exited. A later read-only check found simulation time at 4.25 s, proving that both delayed commands eventually executed.

The final state is preserved in `late_final_state.json`. The individual intermediate sample at 4.20 s cannot be recovered from the volatile ROS topics, so the second pair has only aggregate start-to-final metrics. No command was resent.

## Response

- First pair: `+0.025173539 degrees`, `0.078345 mm` translation, `0.178316 m/rad` coupling.
- Second pair, aggregate: `+0.025627585 degrees`, `0.072601 mm` translation, `0.162315 m/rad` coupling.
- All four ticks: `+0.050801124 degrees`, `0.150946 mm` translation, `0.170244 m/rad` coupling.
- Mean response: about `0.01270 degrees/tick`.
- Ideal response for each 0.05 s tick at 0.10 rad/s is `0.28648 degrees/tick`; measured efficiency was about 4.4%.

The second pair improved angle per tick by only about 1.8% relative to the first pair, which is not a meaningful improvement and matches the low-response tail of the earlier isolated-step run. Contiguous pairing therefore did not solve the yaw-response problem.

The coupling ratio remained far above the proposed `0.05 m/rad` limit. The formal coupling stop condition was not evaluated during the run because cumulative yaw never reached its 0.20-degree activation point; nevertheless, the measured low-angle result confirms that coupling persists. Absolute translation thresholds were not reached: maximum recorded first-pair tick translation was 0.0404 mm and total four-tick translation was 0.1509 mm.

The test stopped on interface/synchronization timeout and no further commands were sent.

