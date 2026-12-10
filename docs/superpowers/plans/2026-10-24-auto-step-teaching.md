# Automatic Step Teaching Implementation Plan

> Use superpowers:executing-plans for inline execution. User authorization covers this workflow; no further design approval is needed.

**Goal:** Save a taught station, advance 0.50 m, stop, and wait for manual alignment before recording the next station.

**Architecture:** Preserve manual teaching. Add `--auto-step --from-tag ID`, and reuse the existing controller in a single-step subprocess. Disable visual distance compensation only during teaching steps. The subprocess owns its line follower and exits after verified stopping. A failed movement requires manual recovery, never automatic full-distance retry.

**Tech stack:** Python, ROS 2 Humble, rclpy, existing electromagnetic follower, unittest.

**Spec:** This turn's user request. Route 16 to 0; segment 0.5 m; camera-to-reflector offset -0.375 m; station tolerance 0.06 m. Preserve the existing Tag 16 reference.

## Constraints

- No movement on startup, file discovery, failed capture, or cancellation.
- Successful save followed by cancellation must not automatically advance.
- Travel 0.50 m from the current odometry origin without station-offset compensation.
- Preserve normal mission behavior and all sensor/line/corridor/standstill checks.
- Stop the movement publisher before manual adjustment or another capture.
- Move Tag 1 to terminal Tag 0 after the final visual capture, then finish.
- Deployment and tests do not automatically move the real robot.

## Tasks

### 1. Reusable single-segment motion

Files: `control.py`, `teach_step_node.py`, `test_teach_step.py`, ROS test.

- [x] Add failing tests for an uncompensated 0.5 m step, normal compensated behavior, no final Tag, reset and line loss.
- [x] Add validated boolean `Settings.compensate_station_offset=True`.
- [x] Compute `final_target = segment_m - (forward if compensate_station_offset else 0.)`.
- [x] Reuse `MissionNode`; automatically start one step after valid prerequisites and clean up its follower on every exit.
- [x] Verify the ROS step on isolated topics, including zero commands after stop.

### 2. Capture/advance/manual-adjust wizard

Files: `teach_auto.py`, `teach_cli.py`, `test_teach_auto.py`.

Interfaces: `teach_auto_interactively(path, route, spacing, from_tag, ..., runner, mover, sleep_fn)` and `run_teaching_step(path, current, following, spacing, params_file, timeout)`.

- [x] Test actual file save precedes a two-second grace and exactly one movement.
- [x] Test failed/cancelled/unchanged capture and startup do not move.
- [x] Test partial movement requires explicit manual arrival confirmation, never automatic retry.
- [x] Test descending IDs and final 1 to 0 movement without a Tag 0 capture.
- [x] Add opt-in CLI flags and retain the existing manual workflow.

### 3. Deploy and verify

- [x] Document `n` for an already captured start, Enter after alignment, automatic moves, cancellation and recovery.
- [x] Run pure tests and isolated ROS regression tests.
- [x] Back up source/reference data; deploy and compile.
- [x] Check installed/source equality and launch the wizard with `q` to prove startup does not move.
- [x] Leave only sensors/vision running and report the exact user command.
