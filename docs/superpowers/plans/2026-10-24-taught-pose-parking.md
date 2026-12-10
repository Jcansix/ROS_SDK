# Taught-pose parking implementation plan

**Goal:** Reproduce the manually taught reflector stopping poses on route 16 to 0; prepare one running environment in IDLE and let the operator start it.

**Approved design:** Use each stored full camera-to-Tag transform as the parking reference. Travel by odometry to an early approach point, stop and measure a fresh stable Tag window, advance in bounded forward-only increments if short, then verify and dwell. Keep the final Tag 0 segment odometry-only. Do not reverse or start the vehicle during deployment.

**Constraints:** Existing 50 mm tag36h11 references; camera-to-reflector horizontal offset -0.375 m; 0.5 m nominal segments; 0.2 m/s cruise; 5 s station dwell; 0.06 m total-position and lateral limits. Taught-position replay does not independently certify physical accuracy. No Git repository is present; use explicit local/robot backups.

## 1. Reference geometry and regression tests
- [x] Add `reflector_taught_offset(reference, current, base_camera, camera_to_reflector_xy)` in `reflector.py` using `delta = base_camera @ reference @ inv(current) @ inv(base_camera)`, then the displacement of the reflector point under delta. The identical taught pose must return zero even if the geometric-spacing model reports a bias.
- [x] Test zero at the recorded pose, signed translation, and reflector displacement under yaw in `test_taught_parking.py`; observe failure before implementation.

## 2. Stationary visual correction
- [x] Add opt-in `use_taught_parking` settings and validated approach/trim limits in `control.py`; leave default legacy/teaching behavior intact.
- [x] For a visually referenced next station, stop 0.10 m before nominal target. In WAIT_TAG, permit this early shortfall, use stable fresh measurements, and advance by at most 0.05 m per correction at up to 0.08 m/s. Aim for forward error within 0.02 m; forward overshoot is accepted only within the existing 0.06 m combined-position limit because reverse is disabled.
- [x] Limit correction to five attempts and eight seconds of motion per attempt. Clear stale samples, re-confirm standstill, and restart dwell after every movement. Recheck lateral/heading and total-position limits before departing.
- [x] Preserve nonfinite/discontinuous/stale odometry, lost-line, duplicate-publisher, stop/reset and final-odometry protections. Preserve the just-implemented transient-motion re-settling behavior.
- [x] Test shortfall correction, lost vision, excessive overshoot, attempt/time bounds, fresh measurement requirements, final odometry, full-route completion and no reverse commands.

## 3. ROS wiring, compatibility and deployment
- [x] In `mission_node.py`, select taught-reference geometry only when enabled; keep recorder geometric sanity checks independent. Update `mission.yaml` and force `use_taught_parking:=false` for automatic teaching steps.
- [x] Update README/operator instructions; add a ROS simulation that uses a deliberately biased taught transform and verifies replay, not nominal geometry.
- [x] Run pure regressions, then ROS simulation in an isolated domain with all command topics remapped. Resolve the earlier ROS stale-odometry test failure before reporting success.
- [x] Back up full references and changed robot files. Build the package, verify source/install hashes and all 16 station references, launch exactly one mission with existing sensor drivers, and confirm IDLE, zero velocity, fresh sensors and one cmd_vel publisher. Never call /distance/start.

## Verification outcome

- Final local suite: 154 tests, 14 ROS/POSIX skips, no failures.
- Robot full suite before two final refinements: 152 tests passed, no skips (285.287 s).
- Final robot regression after refinements: 56 tests passed, including biased-reference ROS replay and full-route pure simulation (18.842 s).
- Original ROS stale-odometry failure was reproduced in the synthetic harness; draining 12 callbacks instead of five removed the artificial backlog. Runtime freshness guards were retained.
- Independent code review and scoped follow-up: no actionable findings.
- All 16 recorded poses replay to zero; full reference SHA256 remains 388f0eed3154e0dabca1a2254c8e369f87304319abf107b26bb300be4e432afd.
- Source/install files match; robot launch PID 65211, sensor launch PID 59418.
- Runtime: IDLE, taught_pose enabled, exactly one cmd_vel publisher and one detector; odometry/line/image fresh; commands and odometry speed zero. No real /distance/start was called.
- Evidence: /home/wheeltec/wheeltec_ros2/log/taught_parking_ready_20261024.json, taught_parking_all_tests_20261024.log, taught_parking_final_tests_20261024.log.
- Physical accuracy under the new algorithm remains for the operator-started field run; final Tag0 is odometry-only.

## Field adjustment: early-stop visibility

The first live run stopped at odometric progress 0.408555 m against coarse target 0.411238 m, then timed out awaiting observation Tag14 for physical target15. Fresh video and electromagnetic line were present, but both production and raw decoders found no ID in the saved frame. Changed deployed approach and trim-step limits from 0.10/0.05 m to 0.04/0.04 m to measure closer to the taught viewpoint. Eight complete-route tests and thirteen taught-parking tests pass. This parameter adjustment has not yet been field-validated; no motion is authorized by deployment.

## Tag14 decoder fix

The 4cm field stop also timed out before any trim. Eleven recorded frames all failed robot OpenCV 4.10 default extraction; AprilTag extraction decoded Tag14 in 11/11 and all passed unchanged pose-quality gates. A failing on-robot regression was reproduced. Local OpenCV 5.0 differs, so local success alone was insufficient. Switched to AprilTag extraction first, retained the original extractor as fallback when no valid pose is produced, and limited OpenCV threads in the vision node. Final local155 tests pass with14 skips; on-robot5 vision tests pass; package builds successfully. Native repeated-frame stability is checked before reporting ready. No actual start command is issued.
