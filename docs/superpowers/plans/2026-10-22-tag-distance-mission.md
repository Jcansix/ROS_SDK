# Tag Distance Mission Implementation Plan

**Goal:** Tag 0 -> 1 -> 2, two 0.50 m segments, low-speed line following, camera-corrected segment origins, 3 s dwell and final stop.

**Architecture:** Pure geometry and controller plus ROS vision, teaching and mission adapters in a separate ament_python package.

**Tech Stack:** ROS2 Humble, Python, numpy, OpenCV ArUco, existing em_line_sensor C++ follower.

**Spec:** `docs/superpowers/specs/2026-10-22-tag-distance-mission-design.md`

## Global constraints

- Nominal segment length 0.50 m; station error limit 0.05 m; middle dwell >=3.0 s after standstill.
- No modifications to existing mission/driver packages; no real motion during development.
- Current source directory has no Git repository; use the new package directory for isolation, no commits/worktree available.
- Robot SSH authentication must remain outside project files.

## Tasks

1. Geometry and calibration (`geometry.py`, `references.py`, `test_geometry.py`): first test positive/negative longitudinal offsets, pitched-camera rotation and lever arm, invalid transforms and noisy/duplicate samples. Run `python -m unittest discover -s src/tag_distance_mission/test -v`, observe missing implementation failure, then implement and verify.
2. Controller (`control.py`, `test_control.py`): test complete two-segment sequence, +0.02 m correction -> 0.48 m travel, final stop, true standstill/dwell, deceleration, wrong/stale/replayed Tag, stale sensors, odometry discontinuities and out-of-tolerance arrivals. Implement the state machine after failing tests.
3. ROS integration (`vision_node.py`, `mission_node.py`, `record_node.py`, launch/config/package metadata): timestamp camera messages at acquisition, reject invalid images/poses, remap follower output, validate references at startup, expose start/stop services and publish status. Add synthetic ROS integration checks where ROS is available.
4. Delivery (`README.md`): document calibration, surveyed station layout, safe startup and acceptance measurements. Per subsequent user direction, defer all robot environment/deployment work. Deliver a local archive and report actual local checks; leave colcon build, synthetic ROS integration and real motion validation for the deployment phase.
