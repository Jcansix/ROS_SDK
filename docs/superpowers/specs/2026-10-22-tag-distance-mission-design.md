# Tag distance mission

## Accepted requirements

- Straight, forward electromagnetic line following on the existing WHEELTEC ROS2 Humble robot.
- Route Tag 0 -> Tag 1 -> Tag 2. Two nominal segments, each 0.50 m.
- Stop within 0.05 m of each surveyed station; actual accuracy requires independent physical measurement.
- Dwell at least 3.0 seconds after confirmed standstill at Tag 1. Remain stopped at Tag 2.
- At every station, a fixed AprilTag is visible. Compare fresh camera observations with a manually taught reference; use along-track error to shorten/lengthen the next segment. No autonomous reverse correction.

## Geometry and calibration

Define T_A_B as the transform from B into A. The detector supplies T_camera_tag with the image acquisition timestamp. Calibration stores T_base_camera, including optical camera axis convention. The station error transform is:

`T_referenceBase_currentBase = T_base_camera * T_camera_tag_reference * inverse(T_camera_tag_current) * inverse(T_base_camera)`.

Its x translation is positive when the vehicle is ahead of the taught station. Next target distance is `0.50 - x_error`. Reject excessive lateral/heading/longitudinal errors. Route distances are between ideal stations, not unconditional additional distances from actual stops.

Existing references must not be silently reused: Tag 2 has no reference and existing camera calibration files disagree. A new explicitly calibrated station file is required, including size, image dimensions, K/D and camera extrinsics. A teach tool records fresh stationary poses for IDs 0/1/2. No default fabricated station poses.

## Architecture

New independent package `tag_distance_mission`, leaving old missions intact:

- Pure geometry, reference validation and stationary sample aggregation.
- Pure controller consuming odometry, line observations, timestamped station offsets; emitting state and bounded velocities.
- New stamped AprilTag detector with per-ID PoseStamped topics, intrinsic calibration and reprojection/size filters.
- ROS adapter using existing C++ follower remapped to an internal velocity topic. Only the new adapter emits final `/cmd_vel` in this launch.
- Record tool for taught station poses; configuration, launch and Chinese operating guide.

## Control and failure handling

Default cruise 0.05 m/s; approach speed decreases with distance. Minimum stable speed and braking allowance are configurable and must be measured. Straight-line progress is the odometry displacement projected onto segment-start heading. Standstill requires consecutive fresh odometry observations over a duration, including angular velocity.

Explicit start service; sensors must be ready first. Stop/abort service latches ERROR. Stale odometry, lost/stale line, stale follower command, invalid/jumping odometry, excessive path deviation or travel timeout latch ERROR and continuously command zero. Visual observations are required only while stopped; use unique acquisition timestamps after confirmed standstill. At arrival, verify visual offset <=0.05 m before continuing; on failure remain stopped. Never label visual/odometric checks as independent physical accuracy proof.

Only fresh poses of the expected station can unlock the next segment. Final station is visually verified before DONE. Wait for at least 3 seconds after standstill at the middle station; missing Tag keeps it stopped and eventually faults. Initial state and DONE continue outputting zero.

## Verification and rollout

Run existing baseline and new geometry/controller/recording tests locally. User subsequently requested deferring robot environment work and deployment: deliver source and deployment instructions now. Robot-side colcon build and synthetic ROS integration remain for that later phase. Integration tests force all topics into a unique test namespace; additionally use an isolated ROS domain. Deploy only the new package to a dedicated workspace, with existing installation as underlay. Real driving needs calibrated references and an explicit movement-test instruction. No claim of <=5 cm physical performance without measured runs.
