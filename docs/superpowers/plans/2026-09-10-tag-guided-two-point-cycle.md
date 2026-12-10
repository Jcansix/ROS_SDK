# Tag Guided Two Point Cycle Implementation Plan

**Goal:** Replace open-loop reverse travel with Tag-referenced endpoint verification, IMU-controlled 180-degree turns, and forward electromagnetic line following.

**Architecture:** The AprilTag node publishes stable ID and `solvePnP` pose from the calibrated 640x480 USB camera. A reference recorder averages stable endpoint poses while the vehicle is manually aligned. The mission only enables line following after Tag/IMU preconditions are satisfied; it stops at each endpoint, checks its Tag pose against that endpoint's reference, turns 180 degrees from IMU yaw, waits for a centered electromagnetic line, and follows forward to the other endpoint.

**Tech Stack:** ROS2 Humble, rclpy, OpenCV 4.10 ArUco AprilTag dictionary, cv_bridge, sensor_msgs/Imu, std_msgs, geometry_msgs.

**Global Constraints:** Tag family is `tag36h11`; black tag square is `0.05 m`; image resolution is `640x480`; camera mount is `(x=0.20, y=0.00, z=0.24, roll=0, pitch=-0.523599, yaw=0)` relative to `base_footprint`; no Nav2 or teleop publisher may command `/cmd_vel` while testing.

### Task 1: Capture Endpoint References

Create `tag_reference_recorder` to subscribe to `/grid/tag_pose`, collect N samples for a requested Tag ID, calculate their mean, and write a YAML block. The recorder makes reference data explicit instead of embedding guessed geometric values in the mission.

### Task 2: Validate IMU Yaw

Update the cycle mission to subscribe to `/imu/data` by default and reject automatic turning if it receives no valid orientation. Keep turning disabled until the RDK X5 confirms `/imu/data_raw` and `/imu/data` are live.

### Task 3: Apply Reference Preconditions

Read Tag 0/1 reference poses from `tag_reference.yaml`. Stop at an endpoint when current pose exceeds configured translation or yaw tolerance, then make a bounded yaw-only correction before the IMU 180-degree turn. Forward line following remains owned by `em_line_follower_node`.
