# Two Point Cycle Mission Implementation Plan

**Goal:** Continuously travel between Tag 0 and Tag 1 using electromagnetic line following and a 180-degree odometry turn at each endpoint.

**Architecture:** The mission state machine owns the expected Tag and switches line following on only between endpoints. At an endpoint it disables the follower, commands a bounded in-place rotation from `/odom_combined`, then resumes the follower toward the other Tag. Missing odometry or a turn timeout produces a stopped error state.

**Files:**
- Create: `src/grid_line_mission/grid_line_mission/two_point_cycle_logic.py`
- Create: `src/grid_line_mission/grid_line_mission/two_point_cycle_mission.py`
- Create: `src/grid_line_mission/test/test_two_point_cycle_logic.py`
- Create: `src/grid_line_mission/config/two_point_cycle_mission.yaml`
- Create: `src/grid_line_mission/launch/two_point_cycle_mission.launch.py`
- Modify: package metadata and installation entries.

**Verification:** State tests cover start, endpoint switching, repeated loop progression, and angle wrapping. The ROS node receives no direct hardware test on Windows; compile and test it on the RDK X5 before allowing the vehicle to move.
