# Single Edge Mission Implementation Plan

**Goal:** Drive from one confirmed AprilTag to one adjacent AprilTag using the existing electromagnetic line follower.

**Architecture:** A pure state machine translates tag IDs to `START_FOLLOWING` or `ARRIVED` events. The ROS node publishes follower enable commands and a zero `Twist` only at startup and arrival; it never sends a non-zero velocity.

**Files:**
- Create: `src/grid_line_mission/grid_line_mission/single_edge_logic.py`
- Create: `src/grid_line_mission/grid_line_mission/single_edge_mission.py`
- Create: `src/grid_line_mission/test/test_single_edge_logic.py`
- Create: `src/grid_line_mission/config/single_edge_mission.yaml`
- Create: `src/grid_line_mission/launch/single_edge_mission.launch.py`
- Modify: `src/grid_line_mission/package.xml`, `src/grid_line_mission/setup.py`

**Verification:** The state-machine tests cover start, unrelated, arrival, and terminal events. Python syntax and package metadata are checked locally. RDK X5 validation uses Tag 0 and Tag 1 with the line follower enabled only by the mission node.
