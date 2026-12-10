# Nav2 Two Point Cycle Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a ROS2 demo node that repeatedly navigates between two fixed map-frame poses through Nav2.

**Architecture:** The node owns only the A/B state and submits one `nav2_msgs/action/NavigateToPose` goal at a time. Nav2 retains ownership of localization, planning, obstacle avoidance, and `/cmd_vel`; the demo stops its loop after a rejected, aborted, canceled, or otherwise failed goal.

**Tech Stack:** ROS2 Humble, Python `rclpy`, Nav2 `NavigateToPose`, `pytest`.

---

### Task 1: Isolate the A/B switching rule

**Files:**
- Create: `src/nav2_waypoint_cycle/nav2_waypoint_cycle/cycle_logic.py`
- Create: `src/nav2_waypoint_cycle/test/test_cycle_logic.py`

- [ ] **Step 1: Write the failing test**

```python
from nav2_waypoint_cycle.cycle_logic import next_waypoint_index


def test_next_waypoint_index_alternates_between_two_points():
    assert next_waypoint_index(0) == 1
    assert next_waypoint_index(1) == 0
```

- [ ] **Step 2: Run the test to verify it fails**

Run: `python3 -m pytest src/nav2_waypoint_cycle/test/test_cycle_logic.py -q`
Expected: import failure because `cycle_logic.py` does not yet exist.

- [ ] **Step 3: Implement the pure switching helper**

```python
def next_waypoint_index(current_index):
    return 1 - current_index
```

- [ ] **Step 4: Run the test to verify it passes**

Run: `python3 -m pytest src/nav2_waypoint_cycle/test/test_cycle_logic.py -q`
Expected: `1 passed`.

### Task 2: Submit one Nav2 goal at a time

**Files:**
- Modify: `src/nav2_waypoint_cycle/nav2_waypoint_cycle/waypoint_cycle.py`
- Modify: `src/nav2_waypoint_cycle/package.xml`

- [ ] **Step 1: Replace RViz-click goal publication with an ActionClient**

Use `ActionClient(..., NavigateToPose, action_name)`, wait for the server, and submit the current fixed pose only after the previous goal succeeds.

- [ ] **Step 2: Stop the cycle on a failed result**

Treat every result other than `GoalStatus.STATUS_SUCCEEDED` as terminal, write an error log, and do not issue another goal.

### Task 3: Make points configurable and runnable

**Files:**
- Create: `src/nav2_waypoint_cycle/config/two_point_cycle.yaml`
- Create: `src/nav2_waypoint_cycle/launch/two_point_cycle.launch.py`
- Modify: `src/nav2_waypoint_cycle/setup.py`

- [ ] **Step 1: Declare map-frame A/B pose parameters**

Supply `point_a_x`, `point_a_y`, `point_a_yaw`, `point_b_x`, `point_b_y`, `point_b_yaw`, plus `frame_id`, `action_name`, `cycle_enabled`, `start_at_a`, and `goal_pause_sec`.

- [ ] **Step 2: Install launch and configuration files**

Ensure `colcon build --packages-select nav2_waypoint_cycle` installs the runnable launch file and default parameters.

- [ ] **Step 3: Verify source and package metadata**

Run: `python3 -m compileall src/nav2_waypoint_cycle/nav2_waypoint_cycle` and `colcon build --packages-select nav2_waypoint_cycle` on the RDK X5.

