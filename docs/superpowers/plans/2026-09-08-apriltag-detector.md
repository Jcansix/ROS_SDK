# AprilTag Detector Implementation Plan

**Goal:** Add a USB-camera AprilTag detector that publishes stable tag IDs without controlling the robot.

**Architecture:** `apriltag_detector` subscribes to an image topic, uses OpenCV's `DICT_APRILTAG_36h11` detector, and feeds detected IDs to a pure-Python confirmer. The confirmer publishes an ID only after the same valid ID is observed for a configured number of consecutive frames.

**Files:**
- Create: `src/grid_line_mission/grid_line_mission/tag_confirmation.py`
- Create: `src/grid_line_mission/grid_line_mission/apriltag_detector.py`
- Create: `src/grid_line_mission/test/test_tag_confirmation.py`
- Create: `src/grid_line_mission/config/apriltag_detector.yaml`
- Create: `src/grid_line_mission/launch/apriltag_detector.launch.py`
- Create: package metadata and installation files for `grid_line_mission`.

**Verification:** Run the pure confirmation test, compile Python sources, then build the package on the RDK X5 and use `ros2 topic echo /grid/tag_id` while showing Tag 0 and Tag 1 to the USB camera.
