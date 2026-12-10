import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))


class TestPoseCorrection(unittest.TestCase):

    def test_loads_ros_camera_calibration_yaml(self):
        from grid_line_mission.camera_calibration import load_camera_calibration

        matrix, distortion = load_camera_calibration(
            Path(__file__).parent.parent / 'config' / 'camera_info_test.yaml')
        self.assertAlmostEqual(matrix[0, 0], 302.9872197)
        self.assertAlmostEqual(matrix[1, 2], 203.8689593)
        self.assertAlmostEqual(distortion[1], -0.1346435185)

    def test_loads_recorder_reference(self):
        from grid_line_mission.pose_correction import load_tag_reference

        reference = load_tag_reference(
            Path(__file__).parent.parent / 'config' / 'tag_1_reference.yaml', 1)
        self.assertEqual(reference['tag_id'], 1)
        self.assertAlmostEqual(reference['translation'][2], 0.4233275969)

    def test_same_pose_has_zero_yaw_error(self):
        from grid_line_mission.pose_correction import yaw_error_from_tag_pose

        pose = [1.0, 0.03, 0.03, 0.42, 0.0079, -2.6689, 1.6367]
        reference = {
            'translation': pose[1:4],
            'rotation': pose[4:7],
        }
        self.assertAlmostEqual(
            yaw_error_from_tag_pose(pose, reference), 0.0, places=6)

    def test_positive_relative_camera_yaw_needs_right_correction(self):
        from grid_line_mission.pose_correction import yaw_error_from_tag_pose

        reference = {
            'translation': [0.0, 0.0, 0.4],
            'rotation': [0.0, 0.0, 0.0],
        }
        current = [1.0, 0.0, 0.0, 0.4, 0.0, 0.0, math.radians(10.0)]
        self.assertAlmostEqual(
            yaw_error_from_tag_pose(current, reference), math.radians(-10.0),
            places=5)
