import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


class GeometryTests(unittest.TestCase):
    def test_camera_depth_is_projected_into_base_forward_axis(self):
        from tag_distance_mission.geometry import station_offset
        # Optical z is base x, optical x is base -y, optical y is base -z.
        base_camera = np.array([[0, 0, 1, .2], [-1, 0, 0, 0],
                                [0, -1, 0, .24], [0, 0, 0, 1.]])
        reference = np.eye(4)
        reference[:3, 3] = [0, 0, .4]
        current = reference.copy()
        current[2, 3] = .37
        np.testing.assert_allclose(station_offset(reference, current, base_camera),
                                   [.03, 0, 0], atol=1e-9)
        current[2, 3] = .42
        self.assertAlmostEqual(station_offset(reference, current, base_camera)[0], -.02)

    def test_camera_lever_arm_does_not_turn_rotation_into_translation(self):
        from tag_distance_mission.geometry import station_offset
        a = math.radians(8)
        c, s = math.cos(a), math.sin(a)
        base_camera = np.array([[0, -.5, .866025403784, .2], [-1, 0, 0, .03],
                                [0, -.866025403784, -.5, .24], [0, 0, 0, 1.]])
        reference_base = np.eye(4)
        reference_base[:3, 3] = [.8, .1, 0]
        displacement = np.array([[c, -s, 0, .02], [s, c, 0, -.01],
                                 [0, 0, 1, 0], [0, 0, 0, 1.]])
        tag = np.eye(4)
        tag[:3, 3] = [1.1, .1, 0]
        reference = np.linalg.inv(reference_base @ base_camera) @ tag
        current = np.linalg.inv(reference_base @ displacement @ base_camera) @ tag
        np.testing.assert_allclose(station_offset(reference, current, base_camera),
                                   [.02, -.01, a], atol=1e-9)

    def test_invalid_rotation_and_nonfinite_pose_are_rejected(self):
        from tag_distance_mission.geometry import validate_transform, pose_matrix
        bad = np.eye(4)
        bad[0, 0] = -1
        with self.assertRaises(ValueError):
            validate_transform(bad)
        with self.assertRaises(ValueError):
            pose_matrix([float('nan'), 0, 1], [0, 0, 0, 1])
        with self.assertRaises(ValueError):
            pose_matrix([0, 0, 1], [0, 0, 0, 0])

    def test_pose_average_handles_opposite_quaternion_signs(self):
        from tag_distance_mission.geometry import mean_pose, pose_matrix
        p = pose_matrix([.1, .2, .5], [0, 0, 1, 0])
        q = pose_matrix([.12, .2, .5], [0, 0, -1, 0])
        result = mean_pose([p, q], max_translation_spread=.03, max_angle_spread=.1)
        np.testing.assert_allclose(result[:3, 3], [.11, .2, .5])
        np.testing.assert_allclose(result[:3, :3], np.diag([-1, -1, 1]))

    def test_pose_average_rejects_unstable_observations(self):
        from tag_distance_mission.geometry import mean_pose
        a, b = np.eye(4), np.eye(4)
        b[0, 3] = .08
        with self.assertRaises(ValueError):
            mean_pose([a, b], max_translation_spread=.01, max_angle_spread=.1)


if __name__ == '__main__':
    unittest.main()
