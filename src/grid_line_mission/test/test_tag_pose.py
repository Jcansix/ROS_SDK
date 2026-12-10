import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))


class TestTagPose(unittest.TestCase):

    def test_pose_vector_contains_distance_and_rotation(self):
        from grid_line_mission.tag_pose import pose_vector

        vector = pose_vector(1, [0.1, -0.2, 0.5], [0.0, 0.0, math.pi / 2])

        self.assertEqual(vector[0], 1.0)
        self.assertAlmostEqual(vector[3], 0.5)
        self.assertAlmostEqual(vector[6], math.pi / 2)
