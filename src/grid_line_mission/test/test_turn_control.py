import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))


class TestTurnControl(unittest.TestCase):

    def test_yaw_from_identity_quaternion_is_zero(self):
        from grid_line_mission.turn_control import yaw_from_quaternion

        self.assertAlmostEqual(yaw_from_quaternion(0.0, 0.0, 0.0, 1.0), 0.0)

    def test_yaw_from_half_turn_quaternion_is_pi(self):
        from grid_line_mission.turn_control import yaw_from_quaternion

        self.assertAlmostEqual(
            abs(yaw_from_quaternion(0.0, 0.0, 1.0, 0.0)), math.pi)

    def test_angle_delta_wraps_at_pi(self):
        from grid_line_mission.turn_control import angle_delta

        self.assertAlmostEqual(
            angle_delta(-math.pi + 0.05, math.pi - 0.05), 0.10, places=6)
