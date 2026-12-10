import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))


class TestTwoPointCycleLogic(unittest.TestCase):

    def test_starts_from_tag_zero_and_expects_tag_one(self):
        from grid_line_mission.two_point_cycle_logic import TwoPointCycleLogic

        mission = TwoPointCycleLogic(tag_a_id=0, tag_b_id=1)

        self.assertEqual(mission.observe_tag(0), 'START_FOLLOWING')
        self.assertEqual(mission.expected_tag_id, 1)

    def test_tag_one_starts_pose_correction_toward_tag_zero(self):
        from grid_line_mission.two_point_cycle_logic import TwoPointCycleLogic

        mission = TwoPointCycleLogic(tag_a_id=0, tag_b_id=1)
        mission.observe_tag(0)

        self.assertEqual(mission.observe_tag(1), 'START_CORRECTION')
        self.assertEqual(mission.finish_correction(), 'START_TURN')
        self.assertEqual(mission.finish_turn(), 'WAIT_LINE')
        self.assertEqual(mission.expected_tag_id, 0)

    def test_tag_zero_after_reacquire_resumes_forward_cycle(self):
        from grid_line_mission.two_point_cycle_logic import TwoPointCycleLogic

        mission = TwoPointCycleLogic(tag_a_id=0, tag_b_id=1)
        mission.observe_tag(0)
        mission.observe_tag(1)

        self.assertEqual(mission.finish_correction(), 'START_TURN')
        self.assertEqual(mission.finish_turn(), 'WAIT_LINE')
        self.assertEqual(mission.observe_line(True), 'RESUME_FOLLOWING')
        self.assertEqual(mission.expected_tag_id, 0)
