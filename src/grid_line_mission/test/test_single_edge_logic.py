import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))


class TestSingleEdgeLogic(unittest.TestCase):

    def test_starts_following_when_start_tag_arrives(self):
        from grid_line_mission.single_edge_logic import SingleEdgeLogic

        mission = SingleEdgeLogic(start_tag_id=0, goal_tag_id=1)

        self.assertEqual(mission.observe_tag(0), 'START_FOLLOWING')

    def test_ignores_other_tag_while_waiting_for_start(self):
        from grid_line_mission.single_edge_logic import SingleEdgeLogic

        mission = SingleEdgeLogic(start_tag_id=0, goal_tag_id=1)

        self.assertIsNone(mission.observe_tag(7))

    def test_stops_only_when_goal_arrives_after_start(self):
        from grid_line_mission.single_edge_logic import SingleEdgeLogic

        mission = SingleEdgeLogic(start_tag_id=0, goal_tag_id=1)

        mission.observe_tag(0)
        self.assertIsNone(mission.observe_tag(7))
        self.assertEqual(mission.observe_tag(1), 'ARRIVED')
        self.assertIsNone(mission.observe_tag(1))
