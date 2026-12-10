import unittest


class TestCycleLogic(unittest.TestCase):

    def test_next_waypoint_index_alternates_between_two_points(self):
        from nav2_waypoint_cycle.cycle_logic import next_waypoint_index

        self.assertEqual(next_waypoint_index(0), 1)
        self.assertEqual(next_waypoint_index(1), 0)
