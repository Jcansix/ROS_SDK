import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))


class TestTagConfirmation(unittest.TestCase):

    def test_confirms_same_valid_tag_after_three_frames(self):
        from grid_line_mission.tag_confirmation import TagConfirmation

        confirmation = TagConfirmation(valid_ids=range(10), required_frames=3)

        self.assertIsNone(confirmation.observe([4]))
        self.assertIsNone(confirmation.observe([4]))
        self.assertEqual(confirmation.observe([4]), 4)

    def test_resets_when_a_frame_has_no_tag(self):
        from grid_line_mission.tag_confirmation import TagConfirmation

        confirmation = TagConfirmation(valid_ids=range(10), required_frames=3)

        self.assertIsNone(confirmation.observe([2]))
        self.assertIsNone(confirmation.observe([]))
        self.assertIsNone(confirmation.observe([2]))
        self.assertIsNone(confirmation.observe([2]))
        self.assertEqual(confirmation.observe([2]), 2)

    def test_rejects_frame_with_more_than_one_valid_tag(self):
        from grid_line_mission.tag_confirmation import TagConfirmation

        confirmation = TagConfirmation(valid_ids=range(10), required_frames=3)

        self.assertIsNone(confirmation.observe([1, 2]))
        self.assertIsNone(confirmation.observe([1]))
        self.assertIsNone(confirmation.observe([1]))
        self.assertEqual(confirmation.observe([1]), 1)

    def test_reports_stable_tag_after_required_frames(self):
        from grid_line_mission.tag_confirmation import TagConfirmation

        confirmation = TagConfirmation(valid_ids=range(10), required_frames=3)

        confirmation.observe([5])
        confirmation.observe([5])
        self.assertIsNone(confirmation.stable_tag_id())
        confirmation.observe([5])
        self.assertEqual(confirmation.stable_tag_id(), 5)

    def test_reports_current_candidate_for_diagnostics(self):
        from grid_line_mission.tag_confirmation import TagConfirmation

        confirmation = TagConfirmation(valid_ids=range(10), required_frames=3)
        confirmation.observe([1])
        confirmation.observe([1])

        self.assertEqual(
            confirmation.debug_state(),
            {'candidate_id': 1, 'candidate_count': 2, 'stable_id': None})
