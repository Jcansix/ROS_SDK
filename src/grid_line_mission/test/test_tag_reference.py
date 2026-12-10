import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))


class TestTagReference(unittest.TestCase):

    def test_average_reference_pose_after_requested_samples(self):
        from grid_line_mission.tag_reference import TagReferenceCollector

        collector = TagReferenceCollector(tag_id=1, sample_count=3)
        self.assertFalse(collector.add([1.0, 0.1, 0.2, 0.3, 0.0, 0.0, 0.1]))
        self.assertFalse(collector.add([1.0, 0.2, 0.3, 0.4, 0.0, 0.0, 0.2]))
        self.assertTrue(collector.add([1.0, 0.3, 0.4, 0.5, 0.0, 0.0, 0.3]))

        reference = collector.reference()
        self.assertEqual(reference['tag_id'], 1)
        self.assertEqual(reference['sample_count'], 3)
        self.assertAlmostEqual(reference['translation'][0], 0.2)
        self.assertAlmostEqual(reference['translation'][2], 0.4)

    def test_ignores_other_tag_ids(self):
        from grid_line_mission.tag_reference import TagReferenceCollector

        collector = TagReferenceCollector(tag_id=0, sample_count=2)
        self.assertFalse(collector.add([1.0, 0.1, 0.2, 0.3, 0.0, 0.0, 0.1]))
        self.assertFalse(collector.add([0.0, 0.1, 0.2, 0.3, 0.0, 0.0, 0.1]))
        self.assertTrue(collector.add([0.0, 0.1, 0.2, 0.3, 0.0, 0.0, 0.1]))
