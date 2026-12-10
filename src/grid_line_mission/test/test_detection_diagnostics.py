import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent))


class TestDetectionDiagnostics(unittest.TestCase):

    def test_summarizes_candidate_count_confirmation_and_tag_pixels(self):
        from grid_line_mission.detection_diagnostics import DetectionDiagnostics

        diagnostics = DetectionDiagnostics()
        corners = np.array([[[10.0, 20.0], [50.0, 20.0],
                             [50.0, 60.0], [10.0, 60.0]]])

        diagnostics.observe(
            image_shape=(480, 640),
            detected_ids=[1],
            detected_corners=[corners],
            rejected_count=7,
            candidate_id=1,
            candidate_count=2,
            stable_id=None)

        summary = diagnostics.summary()

        self.assertEqual(summary['frames'], 1)
        self.assertEqual(summary['image_size'], (640, 480))
        self.assertEqual(summary['rejected_candidates'], 7)
        self.assertEqual(summary['tag_frames'][1], 1)
        self.assertAlmostEqual(summary['tag_side_px'][1], 40.0)
        self.assertEqual(summary['candidate_id'], 1)
        self.assertEqual(summary['candidate_count'], 2)
        self.assertIsNone(summary['stable_id'])

    def test_reset_starts_a_new_reporting_window(self):
        from grid_line_mission.detection_diagnostics import DetectionDiagnostics

        diagnostics = DetectionDiagnostics()
        diagnostics.observe(
            image_shape=(480, 640),
            detected_ids=[],
            detected_corners=[],
            rejected_count=3,
            candidate_id=None,
            candidate_count=0,
            stable_id=None)

        diagnostics.reset()

        self.assertEqual(diagnostics.summary()['frames'], 0)
