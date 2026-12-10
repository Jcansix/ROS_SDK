import json
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    import cv2
except ImportError:
    cv2 = None


@unittest.skipIf(cv2 is None or not hasattr(cv2, 'aruco'), 'OpenCV ArUco unavailable')
class VisionTests(unittest.TestCase):
    def setUp(self):
        self.k = np.array([[400., 0, 320], [0, 400., 240], [0, 0, 1]])
        self.d = np.zeros(5)

    def test_recovers_known_distance_from_projected_tag(self):
        from tag_distance_mission.vision import estimate_pose, object_corners
        rvec = np.array([3.05, .1, .02])
        tvec = np.array([.02, .04, .45])
        corners, _ = cv2.projectPoints(object_corners(.08), rvec, tvec, self.k, self.d)
        matrix = estimate_pose(corners, .08, self.k, self.d)
        self.assertIsNotNone(matrix)
        np.testing.assert_allclose(matrix[:3, 3], tvec, atol=.001)

    def test_small_tag_is_rejected(self):
        from tag_distance_mission.vision import estimate_pose
        corners = np.array([[100., 100], [105, 100], [105, 105], [100, 105]])
        self.assertIsNone(estimate_pose(corners, .08, self.k, self.d))

    def test_reflective_floor_tag_with_irregular_border_is_detected(self):
        from tag_distance_mission.vision import Detector
        fixture = Path(__file__).parent / 'fixtures' / 'tag15_reflective_border.png'
        image = cv2.imdecode(np.frombuffer(fixture.read_bytes(), np.uint8), cv2.IMREAD_GRAYSCALE)
        self.assertIsNotNone(image)
        matrix = np.array([[302.9872197, 0., 305.9790068],
                           [0., 303.7793262, 203.8689593], [0., 0., 1.]])
        distortion = np.array([.05972112273, -.1346435185, .001054253329,
                               -.002846053374, .05233214159])
        found = Detector(.05, matrix, distortion, (15,)).detect(image)
        self.assertEqual(set(found), {15})
        self.assertGreater(found[15][2, 3], 0.)

    def test_synthetic_tag_is_detected_and_has_positive_depth(self):
        from tag_distance_mission.vision import Detector
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        if hasattr(cv2.aruco, 'generateImageMarker'):
            marker = cv2.aruco.generateImageMarker(dictionary, 2, 100)
        else:
            marker = cv2.aruco.drawMarker(dictionary, 2, 100)
        image = np.full((480, 640), 255, dtype=np.uint8)
        image[190:290, 270:370] = marker
        detections = Detector(.08, self.k, self.d, (0, 1, 2)).detect(image)
        self.assertEqual(set(detections), {2})
        self.assertGreater(detections[2][2, 3], 0.)

    def test_recorded_tag14_approach_frame_has_a_valid_pose(self):
        from tag_distance_mission.vision import Detector
        fixtures = Path(__file__).parent / 'fixtures'
        cal = json.loads((fixtures / 'tag14_approach_calibration.json').read_text())
        image = cv2.imdecode(np.frombuffer(
            (fixtures / 'tag14_approach_4cm.png').read_bytes(), np.uint8), cv2.IMREAD_GRAYSCALE)
        detector = Detector(cal['tag_size_m'], np.array(cal['camera_matrix']).reshape(3, 3),
                            np.array(cal['distortion_coefficients']), (cal['expected_id'],))
        detections = detector.detect(image)
        self.assertEqual(set(detections), {14})
        self.assertGreater(detections[14][2, 3], 0.)


if __name__ == '__main__':
    unittest.main()
