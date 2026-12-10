import copy
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def fixture():
    return dict(calibration_verified=True, tag_size_m=.08, image_width=640,
                image_height=480, camera_matrix=[300., 0, 320, 0, 300, 240, 0, 0, 1],
                distortion_coefficients=[0.] * 5, camera_frame='camera',
                base_from_camera=np.eye(4).tolist(), stations={
                    str(i): dict(camera_from_tag=np.eye(4).tolist()) for i in range(3)})


class ReferenceTests(unittest.TestCase):
    def test_unverified_calibration_blocks_operation(self):
        from tag_distance_mission.references import validate_calibration
        data = fixture()
        data['calibration_verified'] = False
        with self.assertRaises(ValueError):
            validate_calibration(data)

    def test_reads_station_file_from_disk(self):
        import yaml
        from tag_distance_mission.references import load_calibration, station_matrix
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'stations.yaml'
            path.write_text(yaml.safe_dump(fixture()), encoding='utf-8')
            data = load_calibration(path, route=(0, 1, 2))
            np.testing.assert_allclose(station_matrix(data, 2), np.eye(4))

    def test_missing_station_blocks_mission_but_not_teaching(self):
        from tag_distance_mission.references import validate_calibration
        data = fixture()
        del data['stations']['2']
        validate_calibration(data)
        with self.assertRaises(ValueError):
            validate_calibration(data, route=(0, 1, 2))

    def test_rejects_bad_calibration(self):
        from tag_distance_mission.references import validate_calibration
        for key, value in [('tag_size_m', 0.), ('image_width', 0),
                           ('camera_matrix', [0.] * 9),
                           ('distortion_coefficients', [float('nan')] * 5)]:
            with self.subTest(key=key):
                data = fixture()
                data[key] = value
                with self.assertRaises(ValueError):
                    validate_calibration(data)

    def test_teaching_window_requires_unique_stationary_samples(self):
        from tag_distance_mission.references import PoseWindow
        window = PoseWindow(count=3)
        matrix = np.eye(4)
        self.assertIsNone(window.add(1., matrix))
        self.assertIsNone(window.add(1., matrix))
        self.assertIsNone(window.add(1.1, matrix))
        self.assertIsNotNone(window.add(1.2, matrix))
        window.reset()
        self.assertIsNone(window.add(2., matrix))

    def test_teaching_gap_discards_old_samples(self):
        from tag_distance_mission.references import PoseWindow
        window = PoseWindow(count=3)
        matrix = np.eye(4)
        window.add(1., matrix)
        window.add(1.1, matrix)
        self.assertIsNone(window.add(5., matrix))


if __name__ == '__main__':
    unittest.main()
