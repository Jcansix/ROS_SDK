import sys
import unittest
from pathlib import Path
import tempfile

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tag_distance_mission.control import Controller, Settings


class RouteEightMeterTests(unittest.TestCase):
    def test_route_loaded_for_vision_matches_mission(self):
        from tag_distance_mission.route import load_route
        self.assertEqual(load_route(Path(__file__).parents[1] / 'config/mission.yaml'),
                         tuple(range(16, -1, -1)))

    def test_custom_configuration_updates_detection_route_too(self):
        from tag_distance_mission.route import load_route
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'params.yaml'
            path.write_text(yaml.safe_dump({'tag_distance_mission': {
                'ros__parameters': {'route': [4, 7, 16]}}}), encoding='utf-8')
            self.assertEqual(load_route(path), (4, 7, 16))

    def test_route_validation_rejects_duplicate_or_noninteger_ids(self):
        from tag_distance_mission.route import validate_route
        for route in ([0, 0], [0], [0, True], [0, 1.5], [0, 587], '0,1'):
            with self.subTest(route=route), self.assertRaises(ValueError):
                validate_route(route)

    def test_configured_route_stops_at_tag1_and_returns_to_tag16(self):
        params = yaml.safe_load((Path(__file__).parents[1] / 'config/mission.yaml')
                                .read_text(encoding='utf-8'))['tag_distance_mission']['ros__parameters']
        params['route'] = tuple(params['route'])
        c = Controller(Settings(**params), point_in_base=(-.19, 0.))
        self.assertEqual(c.config.route, tuple(range(16, -1, -1)))
        self.assertTrue(c.config.round_trip)
        self.assertEqual(c.config.route[c.turnaround_index], 1)
        self.assertEqual(c.turnaround_index, 15)
        self.assertEqual(c.config.route[-1], 0)  # Tag 0 is observed at Tag 1, not visited.
        self.assertEqual(c.config.segment_m, .5)
        self.assertEqual(c.config.intermediate_stop_m, 0.)
        self.assertEqual(c.config.dwell_sec, 5.)
        self.assertEqual(c.config.return_speed_mps, .2)
        self.assertEqual(c.config.return_end_slow_distance_m, .3)

    def test_tags_above_nine_and_terminal_id_are_detectable(self):
        import cv2
        import numpy as np
        from tag_distance_mission.vision import Detector
        from tag_distance_mission.route import load_route
        route = load_route(Path(__file__).parents[1] / 'config/mission.yaml')
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        k = np.array([[400., 0., 320.], [0., 400., 240.], [0., 0., 1.]])
        detector = Detector(.05, k, np.zeros(5), route)
        for tag in route:
            image = np.full((480, 640), 255, np.uint8)
            if hasattr(cv2.aruco, 'generateImageMarker'):
                marker = cv2.aruco.generateImageMarker(dictionary, tag, 100)
            else:
                marker = cv2.aruco.drawMarker(dictionary, tag, 100)
            image[190:290, 270:370] = marker
            self.assertEqual(set(detector.detect(image)), {tag}, f'Tag {tag}')

    def test_missing_middle_tag_stops_route_instead_of_skipping_station(self):
        c = Controller(Settings(tag_samples=3, settle_sec=.2, tag_wait_sec=6.))
        now, x, command = 1., 0., 0.
        c.start(now)
        visited = set()
        for _ in range(10000):
            now += .05
            x += command*.05
            c.odometry(now, x, 0., 0., command, 0.)
            c.line(now, True)
            c.follow(now, .2, 0.)
            if c.state == 'WAIT_TAG':
                visited.add(c.expected_tag)
                if c.expected_tag != 8:
                    c.pose(now, c.expected_tag, x-c.station*.5, 0., 0.)
            command, _ = c.step(now)
            if c.state == 'ERROR':
                break
        self.assertEqual(c.state, 'ERROR')
        self.assertEqual(c.expected_tag, 8)
        self.assertIn('Tag 8', c.reason)
        self.assertEqual(visited, set(range(8, 17)))
        self.assertEqual(command, 0.)

    def test_complete_route_requires_reference_for_every_tag(self):
        import numpy as np
        from tag_distance_mission.references import validate_calibration
        document = dict(calibration_verified=True, tag_size_m=.05, image_width=640,
                        image_height=480, camera_frame='camera', base_from_camera=np.eye(4).tolist(),
                        camera_matrix=[400., 0., 320., 0., 400., 240., 0., 0., 1.],
                        distortion_coefficients=[0.] * 5,
                        stations={str(i): {'camera_from_tag': np.eye(4).tolist()} for i in range(17)})
        validate_calibration(document, tuple(range(17)))
        del document['stations']['16']
        with self.assertRaisesRegex(ValueError, '16'):
            validate_calibration(document, tuple(range(17)))

    def test_odometry_gap_at_tag_stop_cannot_bypass_five_second_dwell(self):
        c = Controller(Settings(route=(0, 1, 2), tag_samples=3, settle_sec=.2))
        now, x, command = 1., 0., 0.
        c.start(now)
        for _ in range(1000):
            now += .05
            x += command*.05
            c.odometry(now, x, 0, 0, command, 0)
            c.line(now, True)
            c.follow(now, .2, 0)
            if c.state == 'WAIT_TAG':
                c.pose(now, c.expected_tag, x-c.expected_tag*.5, 0, 0)
            command, _ = c.step(now)
            self.assertNotEqual(c.state, 'ERROR', c.reason)
            if c.state == 'WAIT_TAG' and c.station == 1 and now-c.stopped_at >= 4.75:
                break
        self.assertEqual(c.state, 'WAIT_TAG')
        self.assertEqual(c.station, 1)
        now += .4
        c.odometry(now, x, 0, 0, 0, 0)
        c.line(now, True)
        c.follow(now, .2, 0)
        self.assertEqual(c.step(now), (0., 0.))
        self.assertEqual(c.state, 'ERROR')


if __name__ == '__main__':
    unittest.main()
