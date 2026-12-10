import math
import sys
import unittest
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


class ReflectorGeometryTests(unittest.TestCase):
    def setUp(self):
        self.camera = np.array([[0., -.5, .866025403784, .2], [-1., 0., 0., 0.],
                                [0., -.866025403784, -.5, .24], [0., 0., 0., 1.]])
        tag_base = np.eye(4)
        # Reflector at base x=-.19, next Tag is .50 m ahead of reflector.
        tag_base[:3, 3] = [.31, 0., 0.]
        self.reference = np.linalg.inv(self.camera) @ tag_base

    def test_next_tag_at_eleven_cm_ahead_of_camera_centers_reflector(self):
        from tag_distance_mission.reflector import reflector_offset
        error = reflector_offset(self.reference, self.reference, self.camera, (-.39, 0.), .5)
        np.testing.assert_allclose(error, [0., 0., 0.], atol=1e-9)

    def test_forward_error_uses_horizontal_ground_distance_not_camera_depth(self):
        from tag_distance_mission.reflector import reflector_offset
        delta = np.eye(4)
        delta[0, 3], delta[1, 3] = .02, -.01
        current = np.linalg.inv(self.camera) @ np.linalg.inv(delta) @ self.camera @ self.reference
        np.testing.assert_allclose(
            reflector_offset(self.reference, current, self.camera, (-.39, 0.), .5),
            [.02, -.01, 0.], atol=1e-9)

    def test_yaw_accounts_for_reflector_lever_arm(self):
        from tag_distance_mission.reflector import reflector_offset
        delta = np.array([[0., -1., 0., .02], [1., 0., 0., -.01],
                          [0., 0., 1., 0.], [0., 0., 0., 1.]])
        current = np.linalg.inv(self.camera) @ np.linalg.inv(delta) @ self.camera @ self.reference
        np.testing.assert_allclose(
            reflector_offset(self.reference, current, self.camera, (-.39, 0.), .5),
            [.21, -.20, math.pi/2], atol=1e-9)


class ReflectorLayoutTests(unittest.TestCase):
    def test_separate_target_ids_and_observation_ids(self):
        from tag_distance_mission.reflector import observed_tag, reference_stations
        route = tuple(range(16, -1, -1))
        self.assertEqual(observed_tag(route, 0, 'reflector_next_tag'), 15)
        self.assertEqual(observed_tag(route, 15, 'reflector_next_tag'), 0)
        self.assertIsNone(observed_tag(route, 16, 'reflector_next_tag'))
        self.assertEqual(reference_stations(route, 'reflector_next_tag'), route[:-1])
        self.assertEqual(observed_tag(route, 0, 'tag_station'), 16)

    def test_old_layout_cannot_be_used_as_reflector_references(self):
        from tag_distance_mission.reflector import validate_layout, layout_parameters
        layout = layout_parameters({'reference_mode': 'reflector_next_tag', 'segment_m': .5,
                                    'reflector_camera_x_m': -.39, 'reflector_camera_y_m': 0.})
        with self.assertRaises(ValueError):
            validate_layout({'stations': {}}, (16, 15, 14), layout)
        doc = dict(layout, stations={'16': {'observation_tag_id': 16}})
        with self.assertRaises(ValueError):
            validate_layout(doc, (16, 15, 14), layout)

    def test_teacher_saves_target_with_next_tag_metadata_and_skips_final_target(self):
        from tag_distance_mission.references import load_calibration, yaml
        from tag_distance_mission.reflector import layout_parameters, validate_layout
        from tag_distance_mission.teaching import ensure_reference_file, save_station_reference
        from tag_distance_mission.teach_cli import teach_interactively
        identity = np.eye(4).tolist()
        document = dict(calibration_verified=True, tag_size_m=.05, image_width=640,
                        image_height=480, camera_frame='camera', base_from_camera=identity,
                        camera_matrix=[400., 0., 320., 0., 400., 240., 0., 0., 1.],
                        distortion_coefficients=[0.]*5, stations={})
        layout = layout_parameters({'reference_mode': 'reflector_next_tag'})
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory)/'camera.yaml'
            path = Path(directory)/'reflector.yaml'
            source.write_text(yaml.safe_dump(document), encoding='utf-8')
            ensure_reference_file(path, source, layout)
            prompts, captured = [], []
            answers = iter(['', '', 'q'])

            def ask(prompt):
                prompts.append(prompt)
                return next(answers)

            def capture(path, target, sample_count, overwrite, *args, observation_tag_id=None):
                captured.append((target, observation_tag_id))
                save_station_reference(path, load_calibration(path), target, np.eye(4),
                                       sample_count, 20.+target, overwrite,
                                       observation_tag_id=observation_tag_id)
                return 0

            teach_interactively(path, (2, 1, 0), .5, input_fn=ask, output=lambda _: None,
                                runner=capture, layout=layout)
            self.assertEqual(captured, [(2, 1), (1, 0)])
            result = load_calibration(path)
            self.assertEqual(set(result['stations']), {'2', '1'})
            self.assertEqual(result['stations']['1']['observation_tag_id'], 0)
            validate_layout(result, (2, 1, 0), layout)
            self.assertIn('Tag 2', prompts[0])
            self.assertIn('Tag 1', prompts[0])
            self.assertIn('0.00 m', prompts[0])


class ReflectorControlTests(unittest.TestCase):
    def test_complete_route_uses_next_tag_and_final_stop_needs_no_tag(self):
        from tag_distance_mission.control import Controller, Settings
        c = Controller(Settings(reference_mode='reflector_next_tag', tag_samples=3, settle_sec=.2),
                       point_in_base=(-.19, 0.))
        now, x, command = 1., 0., 0.
        c.start(now)
        seen = set()
        for _ in range(12000):
            now += .05
            x += command * .05
            c.odometry(now, x, 0., 0., command, 0.)
            c.line(now, True)
            c.follow(now, .2, 0.)
            if c.state == 'WAIT_TAG':
                self.assertIsNotNone(c.observation_tag)
                seen.add((c.expected_tag, c.observation_tag))
                c.pose(now, c.expected_tag, x-c.station*.5, 0., 0.)
            command, _ = c.step(now)
            self.assertNotEqual(c.state, 'ERROR', c.reason)
            if c.state == 'DONE':
                break
        self.assertEqual(c.state, 'DONE')
        self.assertEqual(c.expected_tag, 0)
        self.assertEqual(seen, {(i, i-1) for i in range(16, 0, -1)})
        self.assertEqual(c.status()['arrival_verification'], 'odometry_only')
        self.assertIsNone(c.offset)
        self.assertAlmostEqual(x, 8., delta=.05)
        self.assertEqual(command, 0.)

    def test_missing_intermediate_vision_is_not_allowed_to_fall_back(self):
        from tag_distance_mission.control import Controller, Settings
        c = Controller(Settings(route=(2, 1, 0), reference_mode='reflector_next_tag',
                                tag_wait_sec=1., settle_sec=.2), point_in_base=(-.19, 0.))
        c.start(1.)
        for index in range(40):
            now = 1.05 + index*.05
            c.odometry(now, 0, 0, 0, 0, 0)
            c.line(now, True)
            c.follow(now, .2, 0.)
            self.assertEqual(c.step(now), (0., 0.))
        self.assertEqual(c.state, 'ERROR')

    def test_final_odometry_overshoot_fails_instead_of_claiming_completion(self):
        from tag_distance_mission.control import Controller, Settings
        c = Controller(Settings(route=(1, 0), reference_mode='reflector_next_tag',
                                tag_samples=3, settle_sec=.2), point_in_base=(-.19, 0.))
        now, x, command = 1., 0., 0.
        c.start(now)
        for _ in range(1000):
            now += .05
            speed = command
            if c.station == 1 and x < .60:
                speed = .1
            x += speed*.05
            c.odometry(now, x, 0., 0., speed, 0.)
            c.line(now, True)
            c.follow(now, .2, 0.)
            if c.state == 'WAIT_TAG':
                c.pose(now, 1, 0., 0., 0.)
            command, _ = c.step(now)
            if c.state in ('ERROR', 'DONE'):
                break
        self.assertEqual(c.state, 'ERROR')
        self.assertIn('final odometric position', c.reason)
        self.assertEqual(command, 0.)

    def test_wrong_observation_cannot_satisfy_stop_mapping_in_ros_adapter(self):
        # Mapping is explicit even when physical target0 and observed0 are
        # both present in a route: observed0 belongs to target1, never final0.
        from tag_distance_mission.control import Controller, Settings
        c = Controller(Settings(route=(2, 1, 0), reference_mode='reflector_next_tag'),
                       point_in_base=(-.19, 0.))
        self.assertEqual(c.expected_tag, 2)
        self.assertEqual(c.observation_tag, 1)

    def test_turning_at_final_stop_checks_reflector_not_base_position(self):
        from tag_distance_mission.control import Controller, Settings
        c = Controller(Settings(route=(1, 0), reference_mode='reflector_next_tag',
                                tag_samples=3, settle_sec=.2), point_in_base=(-.19, 0.))
        now = 1.
        c.start(now)
        for _ in range(20):
            now += .05
            c.odometry(now, 0, 0, 0, 0, 0)
            c.line(now, True)
            c.follow(now, .2, 0)
            if c.state == 'WAIT_TAG':
                c.pose(now, 1, 0, 0, 0)
            c.step(now)
            if c.state == 'DRIVING':
                break
        for step in range(1, 101):
            now += .05
            # Base stays within the former4cm lateral/10deg limits, but the
            # reflector's yaw lever arm takes it outside the corridor.
            c.odometry(now, .492*step/100, -.025*step/100,
                       math.radians(10)*step/100, .1, .03)
            c.line(now, True)
            c.follow(now, .2, 0)
            c.step(now)
            if c.state == 'ERROR':
                break
        for _ in range(10):
            now += .05
            c.odometry(now, .492, -.025, math.radians(10), 0, 0)
            c.line(now, True)
            c.follow(now, .2, 0)
            self.assertEqual(c.step(now), (0., 0.))
        self.assertEqual(c.state, 'ERROR')


if __name__ == '__main__':
    unittest.main()
