import copy
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tag_distance_mission.references import load_calibration, yaml


def calibration():
    return dict(calibration_verified=True, tag_size_m=.05, image_width=640,
                image_height=480, camera_frame='camera', base_from_camera=np.eye(4).tolist(),
                camera_matrix=[400., 0., 320., 0., 400., 240., 0., 0., 1.],
                distortion_coefficients=[0.] * 5, stations={})


class TeachingTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / 'stations.yaml'
        self.path.write_text(yaml.safe_dump(calibration()), encoding='utf-8')

    def save(self, tag=0, overwrite=False, original=None):
        from tag_distance_mission.teaching import save_station_reference
        return save_station_reference(self.path, original or load_calibration(self.path),
                                      tag, np.eye(4), 30, 12., overwrite=overwrite)

    def test_initialize_copies_calibration_but_never_old_stations(self):
        from tag_distance_mission.teaching import ensure_reference_file
        self.save()
        original = self.path.read_bytes()
        target = self.path.parent / 'new-route.yaml'
        ensure_reference_file(target, self.path)
        self.assertEqual(load_calibration(target)['stations'], {})
        self.assertEqual(load_calibration(target)['camera_matrix'], calibration()['camera_matrix'])
        self.assertEqual(self.path.read_bytes(), original)

    def test_resume_preserves_all_existing_stations(self):
        from tag_distance_mission.teaching import ensure_reference_file, station_progress
        self.save(0)
        self.save(2)
        original = self.path.read_bytes()
        ensure_reference_file(self.path, None)
        self.assertEqual(station_progress(self.path, (0, 1, 2)), ([0, 2], [1]))
        self.assertEqual(self.path.read_bytes(), original)

    def test_unverified_source_cannot_create_a_reference_file(self):
        from tag_distance_mission.teaching import ensure_reference_file
        doc = calibration()
        doc['calibration_verified'] = False
        self.path.write_text(yaml.safe_dump(doc), encoding='utf-8')
        target = self.path.parent / 'new.yaml'
        with self.assertRaises(ValueError):
            ensure_reference_file(target, self.path)
        self.assertFalse(target.exists())

    def test_save_keeps_other_stations_and_backs_up_previous_file(self):
        self.save(0)
        before = self.path.read_bytes()
        result = self.save(1)
        self.assertEqual(set(load_calibration(self.path)['stations']), {'0', '1'})
        self.assertEqual(Path(result).read_bytes(), before)

    def test_overwrite_is_explicit_and_concurrent_station_change_is_rejected(self):
        self.save(0)
        before = self.path.read_bytes()
        with self.assertRaises(ValueError):
            self.save(0)
        self.assertEqual(self.path.read_bytes(), before)
        initial = load_calibration(self.path)
        changed = copy.deepcopy(initial)
        changed['stations']['0']['recorded_stamp'] = 99.
        self.path.write_text(yaml.safe_dump(changed), encoding='utf-8')
        with self.assertRaises(ValueError):
            self.save(0, overwrite=True, original=initial)
        self.assertEqual(load_calibration(self.path)['stations']['0']['recorded_stamp'], 99.)

    def test_calibration_changes_abort_without_overwriting(self):
        initial = load_calibration(self.path)
        changed = copy.deepcopy(initial)
        changed['tag_size_m'] = .08
        self.path.write_text(yaml.safe_dump(changed), encoding='utf-8')
        with self.assertRaises(ValueError):
            self.save(original=initial)
        self.assertEqual(load_calibration(self.path)['tag_size_m'], .08)

    def test_save_rejects_invalid_pose_and_existing_writer(self):
        from tag_distance_mission.teaching import save_station_reference
        with self.assertRaises(ValueError):
            save_station_reference(self.path, calibration(), 0, np.zeros((4, 4)), 30, 12.)
        lock = self.path.with_name(self.path.name + '.save.lock')
        lock.write_text('another writer', encoding='utf-8')
        with self.assertRaises(FileExistsError):
            self.save()
        self.assertEqual(load_calibration(self.path)['stations'], {})
        self.assertTrue(lock.exists())

    def test_wizard_resumes_collects_only_missing_ids_and_keeps_each_save(self):
        from tag_distance_mission.teach_cli import teach_interactively
        self.save(0)
        answers = iter(['', '', 'q'])
        captured = []

        def capture(path, tag, sample_count, overwrite, timeout, odom_topic, line_topic):
            captured.append(tag)
            self.save(tag, overwrite=overwrite)
            return 0

        teach_interactively(self.path, (0, 1, 2), .5, input_fn=lambda _: next(answers),
                            output=lambda _: None, runner=capture)
        self.assertEqual(captured, [1, 2])
        self.assertEqual(set(load_calibration(self.path)['stations']), {'0', '1', '2'})

    def test_wizard_failure_or_quit_does_not_advance(self):
        from tag_distance_mission.teach_cli import teach_interactively
        answers = iter(['', '', 'q'])
        attempted = []

        def fail(path, tag, *args):
            attempted.append(tag)
            return 1

        teach_interactively(self.path, (0, 1), .5, input_fn=lambda _: next(answers),
                            output=lambda _: None, runner=fail)
        self.assertEqual(attempted, [0, 0])
        self.assertEqual(load_calibration(self.path)['stations'], {})

    def test_redo_selects_station_but_waits_for_enter_before_overwriting(self):
        from tag_distance_mission.teach_cli import teach_interactively
        self.save(0)
        before = self.path.read_bytes()
        answers = iter(['r 0', 'q'])
        teach_interactively(self.path, (0, 1), .5, input_fn=lambda _: next(answers),
                            output=lambda _: None,
                            runner=lambda *args: self.fail('must not capture before Enter'))
        self.assertEqual(self.path.read_bytes(), before)

    def test_cancelled_redo_does_not_count_another_station_save_as_success(self):
        from tag_distance_mission.teach_cli import teach_interactively
        self.save(0)
        initial = load_calibration(self.path)['stations']['0']
        answers = iter(['r 0', '', '', 'q'])
        attempted = []

        def interrupted(path, tag, *args):
            attempted.append(tag)
            if len(attempted) == 1:
                self.save(1)
            return 130

        teach_interactively(self.path, (0, 1, 2), .5, input_fn=lambda _: next(answers),
                            output=lambda _: None, runner=interrupted)
        self.assertEqual(attempted, [0, 0])
        self.assertEqual(load_calibration(self.path)['stations']['0'], initial)

    def test_empty_stations_mapping_can_be_written(self):
        document = calibration()
        document['stations'] = None
        self.path.write_text(yaml.safe_dump(document), encoding='utf-8')
        self.save(0)
        self.assertIn('0', load_calibration(self.path)['stations'])

    def test_teacher_and_mission_share_global_and_absolute_node_parameters(self):
        from tag_distance_mission.route import load_mission_parameters, load_route
        for node in ('tag_distance_mission', '/tag_distance_mission'):
            with self.subTest(node=node):
                path = self.path.parent / 'mission.yaml'
                path.write_text(yaml.safe_dump({
                    '/**': {'ros__parameters': {'segment_m': 1.}},
                    node: {'ros__parameters': {'route': [0, 1, 2]}}}), encoding='utf-8')
                self.assertEqual(load_mission_parameters(path)['segment_m'], 1.)
                self.assertEqual(load_route(path), (0, 1, 2))

    def test_descending_route_teaches_tag16_first_at_zero_distance(self):
        from tag_distance_mission.teach_cli import teach_interactively
        prompts, captured = [], []
        answers = iter(['', '', 'q'])

        def answer(prompt):
            prompts.append(prompt)
            return next(answers)

        def capture(path, tag, sample_count, overwrite, *args):
            captured.append(tag)
            self.save(tag, overwrite=overwrite)
            return 0

        teach_interactively(self.path, tuple(range(16, -1, -1)), .5,
                            input_fn=answer, output=lambda _: None, runner=capture)
        self.assertEqual(captured, [16, 15])
        self.assertIn('Tag 16', prompts[0])
        self.assertIn('0.00 m', prompts[0])
        self.assertIn('Tag 15', prompts[1])
        self.assertIn('0.50 m', prompts[1])


if __name__ == '__main__':
    unittest.main()
