"""File-based safety tests for the optional capture/advance teaching wizard."""
from pathlib import Path
from contextlib import redirect_stderr
import io
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tag_distance_mission.references import load_calibration, yaml
from tag_distance_mission.teaching import get_station, save_station_reference


class AutoTeachingTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / 'references.yaml'
        self.layout = dict(reference_mode='reflector_next_tag', station_spacing_m=.5,
                           reflector_camera_xy_m=[-.375, 0.])
        document = dict(calibration_verified=True, tag_size_m=.05, image_width=640,
                        image_height=480, camera_frame='camera', base_from_camera=np.eye(4).tolist(),
                        camera_matrix=[400., 0., 320., 0., 400., 240., 0., 0., 1.],
                        distortion_coefficients=[0.] * 5, stations={}, **self.layout)
        self.path.write_text(yaml.safe_dump(document), encoding='utf-8')
        self.events, self.prompts, self.messages = [], [], []
        self.stamp = 10.

    def save(self, tag, observation=None, overwrite=False):
        self.stamp += 1.
        save_station_reference(self.path, load_calibration(self.path), tag, np.eye(4),
                               30, self.stamp, overwrite=overwrite,
                               observation_tag_id=tag-1 if observation is None else observation)

    def capture(self, path, tag, sample_count, overwrite, timeout, odom_topic,
                line_topic, observation_tag_id=None):
        self.events.append(('capture', tag, observation_tag_id, overwrite))
        self.save(tag, observation_tag_id, overwrite)
        return 0

    def move(self, path, current, following, spacing, params_file, timeout,
             station_tolerance=.06, odom_topic='/odom', line_topic='/em_line'):
        self.assertIsNotNone(get_station(load_calibration(path), current))
        self.events.append(('move', current, following, spacing))
        return 0

    def pause(self, seconds):
        self.assertEqual(seconds, 2.)
        self.events.append(('grace', seconds))

    def wizard(self, answers, route=(16, 15, 14), from_tag=16, **kwargs):
        from tag_distance_mission.teach_auto import teach_auto_interactively
        answers = iter(answers)

        def answer(prompt):
            self.prompts.append(prompt)
            item = next(answers, 'q')
            if isinstance(item, BaseException):
                raise item
            return item

        options = dict(input_fn=answer, output=self.messages.append, runner=self.capture,
                       mover=self.move, sleep_fn=self.pause, layout=self.layout,
                       params_file=self.path.parent/'mission.yaml')
        options.update(kwargs)
        return teach_auto_interactively(self.path, route, .5, from_tag, **options)

    def test_save_precedes_grace_and_exactly_one_step_then_waits_for_enter(self):
        self.wizard(['', 'q'])
        self.assertEqual(self.events, [('capture', 16, 15, False), ('grace', 2.),
                                       ('move', 16, 15, .5)])
        self.assertIn('Tag 15', self.prompts[-1])
        self.assertEqual(set(load_calibration(self.path)['stations']), {'16'})

    def test_saved_start_never_moves_on_startup_enter_or_progress(self):
        self.save(16)
        before = self.path.read_bytes()
        self.wizard(['', 'p', 'q'])
        self.assertEqual(self.events, [])
        self.assertEqual(self.path.read_bytes(), before)

    def test_explicit_next_keeps_saved_start_and_does_not_skip_saved_following(self):
        self.save(16)
        self.save(15)
        before = load_calibration(self.path)['stations']
        self.wizard(['n', '', 'q'], route=(16, 15, 14, 13))
        self.assertEqual(self.events, [('move', 16, 15, .5)])
        self.assertEqual(load_calibration(self.path)['stations'], before)
        self.assertIn('Tag 15', self.prompts[-1])

    def test_next_cannot_move_from_an_unsaved_station(self):
        self.wizard(['n', 'q'])
        self.assertEqual(self.events, [])

    def test_current_redo_waits_for_enter_and_updates_only_current(self):
        self.save(16)
        before = self.path.read_bytes()
        self.wizard(['r 16', 'q'])
        self.assertEqual(self.events, [])
        self.assertEqual(self.path.read_bytes(), before)
        self.wizard(['r 16', '', 'q'])
        self.assertEqual(self.events, [('capture', 16, 15, True), ('grace', 2.),
                                       ('move', 16, 15, .5)])

    def test_redo_other_tag_cannot_change_presumed_physical_position(self):
        self.wizard(['r 15', '', 'q'])
        self.assertEqual(self.events[0], ('capture', 16, 15, False))

    def test_failed_unchanged_and_cancelled_capture_never_move(self):
        for result in (0, 1, 130):
            with self.subTest(result=result):
                self.events.clear()
                self.wizard(['', 'q'], runner=lambda *args, **kwargs: result)
                self.assertEqual(self.events, [])

    def test_capture_cancelled_after_atomic_save_never_moves(self):
        def cancelled(*args, **kwargs):
            self.capture(*args, **kwargs)
            return 130

        self.wizard(['', '', 'q'], runner=cancelled)
        self.assertEqual(self.events, [('capture', 16, 15, False)])
        self.assertIsNotNone(get_station(load_calibration(self.path), 16))

    def test_capture_failure_after_save_never_moves(self):
        def failed(*args, **kwargs):
            self.capture(*args, **kwargs)
            return 1

        self.wizard(['', 'q'], runner=failed)
        self.assertEqual(self.events, [('capture', 16, 15, False)])

    def test_success_status_without_changed_redo_does_not_authorize_motion(self):
        self.save(16)
        before = self.path.read_bytes()
        self.wizard(['r 16', '', 'q'], runner=lambda *args, **kwargs: 0)
        self.assertEqual(self.events, [])
        self.assertEqual(self.path.read_bytes(), before)

    def test_interrupt_after_save_or_during_grace_never_moves(self):
        def interrupted_capture(*args, **kwargs):
            self.capture(*args, **kwargs)
            raise KeyboardInterrupt

        self.wizard([''], runner=interrupted_capture)
        self.assertEqual(self.events, [('capture', 16, 15, False)])
        self.events.clear()

        def interrupted_grace(seconds):
            raise KeyboardInterrupt

        self.wizard(['r 16', ''], sleep_fn=interrupted_grace)
        self.assertEqual(self.events, [('capture', 16, 15, True)])

    def test_failed_step_requires_manual_arrival_then_separate_enter(self):
        def failed_move(*args, **kwargs):
            self.move(*args, **kwargs)
            return 2

        self.wizard(['', '', 'n', 'r 16', 'r 15', 'c', '', 'q'],
                    route=(16, 15, 14, 13), mover=failed_move)
        moves = [event for event in self.events if event[0] == 'move']
        captures = [event for event in self.events if event[0] == 'capture']
        self.assertEqual(moves, [('move', 16, 15, .5), ('move', 15, 14, .5)])
        self.assertEqual(captures, [('capture', 16, 15, False), ('capture', 15, 14, False)])

    def test_quit_from_failed_step_never_retries(self):
        self.wizard(['', '', 'n', 'q'], mover=lambda *args, **kwargs: 130)
        self.assertEqual(self.events, [('capture', 16, 15, False), ('grace', 2.)])
        self.assertTrue(any('Tag 15' in prompt for prompt in self.prompts))

    def test_motion_process_start_failure_enters_manual_recovery(self):
        def failed_move(*args, **kwargs):
            raise OSError('cannot start subprocess')

        self.wizard(['', 'n', '', 'c', 'q'], mover=failed_move)
        self.assertEqual(self.events, [('capture', 16, 15, False), ('grace', 2.)])
        self.assertIn('Tag 15', self.prompts[-1])

    def test_descending_route_finishes_after_one_to_zero_without_zero_capture(self):
        self.wizard(['', ''], route=(2, 1, 0), from_tag=2)
        self.assertEqual(self.events, [('capture', 2, 1, False), ('grace', 2.),
                                       ('move', 2, 1, .5), ('capture', 1, 0, False),
                                       ('grace', 2.), ('move', 1, 0, .5)])
        self.assertEqual(set(load_calibration(self.path)['stations']), {'2', '1'})

    def test_failed_final_step_requires_manual_terminal_arrival(self):
        self.wizard(['', '', 'n', 'c'], route=(1, 0), from_tag=1,
                    mover=lambda *args, **kwargs: 2)
        self.assertEqual(self.events, [('capture', 1, 0, False), ('grace', 2.)])
        self.assertEqual(set(load_calibration(self.path)['stations']), {'1'})

    def test_explicit_resume_does_not_capture_or_overwrite_earlier_tags(self):
        self.save(16)
        self.wizard(['', 'q'], route=(16, 15, 14, 13), from_tag=15)
        self.assertEqual(self.events[0], ('capture', 15, 14, False))
        self.assertEqual(set(load_calibration(self.path)['stations']), {'16', '15'})

    def test_eof_and_interrupt_at_prompt_preserve_file_without_motion(self):
        before = self.path.read_bytes()
        for exception in (EOFError(), KeyboardInterrupt()):
            self.wizard([exception])
        self.assertEqual(self.events, [])
        self.assertEqual(self.path.read_bytes(), before)

    def test_invalid_start_and_nonpositive_timeout_fail_before_capture_or_motion(self):
        for options in ({'from_tag': 99}, {'step_timeout': 0.}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                self.wizard([''], **options)
        self.assertEqual(self.events, [])

    def test_auto_mode_requires_reflector_layout_before_any_capture(self):
        before = self.path.read_bytes()
        for layout in (None, dict(reference_mode='tag_station')):
            with self.subTest(layout=layout):
                with self.assertRaisesRegex(ValueError, 'reflector_next_tag'):
                    self.wizard([''], layout=layout)
                self.assertEqual(self.events, [])
                self.assertEqual(self.path.read_bytes(), before)

    def test_motion_timeout_includes_configured_wait_travel_and_stop_grace(self):
        from tag_distance_mission.teach_auto import teaching_step_timeout
        self.assertEqual(teaching_step_timeout({'tag_wait_sec': 20.,
                         'travel_timeout_sec': 50., 'dwell_sec': 5., 'settle_sec': .5}), 105.5)
        for value in (-1., float('inf'), float('nan')):
            with self.subTest(value=value), self.assertRaises(ValueError):
                teaching_step_timeout({'travel_timeout_sec': value})

    def test_single_step_command_uses_scoped_topics_and_disables_compensation(self):
        from tag_distance_mission.teach_auto import run_teaching_step
        calls = []

        def process(command, timeout):
            calls.append((command, timeout))
            return 7

        with patch('tag_distance_mission.teach_cli.run_capture_process', process):
            result = run_teaching_step(self.path, 16, 15, .5,
                                       self.path.parent/'mission.yaml', 120., .06,
                                       odom_topic='/teaching/odom', line_topic='/teaching/line')
        self.assertEqual(result, 7)
        command, timeout = calls[0]
        self.assertEqual(timeout, 120.)
        self.assertEqual(command[:3], [sys.executable, '-c',
                                      'from tag_distance_mission.teach_step_node import main; main()'])
        self.assertIn('route:=[16,15]', command)
        self.assertIn('compensate_station_offset:=false', command)
        self.assertIn('intermediate_stop_m:=0.0', command)
        self.assertIn('max_start_error_m:=0.06', command)
        self.assertIn('/distance/follow_cmd:=/distance/teaching_follow_cmd', command)
        self.assertIn('odom_topic:=/teaching/odom', command)
        self.assertIn('/em_line:=/teaching/line', command)
        self.assertIn(str(self.path), ' '.join(command))

    def test_custom_sensor_topics_are_passed_to_each_step(self):
        topics = []

        def move(*args, **kwargs):
            topics.append((kwargs['odom_topic'], kwargs['line_topic']))
            return self.move(*args, **kwargs)

        self.wizard(['', 'q'], mover=move, odom_topic='/teaching/odom',
                    line_topic='/teaching/line')
        self.assertEqual(topics, [('/teaching/odom', '/teaching/line')])

    def test_custom_capture_tolerance_is_explicitly_passed_to_recorder(self):
        from tag_distance_mission.teach_cli import run_capture
        commands = []

        def process(command, timeout):
            commands.append(command)
            return 0

        with patch('tag_distance_mission.teach_cli.run_capture_process', process):
            run_capture(self.path, 16, 30, False, 120., '/odom', '/em_line',
                        observation_tag_id=15, station_tolerance=.09)
        self.assertIn('station_tolerance_m:=0.09', commands[0])

    def test_default_capture_runner_receives_the_selected_mission_tolerance(self):
        from tag_distance_mission import teach_cli
        tolerances = []

        def capture(*args, station_tolerance=None, **kwargs):
            tolerances.append(station_tolerance)
            return self.capture(*args, **kwargs)

        with patch.object(teach_cli, 'run_capture', capture):
            self.wizard(['', 'q'], runner=None, station_tolerance=.09)
        self.assertEqual(tolerances, [.09])

    def test_cli_requires_explicit_from_tag_and_keeps_manual_default(self):
        from tag_distance_mission import teach_cli
        params = self.path.parent/'mission.yaml'
        params.write_text(yaml.safe_dump({'tag_distance_mission': {'ros__parameters': {
            'route': [16, 15, 14], 'segment_m': .5, 'reference_mode': 'reflector_next_tag',
            'reflector_camera_x_m': -.375, 'reflector_camera_y_m': 0.,
            'tag_wait_sec': 20., 'travel_timeout_sec': 50., 'station_tolerance_m': .06}}}),
            encoding='utf-8')
        base = ['--references-file', str(self.path), '--params-file', str(params)]
        with patch.object(teach_cli, 'teach_interactively') as manual:
            teach_cli.main(base)
            self.assertEqual(manual.call_count, 1)
        with redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                teach_cli.main(base + ['--auto-step'])
            with self.assertRaises(SystemExit):
                teach_cli.main(base + ['--from-tag', '16'])
        with patch('tag_distance_mission.teach_auto.teach_auto_interactively') as automatic:
            teach_cli.main(base + ['--auto-step', '--from-tag', '16'])
            self.assertEqual(automatic.call_count, 1)
            self.assertEqual(automatic.call_args.args[3], 16)
            self.assertGreaterEqual(automatic.call_args.kwargs['step_timeout'], 90.)
            self.assertEqual(automatic.call_args.kwargs['station_tolerance'], .06)


if __name__ == '__main__':
    unittest.main()
