import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tag_distance_mission.control import Controller, Settings


class TaughtGeometryTests(unittest.TestCase):
    def setUp(self):
        self.camera = np.eye(4)
        self.camera[0, 3] = .20
        self.reference = np.eye(4)
        self.reference[0, 3], self.reference[2, 3] = .18, .30

    def offset(self, delta):
        from tag_distance_mission.reflector import reflector_taught_offset
        current = np.linalg.inv(self.camera) @ np.linalg.inv(delta) @ self.camera @ self.reference
        return reflector_taught_offset(self.reference, current, self.camera, (-.375, 0.))

    def test_exact_taught_pose_is_zero_despite_nominal_spacing_bias(self):
        from tag_distance_mission.reflector import reflector_offset
        geometric = reflector_offset(self.reference, self.reference, self.camera, (-.375, 0.), .5)
        self.assertAlmostEqual(geometric[0], -.055)
        np.testing.assert_allclose(self.offset(np.eye(4)), [0., 0., 0.], atol=1e-9)

    def test_forward_and_lateral_error_relative_to_recorded_pose(self):
        delta = np.eye(4)
        delta[0, 3], delta[1, 3] = -.04, .01
        np.testing.assert_allclose(self.offset(delta), [-.04, .01, 0.], atol=1e-9)

    def test_yaw_tracks_reflector_not_just_base_origin(self):
        delta = np.array([[0., -1., 0., .02], [1., 0., 0., -.01],
                          [0., 0., 1., 0.], [0., 0., 0., 1.]])
        np.testing.assert_allclose(self.offset(delta), [.195, -.185, math.pi/2], atol=1e-9)


class TaughtParkingTests(unittest.TestCase):
    def setUp(self):
        self.c = Controller(Settings(route=(2, 1, 0), reference_mode='reflector_next_tag',
                                     use_taught_parking=True, tag_samples=3, settle_sec=.2,
                                     station_tolerance_m=.06, max_lateral_m=.06),
                            point_in_base=(-.175, 0.))
        self.t, self.x, self.command = 1., 0., (0., 0.)

    def tick(self, vision=True, error=None, line=True, moving=True, follow_angular=0.,
             front_line_error=None, rear_line_error=None):
        self.t += .05
        speed = self.command[0] if moving else 0.
        self.x += speed*.05
        self.c.odometry(self.t, self.x, 0., 0., speed, 0.)
        self.c.line(self.t, line, 'front', error=front_line_error)
        self.c.line(self.t, line, 'rear', error=rear_line_error)
        self.c.follow(self.t, .2, follow_angular, 'front')
        self.c.follow(self.t, .2, follow_angular, 'rear')
        if vision and self.c.state == 'WAIT_TAG':
            self.c.pose(self.t, self.c.expected_tag,
                        self.x - self.c.station*.5 if error is None else error, 0., 0.)
        self.command = self.c.step(self.t)
        self.assertLessEqual(abs(self.command[0]), .2)
        return self.command

    def arrive_early(self):
        self.c.start(self.t)
        for _ in range(600):
            self.tick(vision=self.c.station == 0)
            if self.c.station == 1 and self.c.state == 'WAIT_TAG':
                break
        self.assertEqual(self.c.state, 'WAIT_TAG', self.c.reason)
        self.assertEqual(self.c.station, 1)
        self.assertLess(self.x, .43)

    def begin_reverse_trim(self):
        self.arrive_early()
        while self.x < .57:
            self.x += min(.02, .57 - self.x)
            self.tick(vision=False, moving=False)
        for _ in range(8):
            self.tick(follow_angular=.1)
            if self.c.state == 'DRIVING':
                break
        self.assertEqual(self.c.state, 'DRIVING', self.c.reason)
        self.assertTrue(self.c.trimming)
        self.assertEqual(self.c.trim_direction, -1)

    def test_shortfall_is_corrected_before_dwell_and_final_odometry(self):
        self.c.start(self.t)
        trim_count = 0
        last_attempt = 0
        last_verified_stop = None
        departure = None
        for _ in range(2200):
            self.tick()
            self.assertNotEqual(self.c.state, 'ERROR', self.c.reason)
            if self.c.station == 1:
                if self.c.trim_attempts > last_attempt:
                    trim_count += 1
                    last_attempt = self.c.trim_attempts
                if self.c.state == 'WAIT_TAG' and abs(self.x-.5) <= .02:
                    last_verified_stop = self.c.stopped_at
                if self.c.state == 'DRIVING' and not self.c.trimming:
                    departure = self.t
            if self.c.state == 'DONE':
                break
        self.assertEqual(self.c.state, 'DONE', self.c.status())
        self.assertGreater(trim_count, 0)
        self.assertIsNotNone(departure)
        self.assertGreaterEqual(departure-last_verified_stop, 5.)
        self.assertAlmostEqual(self.x, 1., delta=.03)
        self.assertEqual(self.c.status()['arrival_verification'], 'odometry_only')

    def test_missing_tag_at_early_stop_never_advances_blindly(self):
        self.arrive_early()
        position = self.x
        for _ in range(620):
            self.assertEqual(self.tick(vision=False), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')
        self.assertAlmostEqual(self.x, position)

    def test_early_approach_does_not_claim_the_new_station_is_verified(self):
        self.arrive_early()
        self.assertIsNone(self.c.status()['arrival_verification'])
        self.assertIsNone(self.c.status()['station_error'])

    def test_forward_overshoot_beyond_limit_stops_without_reversing(self):
        self.arrive_early()
        for _ in range(8):
            self.assertEqual(self.tick(error=.11), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')

    def test_forward_overshoot_is_corrected_with_slow_reverse_and_fresh_tag(self):
        self.begin_reverse_trim()

        command = self.tick(follow_angular=.1)
        self.assertAlmostEqual(command[0], -.04)
        # First reverse command is acceleration-limited to 0.3 rad/s².
        self.assertAlmostEqual(command[1], -.015)

        for _ in range(100):
            self.tick(vision=False)
            if self.c.state == 'WAIT_TAG' and self.c.trim_attempts == 1:
                break
        self.assertEqual(self.c.state, 'WAIT_TAG', self.c.reason)
        stopped_position = self.x
        for _ in range(5):
            self.assertEqual(self.tick(vision=False), (0., 0.))
        self.assertAlmostEqual(self.x, stopped_position)

        max_trim_attempts = self.c.trim_attempts
        for _ in range(2000):
            self.tick()
            if self.c.station == 1:
                max_trim_attempts = max(max_trim_attempts, self.c.trim_attempts)
            self.assertNotEqual(self.c.state, 'ERROR', self.c.reason)
            if self.c.state == 'DONE':
                break
        self.assertEqual(self.c.state, 'DONE', self.c.status())
        self.assertGreaterEqual(max_trim_attempts, 2)
        self.assertAlmostEqual(self.x, 1., delta=.03)

    def test_reverse_parking_trim_uses_confirmed_front_heading_assist(self):
        self.begin_reverse_trim()
        baseline = self.tick(follow_angular=.1, front_line_error=0.,
                             rear_line_error=21.)
        self.assertAlmostEqual(baseline[1], -.015)

        for _ in range(3):
            corrected = self.tick(follow_angular=.1, front_line_error=20.,
                                  rear_line_error=21.)
        # Parking trims remain rear-follower controlled. After three matching
        # front samples, the filtered front assist gently reduces that turn.
        self.assertAlmostEqual(corrected[1], -.01666666666666667)
        self.assertEqual(self.c.state, 'DRIVING')

    def test_repeated_bad_tag_offset_stops_at_total_reverse_limit(self):
        self.arrive_early()
        while self.x < .59:
            self.x += min(.02, .59 - self.x)
            self.tick(vision=False, moving=False)

        for _ in range(1000):
            self.tick(error=.09)
            if self.c.state == 'ERROR':
                break
        self.assertEqual(self.c.state, 'ERROR')
        self.assertIn('reverse correction limit', self.c.reason)
        self.assertLessEqual(self.c.reverse_trim_total_m, .10)
        self.assertLessEqual(self.c.trim_attempts, 10)

    def test_trim_without_odometric_progress_times_out(self):
        self.arrive_early()
        for _ in range(8):
            self.tick(error=-.08, moving=False)
            if self.c.state == 'DRIVING':
                break
        self.assertTrue(self.c.trimming)
        for _ in range(180):
            self.tick(vision=False, moving=False)
        self.assertEqual(self.c.state, 'ERROR')
        self.assertIn('trim', self.c.reason)
        self.assertEqual(self.command, (0., 0.))

    def test_smallest_trim_starts_at_configured_trim_speed(self):
        self.arrive_early()
        for _ in range(8):
            self.tick(error=-.021)
            if self.c.state == 'DRIVING':
                break
        self.assertTrue(self.c.trimming)
        self.assertAlmostEqual(self.tick(vision=False)[0], .04)

    def test_trim_lost_line_stops_immediately(self):
        self.arrive_early()
        for _ in range(8):
            self.tick(error=-.08)
            if self.c.state == 'DRIVING':
                break
        self.assertTrue(self.c.trimming)
        self.assertEqual(self.tick(line=False), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')

    def test_repeated_unchanged_tag_error_cannot_creep_indefinitely(self):
        self.arrive_early()
        for _ in range(1200):
            self.tick(error=-.08)
            if self.c.state == 'ERROR':
                break
        self.assertEqual(self.c.state, 'ERROR')
        self.assertIn('trim', self.c.reason)
        self.assertLessEqual(self.c.trim_attempts, 10)

    def test_actual_taught_station_can_differ_from_nominal_half_meter(self):
        self.c.start(self.t)
        departure_position = None
        for _ in range(2200):
            goal = 0. if self.c.station == 0 else .53
            self.tick(error=self.x-goal)
            self.assertNotEqual(self.c.state, 'ERROR', self.c.reason)
            if self.c.station == 1 and self.c.state == 'DRIVING' and not self.c.trimming:
                if departure_position is None:
                    departure_position = self.x
            if self.c.state == 'DONE':
                break
        self.assertEqual(self.c.state, 'DONE')
        self.assertAlmostEqual(departure_position, .53, delta=.02)
        self.assertAlmostEqual(self.x, 1.03, delta=.03)

    def test_unsupported_or_unbounded_taught_settings_are_rejected(self):
        base = dict(reference_mode='reflector_next_tag', use_taught_parking=True)
        for override in [dict(compensate_station_offset=False),
                         dict(intermediate_stop_m=.3), dict(taught_max_trim_steps=1.5),
                         dict(taught_trim_speed_mps=.3), dict(taught_approach_m=.4),
                         dict(taught_forward_tolerance_m=.001),
                         dict(taught_reverse_max_m=.005),
                         dict(taught_reverse_max_m=.16)]:
            with self.subTest(override=override), self.assertRaises(ValueError):
                Settings(**dict(base, **override))


if __name__ == '__main__':
    unittest.main()
