from dataclasses import replace
import unittest
import test_round_trip
from tag_distance_mission.control import Controller


class ExternalCaptureTests(unittest.TestCase):
    def setUp(self):
        self.sim = test_round_trip.DirectReverseRoundTripTests()
        self.sim.setUp()
        self.sim.c = Controller(replace(self.sim.c.config, external_capture=True,
                                        capture_start_tag=3), (-.175, 0.))
        self.c = self.sim.c
        self.c.start(self.sim.t)

    def test_all_stations_hold_until_matching_ack_and_end_without_return(self):
        for tag in (3, 2, 1):
            self.sim.run_until(lambda: self.c.state == 'CAPTURE_WAIT')
            self.assertEqual(self.c.expected_tag, tag)
            x = self.sim.x
            # Capture longer than default wait and tag timeout; no tag needed while held.
            for _ in range(700):
                self.assertEqual(self.sim.tick(observe=False), (0., 0.))
                self.assertEqual(self.c.state, 'CAPTURE_WAIT')
            self.assertEqual(self.sim.x, x)
            with self.assertRaises(ValueError):
                self.c.acknowledge_capture('old-token')
            token = self.c.capture_token
            self.c.acknowledge_capture(token)
            self.sim.tick(observe=False)
            with self.assertRaises(ValueError):
                self.c.acknowledge_capture(token)
        self.assertEqual(self.c.state, 'DONE')
        self.assertEqual(self.c.captured_tags, [3, 2, 1])
        self.assertFalse(self.sim.return_commands)

    def test_movement_during_capture_aborts(self):
        self.sim.run_until(lambda: self.c.state == 'CAPTURE_WAIT')
        self.sim.x += .035
        self.sim.tick(observe=False)
        self.assertEqual(self.c.state, 'ERROR')
        self.assertIn('displacement=0.035m', self.c.reason)

    def test_small_odometry_drift_and_transient_stillness_noise_do_not_abort_capture(self):
        self.sim.run_until(lambda: self.c.state == 'CAPTURE_WAIT')
        origin = self.c.capture_origin
        self.sim.x += .012
        self.c.still_since = None
        self.sim.tick(observe=False)
        self.assertEqual(self.c.state, 'CAPTURE_WAIT')
        self.c.still_since = self.sim.t-.2
        self.c.capture_origin = origin
        self.sim.tick(observe=False)
        self.assertEqual(self.c.state, 'CAPTURE_WAIT')

    def test_heading_motion_beyond_tolerance_aborts_with_diagnostic(self):
        self.sim.run_until(lambda: self.c.state == 'CAPTURE_WAIT')
        self.sim.yaw = self.c.capture_origin[2]+.09
        self.sim.tick(observe=False)
        self.assertEqual(self.c.state, 'ERROR')
        self.assertIn('yaw=5.2deg', self.c.reason)

    def test_missing_odometry_during_capture_stops(self):
        self.sim.run_until(lambda: self.c.state == 'CAPTURE_WAIT')
        self.c.odom = None
        self.assertEqual(self.c.step(self.sim.t), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')

    def test_reset_changes_capture_session(self):
        self.sim.run_until(lambda: self.c.state == 'CAPTURE_WAIT')
        token = self.c.capture_token
        self.c.abort('operator stop')
        for _ in range(10):
            self.sim.tick(observe=False)
        self.c.reset(self.sim.t)
        self.assertFalse(token.startswith(self.c.capture_run_id))

    def test_full_16_to_1_route_captures_every_station(self):
        self.sim.c = Controller(replace(self.c.config, route=tuple(range(16, -1, -1)),
                                         capture_start_tag=16), (-.175, 0.))
        self.c = self.sim.c
        self.c.start(self.sim.t)
        for tag in range(16, 0, -1):
            self.sim.run_until(lambda: self.c.state == 'CAPTURE_WAIT')
            self.assertEqual(self.c.expected_tag, tag)
            self.c.acknowledge_capture(self.c.capture_token)
            self.sim.tick(observe=False)
        self.assertEqual(self.c.state, 'DONE')
        self.assertEqual(self.c.captured_tags, list(range(16, 0, -1)))

    def test_one_missing_tag_advances_exactly_one_odometry_segment(self):
        self.sim.run_until(lambda: self.c.state == 'WAIT_TAG')
        for _ in range(round(self.c.config.tag_wait_sec / .05) + 2):
            self.sim.tick(observe=False)
            if self.c.state == 'DRIVING':
                break
        self.assertEqual(self.c.state, 'DRIVING')
        self.assertEqual(self.c.missed_tags, [3])
        self.assertEqual(self.c.consecutive_tag_misses, 1)
        self.assertEqual(self.c.target, .5)
        self.sim.run_until(lambda: self.c.state == 'CAPTURE_WAIT')
        self.assertEqual(self.c.expected_tag, 2)
        self.assertEqual(self.c.missed_tags, [3])
        self.assertEqual(self.c.consecutive_tag_misses, 0)

    def test_two_consecutive_missing_tags_stop_the_mission(self):
        for _ in range(round(self.c.config.tag_wait_sec / .05) + 2):
            self.sim.tick(observe=False)
            if self.c.state in ('DRIVING', 'ERROR'):
                break
        for _ in range(300):
            self.sim.tick(observe=False)
            if self.c.state == 'WAIT_TAG':
                break
        self.assertEqual(self.c.state, 'WAIT_TAG')
        self.assertEqual(self.c.expected_tag, 2)
        for _ in range(round(self.c.config.tag_wait_sec / .05) + 2):
            self.sim.tick(observe=False)
            if self.c.state == 'ERROR':
                break
        self.assertEqual(self.c.state, 'ERROR')
        self.assertEqual(self.c.missed_tags, [3, 2])
        self.assertIn('two consecutive station Tags', self.c.reason)


if __name__ == '__main__':
    unittest.main()
