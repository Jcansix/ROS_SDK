import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tag_distance_mission.control import Controller, Settings


class MidpointTests(unittest.TestCase):
    def setUp(self):
        self.c = Controller(Settings(route=(0, 1), segment_m=1.,
                            intermediate_stop_m=.5, intermediate_dwell_sec=5.,
                            cruise_mps=.2, tag_samples=3, settle_sec=.2))
        self.t = 1.
        self.x = 0.

    def tick(self, speed=0., line=True, tag=None, offset=0.):
        self.t += .05
        self.c.odometry(self.t, self.x, 0., 0., speed, 0.)
        self.c.line(self.t, line)
        self.c.follow(self.t, .2, 0.)
        if tag is not None:
            self.c.pose(self.t, tag, offset, 0., 0.)
        return self.c.step(self.t)

    def start(self, offset=0.):
        self.c.start(self.t)
        for _ in range(10):
            self.tick()
        for _ in range(4):
            self.tick(tag=0, offset=offset)
        self.assertEqual(self.c.state, 'DRIVING')

    def reach(self, position):
        while self.x < position - 1e-9:
            self.x = min(position, self.x + .005)
            self.tick(speed=.1)

    def dwell(self):
        for _ in range(10):
            self.tick()
        self.assertEqual(self.c.state, 'MID_DWELL')

    def resume(self):
        until = self.c.stopped_at + 5.1
        while self.t < until:
            self.tick()
        self.assertEqual(self.c.state, 'DRIVING')

    def test_midpoint_waits_five_seconds_after_standstill_without_any_tag(self):
        self.start()
        self.reach(.495)
        self.assertEqual(self.c.state, 'MID_SETTLING')
        for _ in range(10):
            self.assertEqual(self.tick(speed=.01), (0., 0.))
        self.assertEqual(self.c.state, 'MID_SETTLING')
        self.dwell()
        stopped = self.c.stopped_at
        while self.t < stopped + 4.9:
            self.assertEqual(self.tick(), (0., 0.))
        self.assertEqual(self.c.state, 'MID_DWELL')
        self.resume()
        self.assertGreater(self.tick()[0], 0.)

    def test_origin_correction_applies_to_both_cumulative_targets(self):
        self.start(offset=.02)
        origin = self.c.origin
        self.assertAlmostEqual(self.c.target, .48)
        self.reach(.475)
        # Brake coast is counted from the same odometry origin.
        self.x += .005
        self.tick(speed=.01)
        self.dwell()
        self.resume()
        self.assertEqual(self.c.origin, origin)
        self.assertAlmostEqual(self.c.target, .98)
        self.assertAlmostEqual(self.c.progress, .48)
        self.assertAlmostEqual(self.c.target - self.c.progress, .50)

    def test_terminal_station_still_requires_fresh_tag_one(self):
        self.start()
        self.reach(.495)
        self.dwell()
        self.resume()
        self.reach(.995)
        for _ in range(10):
            self.tick()
        self.assertEqual(self.c.state, 'WAIT_TAG')
        self.assertEqual(self.c.expected_tag, 1)
        for _ in range(4):
            self.assertEqual(self.tick(), (0., 0.))
        for _ in range(4):
            self.tick(tag=1, offset=-.005)
        self.assertEqual(self.c.state, 'DONE')
        self.assertEqual(self.tick(), (0., 0.))

    def test_tag_one_seen_midway_does_not_bypass_midpoint_dwell(self):
        self.start()
        self.reach(.495)
        self.dwell()
        for _ in range(20):
            self.assertEqual(self.tick(tag=1), (0., 0.))
        self.assertEqual(self.c.state, 'MID_DWELL')
        self.assertEqual(self.c.station, 0)

    def test_motion_during_dwell_restarts_settling_and_preserves_origin(self):
        self.start()
        self.reach(.495)
        self.dwell()
        first_stop = self.c.stopped_at
        origin = self.c.origin
        self.c.odometry(self.t + .01, self.x, 0, 0, .02, 0)
        self.c.odometry(self.t + .02, self.x, 0, 0, 0, 0)
        self.assertEqual(self.tick(), (0., 0.))
        self.assertEqual(self.c.state, 'MID_SETTLING')
        self.assertEqual(self.c.origin, origin)
        self.assertAlmostEqual(self.c.target, .5)
        self.dwell()
        self.assertGreater(self.c.stopped_at, first_stop)
        while self.t + .05 < self.c.stopped_at + 5.:
            self.assertEqual(self.tick(), (0., 0.))
        self.resume()
        self.assertEqual(self.c.origin, origin)
        self.assertAlmostEqual(self.c.target, 1.)

    def test_stale_odometry_or_lost_line_prevents_resume(self):
        self.start()
        self.reach(.495)
        self.dwell()
        self.assertEqual(self.c.step(self.t + 1.), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')
        self.setUp()
        self.start()
        self.reach(.495)
        self.dwell()
        until = self.c.stopped_at + 5.1
        while self.t < until:
            self.assertEqual(self.tick(line=False), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')

    def test_reset_during_midpoint_wait_requires_stop_first(self):
        self.start()
        self.reach(.495)
        self.dwell()
        with self.assertRaises(ValueError):
            self.c.reset(self.t)
        self.c.abort('operator stop')
        self.c.reset(self.t)
        self.assertEqual(self.c.state, 'IDLE')
        self.x = 0.
        self.start()
        self.assertAlmostEqual(self.c.target, .5)

    def test_odometry_gap_cannot_bypass_continuous_midpoint_dwell(self):
        self.start()
        self.reach(.495)
        self.dwell()
        while self.t < self.c.stopped_at + 4.7:
            self.tick()
        self.t += .4
        self.c.odometry(self.t, self.x, 0, 0, 0, 0)
        self.c.line(self.t, True)
        self.c.follow(self.t, .2, 0)
        self.assertEqual(self.c.step(self.t), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')

    def test_midpoint_coast_beyond_tolerance_cannot_resume(self):
        self.start()
        self.reach(.495)
        self.reach(.60)
        for _ in range(10):
            self.assertEqual(self.tick(), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')
        # The error latches on the first out-of-tolerance sample, so progress
        # freezes there rather than following later uncontrolled coasting.
        self.assertGreater(self.c.progress, .54)
        self.assertLess(self.c.progress, .56)

    def test_lateral_drift_during_midpoint_settling_faults(self):
        self.start()
        self.reach(.495)
        for index in range(1, 7):
            self.t += .1
            self.c.odometry(self.t, self.x, index * .01, 0, 0, 0)
            self.c.line(self.t, True)
            self.c.follow(self.t, .2, 0)
            self.assertEqual(self.c.step(self.t), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')


class MidpointSettingsTests(unittest.TestCase):
    def test_invalid_midpoint_cannot_create_zero_or_negative_motion(self):
        for midpoint in (-.1, math.nan, .1, .999, 1., 1.2):
            with self.subTest(midpoint=midpoint), self.assertRaises(ValueError):
                Settings(segment_m=1., intermediate_stop_m=midpoint)

    def test_disabled_midpoint_preserves_old_route_behavior(self):
        cfg = Settings(intermediate_stop_m=0.)
        self.assertEqual(cfg.segment_m, .5)


if __name__ == '__main__':
    unittest.main()
