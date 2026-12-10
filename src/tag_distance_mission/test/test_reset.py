import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tag_distance_mission.control import Controller, Settings


class ResetTests(unittest.TestCase):
    def setUp(self):
        self.c = Controller(Settings(route=(0, 1), tag_samples=3, settle_sec=.2))
        self.t = 1.
        self.x = 0.

    def tick(self, speed=0., angular=0., tag=None, offset=0.):
        self.t += .1
        self.c.odometry(self.t, self.x, 0., 0., speed, angular)
        self.c.line(self.t, True)
        self.c.follow(self.t, .05, 0.)
        if tag is not None:
            self.c.pose(self.t, tag, offset, 0., 0.)
        return self.c.step(self.t)

    def settle(self):
        for _ in range(6):
            self.tick()

    def complete(self):
        self.c.start(self.t)
        self.settle()
        for _ in range(4):
            self.tick(tag=0)
        self.assertEqual(self.c.state, 'DRIVING')
        for _ in range(99):
            self.x += .005
            self.tick(speed=.05)
        self.settle()
        for _ in range(4):
            self.tick(tag=1, offset=-.005)
        self.assertEqual(self.c.state, 'DONE')

    def test_completed_task_resets_without_moving_and_runs_again(self):
        self.complete()
        cfg = self.c.config
        self.c.reset(self.t)
        self.assertEqual(self.c.status(), dict(state='IDLE', reason='', station=0,
                         expected_tag=0, target_m=0., progress_m=0., station_offset_m=None))
        self.assertIs(self.c.config, cfg)
        self.assertEqual(self.c.samples, [])
        self.assertIsNone(self.c.origin)
        self.assertIsNone(self.c.stopped_at)
        self.assertIsNone(self.c.odom)
        for _ in range(6):
            self.assertEqual(self.tick(tag=1), (0., 0.))
        # Manually returning to the start while IDLE must not auto-start.
        self.x = 0.
        self.tick()
        self.complete()

    def test_error_resets_only_after_vehicle_has_stopped(self):
        self.c.abort('operator stop')
        for _ in range(6):
            self.tick(speed=.03)
        with self.assertRaises(ValueError):
            self.c.reset(self.t)
        self.assertEqual(self.c.reason, 'operator stop')
        self.settle()
        self.c.reset(self.t)
        self.assertEqual(self.c.state, 'IDLE')
        self.assertEqual(self.c.reason, '')

    def test_active_states_cannot_be_reset_even_when_stationary(self):
        self.c.start(self.t)
        self.settle()
        self.assertEqual(self.c.state, 'WAIT_TAG')
        with self.assertRaisesRegex(ValueError, 'stop'):
            self.c.reset(self.t)
        for _ in range(4):
            self.tick(tag=0)
        self.assertEqual(self.c.state, 'DRIVING')
        with self.assertRaisesRegex(ValueError, 'stop'):
            self.c.reset(self.t)
        self.assertEqual(self.c.state, 'DRIVING')

    def test_missing_stale_or_future_odometry_blocks_reset(self):
        with self.assertRaises(ValueError):
            self.c.reset(self.t)
        self.settle()
        for now in (self.t + 1., self.t - .1, math.nan):
            with self.subTest(now=now), self.assertRaises(ValueError):
                self.c.reset(now)
        self.assertEqual(self.c.state, 'IDLE')

    def test_duplicates_do_not_prove_stationarity(self):
        for _ in range(12):
            self.c.odometry(self.t, 0, 0, 0, 0, 0)
        with self.assertRaises(ValueError):
            self.c.reset(self.t)

    def test_stationarity_must_be_continuous_after_an_odometry_gap(self):
        self.c.abort('stale odometry')
        self.settle()
        self.t += 2.
        self.c.odometry(self.t, 0, 0, 0, 0, 0)
        with self.assertRaises(ValueError):
            self.c.reset(self.t)
        self.settle()
        self.c.reset(self.t)
        self.assertEqual(self.c.state, 'IDLE')

    def test_invalid_odometry_invalidates_prior_stationarity(self):
        self.settle()
        self.c.odometry(self.t + .01, math.nan, 0, 0, 0, 0)
        with self.assertRaises(ValueError):
            self.c.reset(self.t + .02)

    def test_adapter_rejected_odometry_discards_previous_stationary_proof(self):
        self.settle()
        self.c.invalidate_odometry('invalid odometry pose')
        self.assertIsNone(self.c.odom)
        with self.assertRaises(ValueError):
            self.c.reset(self.t + .02)
        self.tick()
        with self.assertRaises(ValueError):
            self.c.reset(self.t)
        self.settle()
        self.c.reset(self.t)
        self.assertEqual(self.c.state, 'IDLE')

    def test_new_start_requires_new_tag_observations(self):
        self.complete()
        old_stamp = self.t
        self.c.reset(self.t)
        self.x = 0.
        self.settle()
        self.c.start(self.t)
        self.settle()
        for _ in range(5):
            self.c.pose(old_stamp, 0, 0, 0, 0)
            self.assertEqual(self.tick(tag=1), (0., 0.))
        self.assertEqual(self.c.state, 'WAIT_TAG')
        for _ in range(4):
            self.tick(tag=0)
        self.assertEqual(self.c.state, 'DRIVING')


if __name__ == '__main__':
    unittest.main()
