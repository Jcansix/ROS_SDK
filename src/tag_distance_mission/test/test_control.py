import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


class ControlTests(unittest.TestCase):
    def setUp(self):
        from tag_distance_mission.control import Controller, Settings
        self.c = Controller(Settings(route=(0, 1, 2), cruise_mps=.05, dwell_sec=3.,
                                     tag_samples=3, settle_sec=.2))
        self.t = 1.
        self.x = 0.

    def tick(self, dt=.1, speed=0., line=True, angular=0.):
        self.t += dt
        self.c.odometry(self.t, self.x, 0., 0., speed, 0.)
        self.c.line(self.t, line)
        self.c.follow(self.t, .05, angular)
        return self.c.step(self.t)

    def ready(self, offset=0.):
        self.c.start(self.t)
        for _ in range(5):
            self.tick()
        self.assertEqual(self.c.state, 'WAIT_TAG')
        for _ in range(3):
            self.tick()
            self.c.pose(self.t, 0, offset, 0., 0.)
        self.tick()
        self.assertEqual(self.c.state, 'DRIVING')

    def stop_at(self, x):
        while self.x < x - .001:
            self.x = min(x, self.x + .005)
            self.tick(speed=.05)
        self.tick()
        for _ in range(6):
            self.tick()
        self.assertEqual(self.c.state, 'WAIT_TAG')

    def test_forward_origin_error_shortens_target(self):
        self.ready(.02)
        self.assertAlmostEqual(self.c.target, .48)
        self.assertGreater(self.tick()[0], 0)

    def test_negative_origin_error_lengthens_target(self):
        self.ready(-.03)
        self.assertAlmostEqual(self.c.target, .53)

    def test_two_segments_dwell_and_final_stop(self):
        self.ready()
        self.stop_at(.495)
        arrival = self.c.stopped_at
        for _ in range(5):
            self.c.pose(self.t, 1, -.005, 0., 0.)
            self.assertEqual(self.tick()[0], 0.)
        while self.t < arrival + 3.1:
            self.c.pose(self.t, 1, -.005, 0., 0.)
            self.tick()
        self.assertEqual(self.c.state, 'DRIVING')
        self.assertAlmostEqual(self.c.target, .505)
        self.stop_at(.995)
        for _ in range(4):
            self.c.pose(self.t, 2, -.005, 0., 0.)
            self.tick()
        self.assertEqual(self.c.state, 'DONE')
        self.assertEqual(self.tick(), (0., 0.))

    def test_wrong_tag_or_duplicate_observation_cannot_start(self):
        self.c.start(self.t)
        for _ in range(5):
            self.tick()
        for _ in range(8):
            self.c.pose(self.t, 1, 0., 0., 0.)
        self.assertEqual(self.tick(), (0., 0.))
        stamp = self.t
        for _ in range(8):
            self.c.pose(stamp, 0, 0., 0., 0.)
        self.assertEqual(self.tick(), (0., 0.))
        self.assertEqual(self.c.state, 'WAIT_TAG')

    def test_motion_and_duplicate_odometry_cannot_satisfy_standstill(self):
        self.c.start(self.t)
        for _ in range(12):
            self.tick(speed=.02)
        self.assertEqual(self.c.state, 'SETTLING')
        stamp = self.t
        self.c.odometry(stamp, 0, 0, 0, 0, 0)
        for i in range(10):
            self.c.odometry(stamp, 0, 0, 0, 0, 0)
        self.assertEqual(self.c.state, 'SETTLING')

    def test_slows_down_and_scales_steering_together(self):
        self.ready()
        for _ in range(86):
            self.x += .005
            v, w = self.tick(speed=.05, angular=.1)
        self.assertGreater(v, 0)
        self.assertLess(v, .05)
        self.assertAlmostEqual(w / v, 2.)

    def test_lost_line_fault_is_latched(self):
        self.ready()
        self.assertEqual(self.tick(line=False), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')
        self.assertEqual(self.tick(), (0., 0.))

    def test_stale_odometry_stops_immediately(self):
        self.ready()
        self.assertEqual(self.c.step(self.t + 1.), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')

    def test_odometry_reset_or_jump_faults(self):
        self.ready()
        self.x = 1.
        self.assertEqual(self.tick(), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')

    def test_arrival_outside_five_cm_does_not_continue(self):
        self.ready()
        self.stop_at(.495)
        for _ in range(4):
            self.c.pose(self.t, 1, .06, 0., 0.)
            self.tick()
        self.assertEqual(self.c.state, 'ERROR')

    def test_old_tag_from_before_stopping_is_not_accepted(self):
        self.c.start(self.t)
        old = self.t
        for _ in range(8):
            self.tick()
            self.c.pose(old, 0, 0, 0, 0)
        self.assertEqual(self.c.state, 'WAIT_TAG')

    def test_nonfinite_sensor_input_cannot_produce_motion(self):
        self.ready()
        self.c.odometry(self.t + .01, float('nan'), 0, 0, 0, 0)
        self.assertEqual(self.c.step(self.t + .01), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')

    def test_missing_final_tag_does_not_report_done(self):
        self.ready()
        self.stop_at(.495)
        for _ in range(310):
            self.tick()
        self.assertEqual(self.c.state, 'ERROR')

    def test_stale_line_and_follower_each_stop_motion(self):
        for missing in ('line', 'follower'):
            with self.subTest(missing=missing):
                self.setUp()
                self.ready()
                self.t += .4
                self.c.odometry(self.t, self.x, 0, 0, .05, 0)
                if missing == 'line':
                    self.c.follow(self.t, .05, 0)
                else:
                    self.c.line(self.t, True)
                self.assertEqual(self.c.step(self.t), (0., 0.))
                self.assertEqual(self.c.state, 'ERROR')

    def test_old_pose_window_cannot_release_after_dwell(self):
        self.ready()
        self.stop_at(.495)
        for _ in range(3):
            self.c.pose(self.t, 1, -.005, 0., 0.)
            self.tick()
        for _ in range(40):
            self.assertEqual(self.tick(), (0., 0.))
        self.assertEqual(self.c.state, 'WAIT_TAG')

    def test_brief_motion_requires_new_standstill_and_fresh_tag_window(self):
        self.c.start(self.t)
        for _ in range(5):
            self.tick()
        for _ in range(3):
            self.c.pose(self.t, 0, 0, 0, 0)
            self.t += .01
        self.c.odometry(self.t, .001, 0, 0, .1, 0)
        self.c.odometry(self.t + .01, .002, 0, 0, 0, 0)
        self.c.line(self.t + .01, True)
        self.c.follow(self.t + .01, .05, 0)
        self.assertEqual(self.c.step(self.t + .02), (0., 0.))
        self.assertEqual(self.c.state, 'SETTLING')
        self.assertEqual(self.c.samples, [])
        for _ in range(5):
            self.assertEqual(self.tick(), (0., 0.))
        self.assertEqual(self.c.state, 'WAIT_TAG')
        for _ in range(3):
            self.c.pose(self.t, 0, 0, 0, 0)
            self.tick()
        self.assertEqual(self.c.state, 'DRIVING')

    def test_station_motion_restarts_entire_dwell_before_departing(self):
        self.ready()
        self.stop_at(.495)
        first_stop = self.c.stopped_at
        while self.t < first_stop + self.c.config.dwell_sec - .3:
            self.c.pose(self.t, 1, -.005, 0, 0)
            self.assertEqual(self.tick(), (0., 0.))
        self.assertEqual(self.tick(speed=.01), (0., 0.))
        self.assertEqual(self.c.state, 'SETTLING')
        for _ in range(5):
            self.assertEqual(self.tick(), (0., 0.))
        self.assertEqual(self.c.state, 'WAIT_TAG')
        self.assertGreater(self.c.stopped_at, first_stop)
        while self.t + .1 < self.c.stopped_at + self.c.config.dwell_sec:
            self.c.pose(self.t, 1, -.005, 0, 0)
            self.assertEqual(self.tick(), (0., 0.))
        for _ in range(3):
            self.c.pose(self.t, 1, -.005, 0, 0)
            self.tick()
        self.assertEqual(self.c.state, 'DRIVING')

    def test_persistent_motion_after_station_wait_still_times_out(self):
        self.c.start(self.t)
        for _ in range(5):
            self.tick()
        self.assertEqual(self.c.state, 'WAIT_TAG')
        self.assertEqual(self.tick(speed=.01), (0., 0.))
        self.assertEqual(self.c.state, 'SETTLING')
        for _ in range(55):
            self.assertEqual(self.tick(speed=.01), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')
        self.assertEqual(self.c.reason, 'vehicle did not stop')

    def test_angular_spike_after_station_wait_requires_resettling(self):
        self.c.start(self.t)
        for _ in range(5):
            self.tick()
        self.t += .05
        self.c.odometry(self.t, 0, 0, 0, 0, .03)
        self.c.line(self.t, True)
        self.c.follow(self.t, .05, 0)
        self.assertEqual(self.c.step(self.t), (0., 0.))
        self.assertEqual(self.c.state, 'SETTLING')

    def test_lateral_error_checks_total_parking_error(self):
        self.ready()
        self.stop_at(.495)
        for _ in range(4):
            self.c.pose(self.t, 1, .045, .03, 0.)
            self.tick()
        self.assertEqual(self.c.state, 'ERROR')

    def test_odometry_rotation_does_not_count_as_forward_travel(self):
        self.ready()
        self.t += .1
        self.c.odometry(self.t, 0, 0, .1, 0, .1)
        self.c.line(self.t, True)
        self.c.follow(self.t, .05, 0)
        self.c.step(self.t)
        self.assertAlmostEqual(self.c.progress, 0.)

    def test_small_speed_scale_error_and_coasting_with_visual_reset(self):
        from tag_distance_mission.control import Controller, Settings
        controller = Controller(Settings(route=(0, 1, 2), cruise_mps=.05, dwell_sec=3.,
                                         tag_samples=3, settle_sec=.2))
        now, x, speed = 10., 0., 0.
        command = 0.
        controller.start(now)
        arrivals = {}
        for _ in range(2000):
            now += .05
            speed += max(-.01, min(.01, command-speed))
            x += speed * .05
            controller.odometry(now, x * 1.02, 0, 0, speed, 0)
            controller.line(now, True)
            controller.follow(now, .05, 0)
            controller.pose(now, controller.expected_tag,
                            x - controller.station * .5, 0, 0)
            command, _ = controller.step(now)
            self.assertNotEqual(controller.state, 'ERROR', controller.reason)
            if controller.state == 'WAIT_TAG' and controller.station:
                arrivals[controller.station] = x
            if controller.state == 'DONE':
                break
        self.assertEqual(controller.state, 'DONE')
        self.assertLess(abs(arrivals[1] - .5), .05)
        self.assertLess(abs(x - 1.), .05)
        self.assertEqual(command, 0.)


if __name__ == '__main__':
    unittest.main()
