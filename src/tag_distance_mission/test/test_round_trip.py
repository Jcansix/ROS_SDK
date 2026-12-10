import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tag_distance_mission.control import Controller, ReverseHeadingAssist, Settings


class DirectReverseRoundTripTests(unittest.TestCase):
    def setUp(self):
        settings = Settings(
            route=(3, 2, 1, 0), round_trip=True, turnaround_tag=1,
            reference_mode='reflector_next_tag', use_taught_parking=True,
            segment_m=.5, taught_approach_m=.04, taught_trim_step_m=.04,
            taught_trim_speed_mps=.08, taught_reverse_max_m=.10,
            tag_samples=3, settle_sec=.1, dwell_sec=.15,
            station_tolerance_m=.06, max_lateral_m=.06,
            return_speed_mps=.2, return_end_slow_distance_m=.30)
        self.c = Controller(settings, point_in_base=(-.175, 0.))
        self.t = 1.
        self.x = .175
        self.y = 0.
        self.yaw = 0.
        self.command = (0., 0.)
        self.outbound_tags = []
        self.return_commands = []

    def tick(self, line=True, observe=True, follow_angular=0.,
             rear_line=True, rear_follow_angular=0.,
             front_error=None, rear_error=None, odom_angular=None):
        dt = .05
        self.t += dt
        vx, wz = self.command
        self.x += vx * math.cos(self.yaw) * dt
        self.y += vx * math.sin(self.yaw) * dt
        self.yaw = (self.yaw + wz * dt + math.pi) % (2 * math.pi) - math.pi
        self.c.odometry(self.t, self.x, self.y, self.yaw, abs(vx),
                        wz if odom_angular is None else odom_angular)
        if front_error is None:
            self.c.line(self.t, line, 'front')
        else:
            self.c.line(self.t, line, 'front', error=front_error)
        if rear_error is None:
            self.c.line(self.t, rear_line, 'rear')
        else:
            self.c.line(self.t, rear_line, 'rear', error=rear_error)
        self.c.follow(self.t, .2, follow_angular, 'front')
        self.c.follow(self.t, .2, rear_follow_angular, 'rear')
        if self.c.state in ('WAIT_TAG', 'RETURN_SEARCH') and observe:
            reflector_x = self.x - .175
            forward = reflector_x - self.c.station * .5
            self.c.pose(self.t, self.c.expected_tag, forward, 0., 0.)
            if (self.c.leg == 'OUTBOUND' and
                    (not self.outbound_tags or self.outbound_tags[-1] != self.c.expected_tag)):
                self.outbound_tags.append(self.c.expected_tag)
        self.command = self.c.step(self.t)
        if self.c.leg == 'RETURN':
            self.return_commands.append(self.command)
        return self.command

    def run_until(self, predicate, limit=3000, **tick_args):
        for _ in range(limit):
            self.tick(**tick_args)
            self.assertNotEqual(self.c.state, 'ERROR', self.c.status())
            if predicate():
                return
        self.fail(f"condition not reached; status={self.c.status()}")

    def test_turnaround_tag_ends_outbound_then_direct_reverse_returns_to_start(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'DONE')

        self.assertEqual(self.outbound_tags, [3, 2, 1])
        self.assertEqual(self.c.config.route[self.c.turnaround_index], 1)
        self.assertEqual(self.c.status()['leg'], 'DONE')
        self.assertTrue(any(v < 0. for v, _ in self.return_commands))
        self.assertAlmostEqual(self.x, .175, delta=.03)
        self.assertEqual(self.c.status()['arrival_verification'], 'return_home_taught_pose')

    def test_return_requires_electromagnetic_line(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING')
        self.tick(observe=False)
        self.assertLess(self.command[0], 0.)
        self.assertEqual(self.tick(observe=False, rear_line=False), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')
        self.assertEqual(self.c.reason, 'rear electromagnetic line lost')

    def test_field_offset_does_not_block_return_or_add_odometry_steering(self):
        # Field failure: -0.5747 m / -0.1416 rad against the initial heading.
        self.c.round_trip_start = (0., 0., 0.)  # Old controller only.
        self.c.outbound_distance = 7.5
        self.c.odometry(2., 7.5, -.5747, -.1416, 0., 0.)
        self.c.line(2., True, 'front')
        self.c.line(2., True, 'rear')
        self.c.follow(2., .2, .1, 'front')
        self.c.follow(2., .2, .1, 'rear')
        self.c._begin_return(2.)

        self.assertEqual(self.c.step(2.05), (-.2, .015))
        self.assertEqual(self.c.state, 'RETURN_DRIVING')
        self.assertAlmostEqual(self.c.return_target, 7.5)

    def test_turnaround_with_front_line_absent_does_not_start_return(self):
        self.c.outbound_distance = 1.
        self.c.odometry(self.t, self.x, self.y, self.yaw, 0., 0.)
        self.c.line(self.t, False, 'front')
        self.c.line(self.t, True, 'rear')
        self.c.follow(self.t, .2, 0., 'front')
        self.c._begin_return(self.t)
        self.assertEqual(self.c.state, 'ERROR')
        self.assertIn('front electromagnetic line absent', self.c.reason)

    def test_outbound_requires_front_sensor_even_when_rear_sees_line(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'DRIVING')

        self.assertEqual(self.tick(line=False, observe=False, rear_line=True), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')
        self.assertEqual(self.c.reason, 'electromagnetic line lost')

    def test_reverse_stops_when_front_sensor_loses_line(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING')

        command = self.tick(line=False, observe=False, rear_line=True)

        self.assertEqual(command, (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')

    def test_return_steering_and_speed_depend_only_on_front_follower(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING')
        self.y += .02
        self.yaw = .08
        self.assertEqual(self.tick(observe=False, follow_angular=.1,
                                   rear_follow_angular=-.4), (-.2, .015))

    def test_return_uses_verified_front_follower_direction(self):
        """The verified front steering sign must be preserved while reversing."""
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING')

        command = self.tick(observe=False, follow_angular=.1,
                            rear_follow_angular=.4)

        self.assertAlmostEqual(command[0], -.2, places=6)
        self.assertAlmostEqual(command[1], .015, places=6)
        self.assertEqual(self.c.state, 'RETURN_DRIVING')

    def test_return_front_primary_turn_is_scaled_for_reverse_stability(self):
        settings = Settings(
            route=(3, 2, 1, 0), round_trip=True, turnaround_tag=1,
            reference_mode='reflector_next_tag', use_taught_parking=True,
            segment_m=.5, taught_approach_m=.04, taught_trim_step_m=.04,
            taught_trim_speed_mps=.08, taught_reverse_max_m=.10,
            tag_samples=3, settle_sec=.1, dwell_sec=.15,
            station_tolerance_m=.06, max_lateral_m=.06,
            reverse_front_turn_scale=.5, reverse_angular_accel_radps2=10.)
        self.c = Controller(settings, point_in_base=(-.175, 0.))
        self.command = (0., 0.)
        self.x, self.y, self.yaw = .175, 0., 0.
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING')

        command = self.tick(observe=False, follow_angular=.1)

        self.assertAlmostEqual(command[1], .05, places=6)
        self.assertEqual(self.c.state, 'RETURN_DRIVING')

    def test_return_stops_when_front_line_is_lost_even_if_rear_is_present(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING')

        self.assertEqual(self.tick(line=False, observe=False, rear_line=True), (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')
        self.assertIn('front electromagnetic line', self.c.reason)

    def test_reverse_front_sensor_adds_filtered_heading_correction_after_confirmation(self):
        for front_error, expected_angular in ((10., -.00166666666666667),
                                              (-10., .00166666666666667)):
            with self.subTest(front_error=front_error):
                self.setUp()
                self.c.start(self.t)
                self.run_until(lambda: self.c.state == 'RETURN_DRIVING',
                               front_error=0., rear_error=21.)
                # The stationary return departure establishes the sensor
                # bias baseline. The rear module's raw zero point is about 21,
                # so a constant front/rear bias must not command a turn.
                self.assertEqual(
                    self.tick(observe=False, front_error=0., rear_error=21.),
                    (-.2, 0.))
                for _ in range(3):
                    command = self.tick(observe=False, front_error=front_error,
                                        rear_error=21.)
                self.assertAlmostEqual(command[1], expected_angular, places=6)
                self.assertEqual(self.c.state, 'RETURN_DRIVING')

    def test_reverse_front_loss_never_falls_back_to_rear_only_control(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING',
                       front_error=0., rear_error=21.)
        self.tick(observe=False, front_error=0., rear_error=21.)
        # Front loss stops reverse motion even if the rear module is valid.
        command = self.tick(observe=False, line=False, front_error=80.,
                            rear_error=21., rear_follow_angular=.1)
        self.assertEqual(command, (0., 0.))
        self.assertEqual(self.c.state, 'ERROR')

    def test_reverse_rear_assist_cannot_reverse_front_steering(self):
        """A one-frame rear-related reading must not override front steering."""
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING',
                       front_error=0., rear_error=21.)
        self.tick(observe=False, front_error=0., rear_error=21.,
                  follow_angular=.1)

        command = self.tick(observe=False, front_error=80., rear_error=21.,
                            follow_angular=.1)

        self.assertGreater(command[1], 0.)
        self.assertEqual(self.c.state, 'RETURN_DRIVING')

    def test_reverse_common_lateral_offset_is_corrected_without_heading_error(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING',
                       front_error=0., rear_error=21.)
        self.tick(observe=False, front_error=0., rear_error=21.)

        # Both modules see the same physical lateral shift. Because the rear
        # module is rotated 180 degrees, its raw error moves opposite the front.
        # This is a centerline translation and must command a turn even though
        # the heading estimate is zero.
        for _ in range(3):
            command = self.tick(observe=False, front_error=10., rear_error=11.)

        self.assertAlmostEqual(command[1], .00666666666666667, places=6)
        self.assertEqual(self.c.state, 'RETURN_DRIVING')

    def test_reverse_dual_sensor_assist_stays_gentle_at_low_speed(self):
        settings = Settings(
            route=(3, 2, 1, 0), round_trip=True, turnaround_tag=1,
            reference_mode='reflector_next_tag', use_taught_parking=True,
            segment_m=.5, taught_approach_m=.04, taught_trim_step_m=.04,
            taught_trim_speed_mps=.08, taught_reverse_max_m=.10,
            tag_samples=3, settle_sec=.1, dwell_sec=.15,
            station_tolerance_m=.06, max_lateral_m=.06,
            return_speed_mps=.1, return_end_slow_distance_m=.30)
        self.c = Controller(settings, point_in_base=(-.175, 0.))
        self.command = (0., 0.)
        self.x, self.y, self.yaw = .175, 0., 0.

        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING',
                       front_error=0., rear_error=21.)
        self.tick(observe=False, front_error=0., rear_error=21.)
        for _ in range(3):
            command = self.tick(observe=False, front_error=10., rear_error=21.)

        # A persistent dual-sensor correction is filtered; it is never
        # promoted to the chassis turn deadzone as a one-step correction.
        self.assertAlmostEqual(command[1], -.00166666666666667, places=6)
        self.assertEqual(self.c.state, 'RETURN_DRIVING')

    def test_reverse_yaw_rate_damping_opposes_active_rotation(self):
        def correction(yaw_rate):
            assist = ReverseHeadingAssist(
                center_gain=.002, heading_gain=.003,
                yaw_damping=.25, filter_sec=.1)
            assist.update((1., True, 0.), (1., True, 21.), 0., .05)
            return assist.update((1.05, True, 10.), (1.05, True, 21.),
                                 yaw_rate, .05)

        level = correction(0.)
        turning = correction(.1)

        # front=10 and rear=21 give +5 center and +5 heading units. The
        # physical-sign guidance is 0.002*5 - 0.003*5 = -0.005 rad/s.
        self.assertAlmostEqual(level, -.005, places=6)
        self.assertLess(turning, level)
        # The first 0.1 rad/s sample passes through the 0.1 s filter at
        # one third, adding -0.25 * 0.033333 = -0.008333 rad/s damping.
        self.assertAlmostEqual(turning, -.0133333333333333, places=6)

    def test_sustained_rear_assist_cannot_reverse_front_follower_turn(self):
        settings = Settings(
            route=(3, 2, 1, 0), round_trip=True, turnaround_tag=1,
            reference_mode='reflector_next_tag', use_taught_parking=True,
            segment_m=.5, taught_approach_m=.04, taught_trim_step_m=.04,
            taught_trim_speed_mps=.08, taught_reverse_max_m=.10,
            tag_samples=3, settle_sec=.1, dwell_sec=.15,
            station_tolerance_m=.06, max_lateral_m=.06,
            return_speed_mps=.2, return_end_slow_distance_m=.30,
            reverse_yaw_damping=.0001)
        self.c = Controller(settings, point_in_base=(-.175, 0.))
        self.command = (0., 0.)
        self.x, self.y, self.yaw = .175, 0., 0.

        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING',
                       front_error=0., rear_error=21., odom_angular=0.)
        self.tick(observe=False, front_error=0., rear_error=21.,
                  follow_angular=-.1, odom_angular=0.)

        # A -10-unit centerline offset requests +0.02 rad/s from the old P
        # controller. The chassis needs at least 0.04 rad/s to respond
        # consistently, but physical reverse steering requires a negative
        # command for this offset. The effective-turn floor must preserve
        # that sign while remaining subject to the 0.3 rad/s² turn ramp.
        for _ in range(3):
            command = self.tick(observe=False, front_error=-10.,
                                rear_error=31., follow_angular=-.1,
                                odom_angular=0.)

        self.assertLess(command[1], 0.)
        self.assertGreaterEqual(command[1], -.061)
        self.assertEqual(self.c.state, 'RETURN_DRIVING')

    def test_rear_assist_is_limited_relative_to_front_turn(self):
        settings = Settings(
            route=(3, 2, 1, 0), round_trip=True, turnaround_tag=1,
            reference_mode='reflector_next_tag', use_taught_parking=True,
            segment_m=.5, taught_approach_m=.04, taught_trim_step_m=.04,
            taught_trim_speed_mps=.08, taught_reverse_max_m=.10,
            tag_samples=3, settle_sec=.1, dwell_sec=.15,
            station_tolerance_m=.06, max_lateral_m=.06,
            reverse_heading_guidance_filter_sec=.01,
            reverse_heading_confirm_samples=1,
            reverse_heading_correction_limit_radps=.03)
        self.c = Controller(settings, point_in_base=(-.175, 0.))
        self.command = (0., 0.)
        self.x, self.y, self.yaw = .175, 0., 0.

        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING',
                       front_error=0., rear_error=21.)
        self.tick(observe=False, front_error=0., rear_error=21.,
                  follow_angular=.01)
        command = self.tick(observe=False, front_error=-100., rear_error=121.,
                            follow_angular=.01)

        # Even a saturated rear assist is limited to a fraction of the front
        # follower request: a positive 0.01 front turn plus a bounded assist.
        # rad/s (with a small opposing yaw-rate damping term).
        self.assertGreaterEqual(command[1], .003)
        self.assertLessEqual(command[1], .004)
        self.assertEqual(self.c.state, 'RETURN_DRIVING')

    def test_return_accumulates_local_distance_through_turns_without_corridor(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING')
        # Forty continuous 1 cm reverse increments along a circular path.
        for _ in range(40):
            self.t += .05
            middle_yaw = self.yaw + .01
            self.x -= .01 * math.cos(middle_yaw)
            self.y -= .01 * math.sin(middle_yaw)
            self.yaw += .02
            self.c.odometry(self.t, self.x, self.y, self.yaw, .2, .4)
            self.c.line(self.t, True, 'front')
            self.c.line(self.t, True, 'rear')
            self.c.follow(self.t, .2, 0., 'front')
            self.c.follow(self.t, .2, -.4, 'rear')
            self.c.step(self.t)
            self.assertEqual(self.c.state, 'RETURN_DRIVING', self.c.reason)
        self.assertAlmostEqual(self.c.progress, .4, places=6)

    def test_return_rotation_and_duplicate_ticks_do_not_count_as_travel(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING')
        for _ in range(20):
            self.t += .05
            self.yaw += .02
            self.c.odometry(self.t, self.x, self.y, self.yaw, 0., .4)
            self.c.line(self.t, True, 'front')
            self.c.line(self.t, True, 'rear')
            self.c.follow(self.t, .2, 0., 'front')
            self.c.follow(self.t, .2, 0., 'rear')
            self.c.step(self.t)
            self.c.step(self.t)
        self.assertEqual(self.c.state, 'RETURN_DRIVING', self.c.reason)
        self.assertAlmostEqual(self.c.progress, 0., places=8)

    def test_missing_rear_data_cannot_fall_back_to_front(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING')
        self.c.rear_line_sample = None
        self.assertEqual(self.c.step(self.t), (0., 0.))
        self.assertIn('rear line', self.c.reason)

    def test_stale_rear_line_stops_even_with_fresh_front_follower(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING')
        self.c.rear_line_sample = (self.t - 1., True, 0.)
        self.assertEqual(self.c.step(self.t), (0., 0.))
        self.assertIn('rear line', self.c.reason)

    def test_return_slow_search_then_stationary_visual_confirmation(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_DRIVING')
        self.run_until(lambda: self.c.return_target - self.c.progress < .15, observe=False)
        self.assertLess(abs(self.command[0]), .11)
        self.assertEqual(self.c.state, 'RETURN_SEARCH')
        self.assertEqual(self.c.observation_tag, 2)
        self.run_until(lambda: self.c.state == 'WAIT_TAG')
        self.assertEqual(self.command, (0., 0.))
        self.assertEqual(self.c.expected_tag, 3)
        self.assertEqual(self.c.leg, 'RETURN_HOME')
        for _ in range(10):
            self.assertEqual(self.tick(observe=False), (0., 0.))
        self.assertEqual(self.c.completed_round_trips, 0)
        self.run_until(lambda: self.c.state == 'DONE')
        self.assertEqual(self.c.completed_round_trips, 1)

    def test_home_search_without_marker_stops_at_distance_bound(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_SEARCH')
        for _ in range(600):
            self.tick(observe=False)
            if self.c.state == 'ERROR':
                break
            self.assertLessEqual(abs(self.command[0]), .04)
        self.assertEqual(self.c.reason, 'home visual search distance limit reached')
        self.assertEqual(self.command, (0., 0.))
        self.assertEqual(self.c.completed_round_trips, 0)

    def test_home_search_lost_marker_stops_for_stationary_reacquisition(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'RETURN_SEARCH')
        self.tick()
        self.assertTrue(self.c.home_tag_seen)
        self.run_until(lambda: self.c.state == 'WAIT_TAG', observe=False)
        self.assertEqual(self.command, (0., 0.))
        self.assertEqual(self.c.completed_round_trips, 0)

    def test_return_distance_is_net_outbound_travel_including_reverse_trims(self):
        self.c.start(self.t)
        self.run_until(lambda: self.c.state == 'DRIVING')
        before = self.c.outbound_distance
        for delta in (.01, .01, -.01):
            self.t += .05
            self.x += delta
            self.c.odometry(self.t, self.x, self.y, self.yaw, .2, 0.)
        self.assertAlmostEqual(self.c.outbound_distance - before, .01, places=8)

    def test_old_single_pass_mode_is_unchanged(self):
        ordinary = Controller(Settings(route=(2, 1, 0)))
        self.assertFalse(ordinary.config.round_trip)
        self.assertEqual(ordinary.leg, 'OUTBOUND')


if __name__ == '__main__':
    unittest.main()
