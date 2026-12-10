import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tag_distance_mission.control import Controller, Settings


class TeachStepTests(unittest.TestCase):
    def start_step(self, compensate):
        c = Controller(Settings(route=(16, 15), reference_mode='reflector_next_tag',
                                compensate_station_offset=compensate,
                                tag_samples=3, settle_sec=.2), point_in_base=(-.175, 0.))
        t = 1.
        c.start(t)
        for _ in range(40):
            t += .05
            c.odometry(t, 0., 0., 0., 0., 0.)
            c.line(t, True)
            c.follow(t, .2, 0.)
            if c.state == 'WAIT_TAG':
                c.pose(t, 16, -.04, 0., 0.)
            command = c.step(t)
            if c.state == 'DRIVING':
                break
        self.assertEqual(c.state, 'DRIVING', c.reason)
        return c, t, command

    def test_teaching_distance_is_half_meter_without_visual_distance_compensation(self):
        c, _, _ = self.start_step(False)
        self.assertAlmostEqual(c.target, .5)

    def test_normal_mission_keeps_visual_distance_compensation(self):
        c, _, _ = self.start_step(True)
        self.assertAlmostEqual(c.target, .54)

    def test_teaching_step_stops_without_a_final_tag(self):
        c, t, command = self.start_step(False)
        x = 0.
        for _ in range(600):
            t += .05
            x += command[0] * .05
            c.odometry(t, x, 0., 0., command[0], command[1])
            c.line(t, True)
            c.follow(t, .2, 0.)
            command = c.step(t)
            if c.state in ('DONE', 'ERROR'):
                break
        self.assertEqual(c.state, 'DONE', c.reason)
        self.assertAlmostEqual(x, .5, delta=.015)
        self.assertEqual(command, (0., 0.))
        c.reset(t)
        self.assertFalse(c.config.compensate_station_offset)

    def test_teaching_step_still_stops_on_line_loss(self):
        c, t, _ = self.start_step(False)
        t += .05
        c.odometry(t, .005, 0., 0., .1, 0.)
        c.line(t, False)
        c.follow(t, .2, 0.)
        self.assertEqual(c.step(t), (0., 0.))
        self.assertEqual(c.state, 'ERROR')

    def test_compensation_option_requires_boolean(self):
        for value in (0, 1, 'false', None):
            with self.subTest(value=value), self.assertRaises(ValueError):
                Settings(compensate_station_offset=value)


if __name__ == '__main__':
    unittest.main()
