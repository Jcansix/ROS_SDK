"""Recording integration using isolated topics and a temporary reference file."""
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tag_distance_mission.references import load_calibration, yaml
try:
    import rclpy
except ImportError:
    rclpy = None


@unittest.skipIf(rclpy is None, 'requires ROS2 Humble')
class RosTeachingTests(unittest.TestCase):
    def test_recorder_waits_for_line_standstill_and_inactive_mission_then_saves(self):
        self.run_recording(reflector=False)

    def test_reflector_target_is_saved_under_target_id_not_observation_id(self):
        self.run_recording(reflector=True)

    def test_375mm_reflector_accepts_error_below_six_cm(self):
        self.run_recording(True, camera_x=-.375, forward_error=.055, exercise_guards=False)

    def test_375mm_reflector_rejects_error_above_six_cm(self):
        self.run_recording(True, camera_x=-.375, forward_error=.061,
                           exercise_guards=False, expect_rejection=True)

    def run_recording(self, reflector, camera_x=-.39, forward_error=0.,
                      exercise_guards=True, expect_rejection=False):
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import Int16MultiArray, String
        from tag_distance_mission.record_node import RecordNode
        identity = [[1., 0., 0., 0.], [0., 1., 0., 0.],
                    [0., 0., 1., 0.], [0., 0., 0., 1.]]
        calibration = dict(calibration_verified=True, tag_size_m=.05, image_width=640,
                           image_height=480, camera_frame='camera', base_from_camera=identity,
                           camera_matrix=[400., 0., 320., 0., 400., 240., 0., 0., 1.],
                           distortion_coefficients=[0.] * 5, stations={})
        target = 4 if reflector else 3
        if reflector:
            calibration.update(reference_mode='reflector_next_tag', station_spacing_m=.5,
                               reflector_camera_xy_m=[camera_x, 0.])
        topics = ['/odom', '/em_line', '/cmd_vel', '/distance/status', '/distance/tag_3/pose']
        args = ['--ros-args']
        for topic in topics:
            args += ['-r', f'{topic}:=/teaching_test_{os.getpid()}{topic}']
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'references.yaml'
            path.write_text(yaml.safe_dump(calibration), encoding='utf-8')
            args += ['-p', f'references_file:={path}', '-p', f'tag_id:={target}',
                     '-p', 'observation_tag_id:=3', '-p', 'sample_count:=3']
            if not exercise_guards:
                args += ['-p', 'station_tolerance_m:=0.06']
            rclpy.init(args=args)
            recorder = harness = executor = None
            try:
                recorder = RecordNode()
                harness = Node('teaching_inputs')
                executor = SingleThreadedExecutor()
                executor.add_node(recorder)
                executor.add_node(harness)
                publishers = [harness.create_publisher(Odometry, '/odom', 10),
                              harness.create_publisher(Int16MultiArray, '/em_line', 10),
                              harness.create_publisher(Twist, '/cmd_vel', 10),
                              harness.create_publisher(String, '/distance/status', 10),
                              harness.create_publisher(PoseStamped, '/distance/tag_3/pose', 10)]

                def pump(duration, line=1, speed=0., commanded=0., state='IDLE', frame='camera'):
                    end = time.monotonic()+duration
                    while time.monotonic() < end and not recorder.finished:
                        stamp = harness.get_clock().now().to_msg()
                        odom = Odometry()
                        odom.header.stamp = stamp
                        odom.twist.twist.linear.x = speed
                        publishers[0].publish(odom)
                        publishers[1].publish(Int16MultiArray(data=[line, 0, 0, 100, 20, 60, 20]))
                        command = Twist()
                        command.linear.x = commanded
                        publishers[2].publish(command)
                        publishers[3].publish(String(data='{"state": "' + state + '"}'))
                        pose = PoseStamped()
                        pose.header.stamp, pose.header.frame_id = stamp, frame
                        pose.pose.position.z = .4
                        pose.pose.position.x = .5 + camera_x + forward_error if reflector else 0.
                        pose.pose.orientation.w = 1.
                        publishers[4].publish(pose)
                        for _ in range(12):
                            executor.spin_once(timeout_sec=0.)
                        time.sleep(.02)

                guards = [dict(line=0), dict(speed=.03), dict(state='DRIVING'),
                          dict(commanded=.1), dict(frame='wrong_frame')] if exercise_guards else []
                for settings in guards:
                    pump(1., **settings)
                    self.assertFalse(recorder.finished)
                    self.assertEqual(load_calibration(path)['stations'], {})
                if expect_rejection:
                    with self.assertRaises(ValueError):
                        pump(3.)
                    self.assertFalse(recorder.finished)
                    self.assertEqual(load_calibration(path)['stations'], {})
                    return
                pump(3.)
                self.assertTrue(recorder.finished)
                self.assertTrue(rclpy.ok(), 'shutdown must occur outside the recording callback')
                doc = load_calibration(path, route=(target,))
                self.assertEqual(doc['stations'][str(target)]['sample_count'], 3)
                self.assertEqual(doc['stations'][str(target)]['observation_tag_id'], 3)
                self.assertAlmostEqual(doc['stations'][str(target)]['camera_from_tag'][2][3], .4)
                self.assertEqual(harness.count_publishers(publishers[2].topic_name), 1)
            finally:
                if executor is not None:
                    executor.shutdown()
                if recorder is not None:
                    recorder.destroy_node()
                if harness is not None:
                    harness.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
