"""Exercise the actual teaching-step process on isolated topics, without a chassis."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    import rclpy
except ImportError:
    rclpy = None


@unittest.skipIf(rclpy is None or os.name != 'posix', 'requires ROS2 Humble/POSIX')
class RosTeachStepTests(unittest.TestCase):
    def test_step_process_moves_half_meter_and_exits_stopped(self):
        self.run_step(interrupt=False)

    def test_interrupt_stops_and_reaps_the_step_follower(self):
        self.run_step(interrupt=True)

    def run_step(self, interrupt):
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from std_msgs.msg import Int16MultiArray, String
        identity = [[1., 0., 0., 0.], [0., 1., 0., 0.],
                    [0., 0., 1., 0.], [0., 0., 0., 1.]]
        reference = [row[:] for row in identity]
        reference[0][3], reference[2][3] = .125, .4
        document = dict(calibration_verified=True, tag_size_m=.05,
                        image_width=640, image_height=480, camera_frame='camera',
                        camera_matrix=[400., 0., 320., 0., 400., 240., 0., 0., 1.],
                        distortion_coefficients=[0.] * 5, base_from_camera=identity,
                        reference_mode='reflector_next_tag', station_spacing_m=.5,
                        reflector_camera_xy_m=[-.375, 0.],
                        stations={'16': dict(camera_from_tag=reference, observation_tag_id=15)})
        prefix = f'/teach_step_test_{os.getpid()}_{int(interrupt)}'
        topics = ['/cmd_vel', '/odom', '/em_line', '/distance/follow_cmd',
                  '/distance/status', '/distance/start', '/distance/stop', '/distance/reset',
                  '/distance/reload_references',
                  '/distance/tag_15/pose', '/distance/tag_16/pose']
        rclpy.init()
        harness = Node('teaching_step_synthetic_inputs')
        process = None
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'references.yaml'
            path.write_text(yaml.safe_dump(document), encoding='utf-8')
            command = [sys.executable, '-m', 'tag_distance_mission.teach_step_node', '--ros-args']
            for topic in topics:
                command += ['-r', f'{topic}:={prefix}{topic}']
            for value in [f'references_file:={path}', 'route:=[16,15]',
                          'reference_mode:=reflector_next_tag', 'reflector_camera_x_m:=-0.375',
                          'compensate_station_offset:=false', 'segment_m:=0.5',
                          'cruise_mps:=0.2', 'tag_samples:=3', 'settle_sec:=0.2',
                          'station_tolerance_m:=0.06', 'max_start_error_m:=0.06',
                          'tag_wait_sec:=10.0', 'travel_timeout_sec:=15.0']:
                command += ['-p', value]
            env = dict(os.environ)
            env['PYTHONPATH'] = (str(Path(__file__).resolve().parents[1]) + os.pathsep +
                                 env.get('PYTHONPATH', ''))
            velocities, statuses = [], []
            target_velocity = [0.]

            def receive(msg):
                target_velocity[0] = msg.linear.x
                velocities.append((msg.linear.x, msg.angular.z))

            subscriptions = [
                harness.create_subscription(Twist, prefix+'/cmd_vel', receive, 10),
                harness.create_subscription(String, prefix+'/distance/status',
                                            lambda m: statuses.append(json.loads(m.data)), 10)]
            odom = harness.create_publisher(Odometry, prefix+'/odom', 10)
            line = harness.create_publisher(Int16MultiArray, prefix+'/em_line', 10)
            tag = harness.create_publisher(PoseStamped, prefix+'/distance/tag_15/pose', 10)
            x = 0.
            stopped_at = None
            sent_interrupt = False
            try:
                process = subprocess.Popen(command, env=env, stdout=subprocess.PIPE,
                                           stderr=subprocess.STDOUT, text=True)
                start = previous = time.monotonic()
                while time.monotonic()-start < 28.:
                    now = time.monotonic()
                    x += target_velocity[0] * (now-previous)
                    previous = now
                    stamp = harness.get_clock().now().to_msg()
                    message = Odometry()
                    message.header.stamp = stamp
                    message.header.frame_id, message.child_frame_id = 'odom', 'base_footprint'
                    message.pose.pose.position.x, message.pose.pose.orientation.w = x, 1.
                    message.twist.twist.linear.x = target_velocity[0]
                    odom.publish(message)
                    line.publish(Int16MultiArray(data=[1, 0, 0, 100, 20, 60, 20]))
                    if x < .03:
                        pose = PoseStamped()
                        pose.header.stamp, pose.header.frame_id = stamp, 'camera'
                        pose.pose.position.x, pose.pose.position.z = .165-x, .4
                        pose.pose.orientation.w = 1.
                        tag.publish(pose)
                    for _ in range(8):
                        rclpy.spin_once(harness, timeout_sec=0.)
                    if interrupt and x > .04 and not sent_interrupt and process.poll() is None:
                        process.send_signal(signal.SIGTERM)
                        sent_interrupt = True
                    if process.poll() is not None:
                        if stopped_at is None:
                            stopped_at = now
                        if now-stopped_at > 1.:
                            break
                    time.sleep(.02)
                self.assertIsNotNone(process.poll(), 'step process did not exit')
                output = process.communicate(timeout=3.)[0]
                self.assertTrue(any(v[0] > 0. for v in velocities), output)
                self.assertTrue(velocities and velocities[-1] == (0., 0.), output)
                if interrupt:
                    self.assertTrue(sent_interrupt)
                    self.assertNotEqual(process.returncode, 0, output)
                else:
                    self.assertEqual(process.returncode, 0, output)
                    self.assertTrue(any(s['state'] == 'DONE' for s in statuses), output)
                    self.assertAlmostEqual(x, .5, delta=.02)
                    self.assertTrue(all(abs(s['target_m']-.5) < 1e-8
                                        for s in statuses if s['state'] == 'DRIVING'))
                self.assertEqual(harness.count_publishers(prefix+'/cmd_vel'), 0)
                self.assertEqual(harness.count_publishers(prefix+'/distance/follow_cmd'), 0)
            finally:
                if process is not None and process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=5.)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                harness.destroy_node()
                rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
