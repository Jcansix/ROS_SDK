"""Real ROS messages, with every topic/service remapped away from hardware."""
import json
import os
from pathlib import Path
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


@unittest.skipIf(rclpy is None, 'requires ROS2 Humble')
class RosMidpointTests(unittest.TestCase):
    def test_half_meter_stop_five_seconds_then_one_meter_without_midpoint_tag(self):
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import Odometry
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from std_msgs.msg import Int16MultiArray, String
        from std_srvs.srv import Trigger
        from tag_distance_mission.mission_node import MissionNode

        identity = [[1., 0., 0., 0.], [0., 1., 0., 0.],
                    [0., 0., 1., 0.], [0., 0., 0., 1.]]
        calibration = dict(calibration_verified=True, tag_size_m=.05, image_width=640,
                           image_height=480, camera_frame='camera', base_from_camera=identity,
                           camera_matrix=[400., 0., 320., 0., 400., 240., 0., 0., 1.],
                           distortion_coefficients=[0.] * 5,
                           stations={str(i): {'camera_from_tag': identity} for i in (0, 1)})
        topics = ['/cmd_vel', '/odom', '/em_line', '/distance/follow_cmd',
                  '/distance/start', '/distance/stop', '/distance/reset', '/distance/status',
                  '/distance/reload_references',
                  '/distance/tag_0/pose', '/distance/tag_1/pose']
        args = ['--ros-args']
        for topic in topics:
            args += ['-r', f'{topic}:=/midpoint_test_{os.getpid()}{topic}']
        for param in ['route:=[0,1]', 'segment_m:=1.0', 'intermediate_stop_m:=0.5',
                      'intermediate_dwell_sec:=5.0', 'cruise_mps:=0.2',
                      'tag_samples:=3', 'settle_sec:=0.2']:
            args += ['-p', param]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'synthetic.yaml'
            path.write_text(yaml.safe_dump(calibration), encoding='utf-8')
            args += ['-p', f'references_file:={path}']
            rclpy.init(args=args)
            mission = harness = executor = None
            try:
                mission = MissionNode()
                harness = Node('midpoint_synthetic_inputs')
                executor = SingleThreadedExecutor()
                executor.add_node(mission)
                executor.add_node(harness)
                pubs = [harness.create_publisher(Odometry, '/odom', 10),
                        harness.create_publisher(Int16MultiArray, '/em_line', 10),
                        harness.create_publisher(Twist, '/distance/follow_cmd', 10)]
                tags = {i: harness.create_publisher(PoseStamped, f'/distance/tag_{i}/pose', 10)
                        for i in (0, 1)}
                command = [0., 0.]
                commands = []
                statuses = []

                def receive(msg):
                    command[:] = [msg.linear.x, msg.angular.z]
                    commands.append((time.monotonic(), *command))

                subscriptions = [harness.create_subscription(Twist, '/cmd_vel', receive, 10),
                                 harness.create_subscription(String, '/distance/status',
                                     lambda m: statuses.append(json.loads(m.data)), 10)]
                client = harness.create_client(Trigger, '/distance/start')
                begin = previous = time.monotonic()
                x = velocity = 0.
                future = None
                dwell_start = dwell_end = midpoint_position = None
                while time.monotonic() - begin < 40.:
                    now = time.monotonic()
                    dt = now - previous
                    previous = now
                    velocity += max(-.5 * dt, min(.5 * dt, command[0] - velocity))
                    x += velocity * dt
                    stamp = harness.get_clock().now().to_msg()
                    odom = Odometry()
                    odom.header.stamp = stamp
                    odom.header.frame_id, odom.child_frame_id = 'odom', 'base_footprint'
                    odom.pose.pose.position.x = x
                    odom.pose.pose.orientation.w = 1.
                    odom.twist.twist.linear.x = velocity
                    pubs[0].publish(odom)
                    pubs[1].publish(Int16MultiArray(data=[1, 0, 0, 100, 20, 60, 20]))
                    follow = Twist()
                    follow.linear.x = .2
                    pubs[2].publish(follow)
                    # The midpoint has no Tag observations at all.
                    if x < .04 or x > .94:
                        tag = 0 if x < .04 else 1
                        pose = PoseStamped()
                        pose.header.stamp, pose.header.frame_id = stamp, 'camera'
                        pose.pose.orientation.w = 1.
                        pose.pose.position.x = -(x - float(tag))
                        tags[tag].publish(pose)
                    for _ in range(8):
                        executor.spin_once(timeout_sec=0.)
                    if future is None and now-begin > 1. and client.service_is_ready():
                        future = client.call_async(Trigger.Request())
                    if future is not None and future.done():
                        self.assertTrue(future.result().success, future.result().message)
                    state = mission.controller.state
                    self.assertNotEqual(state, 'ERROR', mission.controller.reason)
                    if state == 'MID_DWELL' and dwell_start is None:
                        dwell_start, midpoint_position = now, x
                    if state == 'DRIVING' and dwell_start is not None and dwell_end is None:
                        dwell_end = now
                    if state == 'DONE':
                        for _ in range(10):
                            executor.spin_once(timeout_sec=.02)
                        break
                    time.sleep(.02)
                self.assertEqual(mission.controller.state, 'DONE', mission.controller.status())
                self.assertAlmostEqual(midpoint_position, .5, delta=.05)
                self.assertGreaterEqual(dwell_end-dwell_start, 4.95)
                self.assertTrue(all(v == 0. and w == 0. for t, v, w in commands
                                    if dwell_start+.1 < t < dwell_end-.1))
                self.assertAlmostEqual(x, 1., delta=.05)
                self.assertEqual(command, [0., 0.])
                self.assertTrue(any(s['state'] == 'MID_DWELL' for s in statuses))
            finally:
                if executor is not None:
                    executor.shutdown()
                if mission is not None:
                    mission.destroy_node()
                if harness is not None:
                    harness.destroy_node()
                rclpy.shutdown()
