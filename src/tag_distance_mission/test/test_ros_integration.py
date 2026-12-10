"""ROS integration with simulated sensors; all topics confined to a namespace.

Run on Humble: python3 -m unittest discover -s test -p test_ros_integration.py -v
No motor drivers are started, and no messages use the real /cmd_vel topic.
"""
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


@unittest.skipIf(rclpy is None, 'requires ROS2 Humble; pure tests run without ROS')
class RosIntegrationTests(unittest.TestCase):
    def test_real_topics_services_and_complete_route(self):
        self.run_route((0, 1, 2), .05, 3., exercise_reset=True)

    def test_taught_pose_replay_ignores_nominal_geometry_bias(self):
        self.run_route((2, 1, 0), .2, 5., exercise_reset=False,
                       mode='reflector_next_tag', taught=True)

    def test_short_direct_reverse_return_through_real_ros_topics(self):
        self.run_route((2, 1, 0), .1, .2, exercise_reset=False,
                       mode='reflector_next_tag', taught=True,
                       round_trip=True, turnaround_tag=1,
                       return_speed=.1)

    def test_configured_eight_meter_route(self):
        from tag_distance_mission.route import load_route
        path = Path(__file__).resolve().parents[1] / 'config/mission.yaml'
        route = load_route(path)
        params = yaml.safe_load(path.read_text(encoding='utf-8'))['tag_distance_mission']['ros__parameters']
        self.run_route(route, params['cruise_mps'], params['dwell_sec'], exercise_reset=False,
                       mode=params.get('reference_mode', 'tag_station'),
                       taught=params.get('use_taught_parking', False),
                       round_trip=params.get('round_trip', False),
                       turnaround_tag=params.get('turnaround_tag', 1))

    def run_route(self, route, cruise, dwell, exercise_reset, mode='tag_station', taught=False,
                  round_trip=False, turnaround_tag=1, return_speed=None):
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import Odometry
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from std_srvs.srv import Trigger
        from em_line_sensor.msg import EmLinePair
        from tag_distance_mission.mission_node import MissionNode
        from tag_distance_mission.reflector import layout_parameters, reference_stations, observed_tag

        # Explicit remapping prevents accidental connection to a real chassis,
        # even when the caller forgets to select an isolated ROS_DOMAIN_ID.
        prefix = f'/distance_test_{os.getpid()}'
        topics = ['/cmd_vel', '/odom', '/em_line_pair',
                  '/distance/follow_cmd_front', '/distance/follow_cmd_rear',
                  '/distance/start', '/distance/stop', '/distance/reset', '/distance/status',
                  '/distance/reload_references']
        topics += [f'/distance/tag_{tag}/pose' for tag in route]
        args = ['--ros-args']
        for topic in topics:
            args += ['-r', f'{topic}:={prefix}{topic}']
        identity = [[1., 0., 0., 0.], [0., 1., 0., 0.],
                    [0., 0., 1., 0.], [0., 0., 0., 1.]]
        calibration = dict(
            calibration_verified=True, tag_size_m=.08, image_width=640,
            image_height=480, camera_frame='camera', camera_matrix=[400., 0, 320, 0, 400., 240, 0, 0, 1.],
            distortion_coefficients=[0.] * 5, base_from_camera=identity,
            stations={str(i): {'camera_from_tag': identity} for i in route})
        if mode == 'reflector_next_tag':
            calibration.update(layout_parameters({'reference_mode': mode}))
            calibration['stations'] = {}
            for index, target in enumerate(reference_stations(route, mode)):
                reference = [row[:] for row in identity]
                reference[0][3] = .165 if taught else .11
                calibration['stations'][str(target)] = dict(
                    camera_from_tag=reference, observation_tag_id=observed_tag(route, index, mode))
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / 'synthetic.yaml'
            path.write_text(yaml.safe_dump(calibration), encoding='utf-8')
            args += ['-p', f'references_file:={path}', '-p', 'tag_samples:=3', '-p', 'settle_sec:=0.2',
                     '-p', 'route:=[' + ','.join(str(tag) for tag in route) + ']',
                     '-p', f'cruise_mps:={cruise}', '-p', f'dwell_sec:={dwell}',
                     '-p', f'reference_mode:={mode}',
                     '-p', f'use_taught_parking:={str(taught).lower()}',
                     '-p', f'round_trip:={str(round_trip).lower()}']
            if round_trip:
                args += ['-p', f'turnaround_tag:={turnaround_tag}',
                         '-p', f'return_speed_mps:={return_speed if return_speed is not None else cruise}']
            rclpy.init(args=args)
            mission = harness = executor = None
            try:
                mission = MissionNode()
                harness = Node('distance_synthetic_inputs')
                executor = SingleThreadedExecutor()
                executor.add_node(mission)
                executor.add_node(harness)
                odom_pub = harness.create_publisher(Odometry, '/odom', 10)
                line_pair_pub = harness.create_publisher(EmLinePair, '/em_line_pair', 10)
                front_follow_pub = harness.create_publisher(Twist, '/distance/follow_cmd_front', 10)
                rear_follow_pub = harness.create_publisher(Twist, '/distance/follow_cmd_rear', 10)
                pose_pubs = {tag: harness.create_publisher(PoseStamped, f'/distance/tag_{tag}/pose', 10)
                             for tag in route}
                command = [0., 0.]
                outputs = []

                def receive(msg):
                    command[:] = [msg.linear.x, msg.angular.z]
                    outputs.append((time.monotonic(), *command))

                sub = harness.create_subscription(Twist, '/cmd_vel', receive, 10)
                client = harness.create_client(Trigger, '/distance/start')
                reset_client = harness.create_client(Trigger, '/distance/reset')
                stop_client = harness.create_client(Trigger, '/distance/stop')
                start = time.monotonic()
                previous = start
                x = 0.
                future = None
                previous_state = 'IDLE'
                arrivals, departures = {}, {}
                total_m = (len(route)-1)*.5
                travel_m = (2 * route.index(turnaround_tag) * .5) if round_trip else total_m
                timeout = travel_m/cruise + max(0, len(route)-2)*dwell + 35.
                if taught:
                    timeout += max(0, len(route)-2)*10.
                while time.monotonic() - start < timeout:
                    now = time.monotonic()
                    x += command[0] * (now-previous)
                    previous = now
                    stamp = harness.get_clock().now().to_msg()
                    odom = Odometry()
                    odom.header.stamp = stamp
                    odom.header.frame_id, odom.child_frame_id = 'odom', 'base_footprint'
                    odom.pose.pose.position.x = x
                    odom.pose.pose.orientation.w = 1.
                    odom.twist.twist.linear.x = command[0]
                    odom_pub.publish(odom)
                    line_pair = EmLinePair()
                    line_pair.header.stamp = stamp
                    line_pair.sequence = int((now - start) * 1000)
                    line_pair.front_detected = True
                    line_pair.front_sum = 100
                    line_pair.rear_detected = True
                    line_pair.rear_sum = 100
                    line_pair_pub.publish(line_pair)
                    front_follow = Twist()
                    front_follow.linear.x = cruise
                    front_follow_pub.publish(front_follow)
                    rear_follow = Twist()
                    rear_follow.linear.x = cruise
                    rear_follow_pub.publish(rear_follow)
                    tag = (mission.controller.observation_tag
                           if mission.controller.state == 'WAIT_TAG' else None)
                    pose = PoseStamped()
                    if tag is not None:
                        pose.header.stamp, pose.header.frame_id = stamp, 'camera'
                        pose.pose.orientation.w = 1.
                        pose.pose.position.x = -(x - mission.controller.station * .5)
                        if mode == 'reflector_next_tag':
                            pose.pose.position.x += .165 if taught else .11
                        pose_pubs[tag].publish(pose)
                    # Drain sensor, timer, command and status callbacks. Five
                    # spins can accumulate stale synthetic odometry messages.
                    for _ in range(12):
                        executor.spin_once(timeout_sec=0.)
                    if future is None and now-start > 1. and client.service_is_ready():
                        self.assertTrue(outputs)
                        self.assertTrue(all(v == 0. and w == 0. for _, v, w in outputs))
                        future = client.call_async(Trigger.Request())
                    if future is not None and future.done():
                        self.assertTrue(future.result().success, future.result().message)
                    state = mission.controller.state
                    self.assertNotEqual(state, 'ERROR', mission.controller.reason)
                    if state == 'WAIT_TAG' and previous_state != 'WAIT_TAG':
                        arrivals[mission.controller.station] = now
                    if state in ('DRIVING', 'RETURN_DRIVING') and previous_state != state:
                        departures[mission.controller.station] = now
                        if taught and state == 'DRIVING' and not mission.controller.trimming:
                            self.assertLess(abs(x-mission.controller.station*.5), .025)
                    previous_state = state
                    if state == 'DONE':
                        arrivals.setdefault(mission.controller.station, now)
                        for _ in range(10):
                            executor.spin_once(timeout_sec=.02)
                        break
                    time.sleep(.02)
                self.assertEqual(mission.controller.state, 'DONE', mission.controller.status())
                expected_final_x = 0. if round_trip else total_m
                self.assertLess(abs(x-expected_final_x), .03 if taught else .05)
                self.assertEqual(mission.controller.expected_tag,
                                 route[0] if round_trip else route[-1])
                expected_stations = set(range(route.index(turnaround_tag)+1)) if round_trip else set(range(len(route)))
                self.assertEqual(set(arrivals), expected_stations)
                last_departure_station = route.index(turnaround_tag) if round_trip else len(route)-2
                for station in range(1, last_departure_station+1):
                    self.assertGreaterEqual(departures[station]-arrivals[station], dwell-.05)
                self.assertEqual(command, [0., 0.])
                self.assertLessEqual(max(v for _, v, _ in outputs), cruise)
                self.assertGreaterEqual(min(v for _, v, _ in outputs),
                                        -cruise if round_trip else 0.)
                self.assertTrue(any(0 < v < cruise*.8 for _, v, _ in outputs))
                if mode == 'reflector_next_tag':
                    self.assertEqual(mission.controller.status()['arrival_verification'],
                                     'return_home_taught_pose' if round_trip else 'odometry_only')
                    if round_trip:
                        self.assertLessEqual(abs(mission.controller.offset),
                                             mission.controller.config.station_tolerance_m)
                    else:
                        self.assertIsNone(mission.controller.offset)
                if not exercise_reset:
                    return

                def pump(duration, tag=None):
                    deadline = time.monotonic() + duration
                    while time.monotonic() < deadline:
                        stamp = harness.get_clock().now().to_msg()
                        odom.header.stamp = stamp
                        odom.pose.pose.position.x = x
                        odom.twist.twist.linear.x = 0.
                        odom_pub.publish(odom)
                        line_pub.publish(Int16MultiArray(data=[1, 0, 0, 100, 20, 60, 20]))
                        follow_pub.publish(follow)
                        if tag is not None:
                            pose.header.stamp = stamp
                            pose.pose.position.x = -(x - tag * .5)
                            pose_pubs[tag].publish(pose)
                        for _ in range(10):
                            executor.spin_once(timeout_sec=0.)
                        time.sleep(.02)

                def request(service, tag=None):
                    future = service.call_async(Trigger.Request())
                    deadline = time.monotonic() + 3.
                    while not future.done() and time.monotonic() < deadline:
                        pump(.05, tag=tag)
                    self.assertTrue(future.done(), 'service response timeout')
                    return future.result()

                # Exercise the real reset service after a complete route.
                pump(.3)
                response = request(reset_client)
                self.assertTrue(response.success, response.message)
                mark = len(outputs)
                pump(.6, tag=2)
                self.assertEqual(mission.controller.state, 'IDLE')
                self.assertEqual(mission.controller.expected_tag, 0)
                self.assertEqual(mission.controller.target, 0.)
                self.assertTrue(outputs[mark:])
                self.assertTrue(all(v == 0 and w == 0 for _, v, w in outputs[mark:]))

                # Manually put the simulated robot back; start needs new Tag 0.
                x = 0.
                pump(.4)
                response = request(client)
                self.assertTrue(response.success, response.message)
                pump(.8)
                self.assertEqual(mission.controller.state, 'WAIT_TAG')
                self.assertEqual(command, [0., 0.])
                pump(.5, tag=0)
                self.assertEqual(mission.controller.state, 'DRIVING')
                self.assertGreater(command[0], 0.)
                response = request(reset_client)
                self.assertFalse(response.success)
                self.assertEqual(mission.controller.state, 'DRIVING')

                # Stop followed by reset also recovers a latched error.
                response = request(stop_client)
                self.assertTrue(response.success)
                pump(.5)
                self.assertEqual(mission.controller.state, 'ERROR')
                response = request(reset_client)
                self.assertTrue(response.success, response.message)
                pump(.3)
                self.assertEqual(mission.controller.state, 'IDLE')
                self.assertEqual(command, [0., 0.])

                # A malformed fresh odometry message must invalidate the old
                # stationary proof, even when its callback bypasses odometry().
                for bad_frame in (False, True):
                    pump(.4)
                    odom.header.stamp = harness.get_clock().now().to_msg()
                    odom.header.frame_id = '' if bad_frame else 'odom'
                    odom.pose.pose.orientation.w = 1. if bad_frame else 0.
                    odom.twist.twist.linear.x = .1
                    odom_pub.publish(odom)
                    deadline = time.monotonic() + 1.
                    while mission.controller.state != 'ERROR' and time.monotonic() < deadline:
                        executor.spin_once(timeout_sec=.01)
                    self.assertEqual(mission.controller.state, 'ERROR')
                    future = reset_client.call_async(Trigger.Request())
                    deadline = time.monotonic() + 1.
                    while not future.done() and time.monotonic() < deadline:
                        executor.spin_once(timeout_sec=.01)
                    self.assertTrue(future.done())
                    self.assertFalse(future.result().success)
                    self.assertEqual(mission.controller.state, 'ERROR')
                    odom.header.frame_id = 'odom'
                    odom.pose.pose.orientation.w = 1.
                    odom.twist.twist.linear.x = 0.
                    pump(.5)
                    response = request(reset_client)
                    self.assertTrue(response.success, response.message)
                    self.assertEqual(mission.controller.state, 'IDLE')
            finally:
                if executor is not None:
                    executor.shutdown()
                if mission is not None:
                    mission.destroy_node()
                if harness is not None:
                    harness.destroy_node()
                rclpy.shutdown()
