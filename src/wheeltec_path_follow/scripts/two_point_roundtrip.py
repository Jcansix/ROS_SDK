#!/usr/bin/env python3

from dataclasses import dataclass
import math
import time

from geometry_msgs.msg import PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


@dataclass
class Waypoint:
    x: float
    y: float
    yaw: float


class TwoPointRoundTrip(Node):
    def __init__(self):
        super().__init__('two_point_roundtrip')

        self.pose_a = self._declare_waypoint('pose_a', 0.0, 0.0, 0.0)
        self.pose_b = self._declare_waypoint('pose_b', 1.0, 0.0, math.pi)
        self.line_distance_m = float(self.declare_parameter('line_distance_m', -1.0).value)
        self.cycle_count = int(self.declare_parameter('cycle_count', 0).value)
        self.nav_timeout_sec = float(self.declare_parameter('nav_timeout_sec', 180.0).value)
        self.line_timeout_sec = float(self.declare_parameter('line_timeout_sec', 60.0).value)
        self.settle_sec = float(self.declare_parameter('settle_sec', 0.25).value)
        self.stop_publish_count = int(self.declare_parameter('stop_publish_count', 6).value)
        self.stop_publish_period_sec = float(
            self.declare_parameter('stop_publish_period_sec', 0.05).value)

        self.odom_topic = str(self.declare_parameter('odom_topic', '/odom').value)
        self.cmd_vel_topic = str(self.declare_parameter('cmd_vel_topic', '/cmd_vel').value)
        self.line_enable_topic = str(
            self.declare_parameter('line_enable_topic', '/em_line_follow_enable').value)

        self.line_enable_pub = self.create_publisher(Bool, self.line_enable_topic, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._odom_callback, 10)

        self.latest_odom = None
        self.segment_start_xy = None
        self.route_distance_m = self._route_distance()
        self.navigator = BasicNavigator(node_name='two_point_roundtrip_navigator')

        self.get_logger().info(
            'two point roundtrip ready: A=(%.3f, %.3f, %.3f), '
            'B=(%.3f, %.3f, %.3f), line_distance=%.3f m' % (
                self.pose_a.x, self.pose_a.y, self.pose_a.yaw,
                self.pose_b.x, self.pose_b.y, self.pose_b.yaw,
                self.route_distance_m))

    def _declare_waypoint(self, prefix, default_x, default_y, default_yaw):
        return Waypoint(
            float(self.declare_parameter(prefix + '_x', default_x).value),
            float(self.declare_parameter(prefix + '_y', default_y).value),
            float(self.declare_parameter(prefix + '_yaw', default_yaw).value))

    def _route_distance(self):
        if self.line_distance_m > 0.0:
            return self.line_distance_m

        distance = math.hypot(self.pose_b.x - self.pose_a.x, self.pose_b.y - self.pose_a.y)
        if distance <= 0.01:
            raise RuntimeError(
                'line_distance_m is not set and pose_a/pose_b are too close to infer it')
        return distance

    def _odom_callback(self, msg):
        self.latest_odom = msg

    def _current_xy(self):
        if self.latest_odom is None:
            return None
        pose = self.latest_odom.pose.pose.position
        return pose.x, pose.y

    def _make_pose(self, waypoint):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = waypoint.x
        pose.pose.position.y = waypoint.y
        pose.pose.orientation.z = math.sin(waypoint.yaw / 2.0)
        pose.pose.orientation.w = math.cos(waypoint.yaw / 2.0)
        return pose

    def _set_line_follow_enabled(self, enabled):
        msg = Bool()
        msg.data = enabled
        self.line_enable_pub.publish(msg)
        self.get_logger().info('line follower %s' % ('enabled' if enabled else 'disabled'))

    def _stop_robot(self):
        stop = Twist()
        for _ in range(max(1, self.stop_publish_count)):
            self.cmd_vel_pub.publish(stop)
            time.sleep(max(0.0, self.stop_publish_period_sec))

    def _settle(self):
        time.sleep(max(0.0, self.settle_sec))

    def _wait_for_odom(self, timeout_sec=10.0):
        start = time.monotonic()
        while rclpy.ok() and self.latest_odom is None:
            if time.monotonic() - start > timeout_sec:
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.latest_odom is not None

    def _segment_distance(self):
        current_xy = self._current_xy()
        if current_xy is None or self.segment_start_xy is None:
            return 0.0
        return math.hypot(
            current_xy[0] - self.segment_start_xy[0],
            current_xy[1] - self.segment_start_xy[1])

    def _run_line_segment(self, label):
        self.latest_odom = None
        if not self._wait_for_odom():
            raise RuntimeError('no odometry received before line segment %s' % label)

        self.segment_start_xy = self._current_xy()
        start_time = time.monotonic()
        reached_distance = False

        self.get_logger().info(
            '%s: electromagnetic line following for %.3f m' %
            (label, self.route_distance_m))

        self._set_line_follow_enabled(True)
        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                traveled = self._segment_distance()
                elapsed = time.monotonic() - start_time

                if traveled >= self.route_distance_m:
                    reached_distance = True
                    break

                if elapsed > self.line_timeout_sec:
                    self.get_logger().warn(
                        '%s: line segment timeout after %.1f s, traveled %.3f m' %
                        (label, elapsed, traveled))
                    break
        finally:
            traveled = self._segment_distance()
            self._set_line_follow_enabled(False)
            self._stop_robot()
            self._settle()
            self.get_logger().info(
                '%s: line segment stopped at %.3f m%s' %
                (label, traveled, '' if reached_distance else ' before target distance'))

        return reached_distance

    def _navigate_to_pose(self, waypoint, label):
        self._set_line_follow_enabled(False)
        self._stop_robot()
        self._settle()

        pose = self._make_pose(waypoint)
        self.get_logger().info('Nav2 navigating to %s' % label)
        if not self.navigator.goToPose(pose):
            raise RuntimeError('Nav2 rejected goal %s' % label)

        start_time = time.monotonic()
        while rclpy.ok() and not self.navigator.isTaskComplete():
            elapsed = time.monotonic() - start_time
            if elapsed > self.nav_timeout_sec:
                self.get_logger().error('Nav2 timeout for %s after %.1f s' % (label, elapsed))
                self.navigator.cancelTask()
                self._stop_robot()
                return False
            time.sleep(0.1)

        result = self.navigator.getResult()
        if result != TaskResult.SUCCEEDED:
            self.get_logger().error('Nav2 goal %s failed with result %s' % (label, result))
            self._stop_robot()
            return False

        self._stop_robot()
        self._settle()
        self.get_logger().info('Nav2 reached %s' % label)
        return True

    def run(self):
        self._set_line_follow_enabled(False)
        self._stop_robot()

        initial_pose = self._make_pose(self.pose_a)
        self.navigator.setInitialPose(initial_pose)
        self.get_logger().info('waiting for Nav2 active, initial pose is A')
        self.navigator.waitUntilNav2Active()
        self.get_logger().info('Nav2 active, starting A <-> B cycle')

        cycle_index = 0
        while rclpy.ok() and (self.cycle_count <= 0 or cycle_index < self.cycle_count):
            cycle_index += 1
            self.get_logger().info('cycle %d begin' % cycle_index)

            if not self._run_line_segment('A->B'):
                self.get_logger().warn('A->B line segment incomplete, trying Nav2 correction to B')
            if not self._navigate_to_pose(self.pose_b, 'B'):
                break
            if not self._run_line_segment('B->A'):
                self.get_logger().warn('B->A line segment incomplete, trying Nav2 correction to A')
            if not self._navigate_to_pose(self.pose_a, 'A'):
                break

            self.get_logger().info('cycle %d complete' % cycle_index)

    def shutdown(self):
        try:
            self._set_line_follow_enabled(False)
            self.navigator.cancelTask()
        except Exception:
            pass
        self._stop_robot()
        self.navigator.destroyNode()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TwoPointRoundTrip()
        node.run()
    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().info('interrupted')
    except Exception as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            print(str(exc))
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
