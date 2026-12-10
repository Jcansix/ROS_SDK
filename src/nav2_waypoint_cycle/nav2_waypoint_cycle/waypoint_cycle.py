import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node

from nav2_waypoint_cycle.cycle_logic import next_waypoint_index


class WaypointCycle(Node):
    """Navigate repeatedly between two fixed map-frame poses."""

    def __init__(self):
        super().__init__('nav2_waypoint_cycle')

        self.frame_id = self.declare_parameter('frame_id', 'map').value
        self.action_name = self.declare_parameter(
            'action_name', '/navigate_to_pose').value
        self.cycle_enabled = self.declare_parameter(
            'cycle_enabled', True).value
        self.start_at_a = self.declare_parameter('start_at_a', True).value
        self.goal_pause_sec = max(0.0, self.declare_parameter(
            'goal_pause_sec', 1.0).value)

        self.points = [
            self._read_point('point_a'),
            self._read_point('point_b'),
        ]
        self.current_index = 0 if self.start_at_a else 1
        self.goal_in_progress = False
        self.goal_handle = None
        self.next_goal_time = self.get_clock().now()
        self.stopped = not self.cycle_enabled
        self.waiting_log_time = self.get_clock().now()

        self.action_client = ActionClient(
            self, NavigateToPose, self.action_name)
        self.timer = self.create_timer(0.5, self._try_send_goal)

        self.get_logger().info(
            f'two-point cycle started: A=({self.points[0][0]:.3f}, '
            f'{self.points[0][1]:.3f}, {self.points[0][2]:.3f}), '
            f'B=({self.points[1][0]:.3f}, {self.points[1][1]:.3f}, '
            f'{self.points[1][2]:.3f}), frame={self.frame_id}')
        if self.stopped:
            self.get_logger().warn(
                'cycle_enabled is false; no navigation goal will be sent')

    def _read_point(self, prefix):
        x = self.declare_parameter(prefix + '_x', 0.0).value
        y = self.declare_parameter(prefix + '_y', 0.0).value
        yaw = self.declare_parameter(prefix + '_yaw', 0.0).value
        return float(x), float(y), float(yaw)

    def _try_send_goal(self):
        if self.stopped or self.goal_in_progress:
            return
        if self.get_clock().now() < self.next_goal_time:
            return

        if not self.action_client.server_is_ready():
            now = self.get_clock().now()
            if (now - self.waiting_log_time) > Duration(seconds=5.0):
                self.get_logger().warn(
                    f'waiting for Nav2 action server {self.action_name}')
                self.waiting_log_time = now
            return

        self._send_current_goal()

    def _send_current_goal(self):
        x, y, yaw = self.points[self.current_index]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.goal_in_progress = True
        goal_name = 'A' if self.current_index == 0 else 'B'
        self.get_logger().info(
            f'sending goal {goal_name}: x={x:.3f} y={y:.3f} yaw={yaw:.3f}')
        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        try:
            self.goal_handle = future.result()
        except Exception as error:
            self._stop_on_failure('failed to send goal: %s' % error)
            return

        if not self.goal_handle.accepted:
            self._stop_on_failure('Nav2 rejected the goal')
            return

        result_future = self.goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future):
        try:
            result = future.result()
        except Exception as error:
            self._stop_on_failure('failed to receive goal result: %s' % error)
            return

        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self._stop_on_failure(
                'goal %s failed with status %d' % (
                    'A' if self.current_index == 0 else 'B', result.status))
            return

        reached = 'A' if self.current_index == 0 else 'B'
        self.get_logger().info(f'goal {reached} reached')
        self.current_index = next_waypoint_index(self.current_index)
        self.goal_in_progress = False
        self.goal_handle = None
        self.next_goal_time = self.get_clock().now() + Duration(
            seconds=self.goal_pause_sec)

    def _stop_on_failure(self, message):
        self.goal_in_progress = False
        self.stopped = True
        self.get_logger().error('%s; cycle stopped' % message)

    def destroy_node(self):
        if self.goal_handle is not None and self.goal_in_progress:
            self.goal_handle.cancel_goal_async()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WaypointCycle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('shutting down')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
