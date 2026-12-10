from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Int16, String

from grid_line_mission.single_edge_logic import SingleEdgeLogic


class SingleEdgeMission(Node):
    """Follow one electromagnetic line segment from a start tag to a goal tag."""

    def __init__(self):
        super().__init__('single_edge_mission')
        tag_topic = self.declare_parameter('tag_topic', '/grid/tag_id').value
        follow_enable_topic = self.declare_parameter(
            'follow_enable_topic', '/em_line_follow_enable').value
        cmd_vel_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel').value
        status_topic = self.declare_parameter(
            'status_topic', '/grid/single_edge_status').value
        start_tag_id = self.declare_parameter('start_tag_id', 0).value
        goal_tag_id = self.declare_parameter('goal_tag_id', 1).value

        self.logic = SingleEdgeLogic(int(start_tag_id), int(goal_tag_id))
        durable_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.follow_enable_publisher = self.create_publisher(
            Bool, follow_enable_topic, durable_qos)
        self.status_publisher = self.create_publisher(
            String, status_topic, durable_qos)
        self.cmd_vel_publisher = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.tag_subscription = self.create_subscription(
            Int16, tag_topic, self._tag_callback, durable_qos)

        self._disable_follower_and_stop('WAIT_START')
        self.get_logger().info(
            f'single-edge mission ready: Tag {self.logic.start_tag_id} -> '
            f'Tag {self.logic.goal_tag_id}')

    def _tag_callback(self, message):
        event = self.logic.observe_tag(message.data)
        if event == 'START_FOLLOWING':
            self._set_follower_enabled(True)
            self._publish_status('FOLLOWING')
            self.get_logger().info(
                f'start Tag {message.data} confirmed; line following enabled')
        elif event == 'ARRIVED':
            self._disable_follower_and_stop('ARRIVED')
            self.get_logger().info(
                f'goal Tag {message.data} confirmed; vehicle stopped')

    def _set_follower_enabled(self, enabled):
        message = Bool()
        message.data = enabled
        self.follow_enable_publisher.publish(message)

    def _publish_stop(self):
        self.cmd_vel_publisher.publish(Twist())

    def _publish_status(self, status):
        message = String()
        message.data = status
        self.status_publisher.publish(message)

    def _disable_follower_and_stop(self, status):
        self._set_follower_enabled(False)
        self._publish_stop()
        self._publish_status(status)

    def destroy_node(self):
        self._disable_follower_and_stop('STOPPED')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SingleEdgeMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
