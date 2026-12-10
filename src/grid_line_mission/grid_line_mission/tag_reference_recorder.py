from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray

from grid_line_mission.tag_reference import TagReferenceCollector, reference_yaml


class TagReferenceRecorder(Node):
    """Write an averaged reference pose for one manually aligned ground Tag."""

    def __init__(self):
        super().__init__('tag_reference_recorder')
        pose_topic = self.declare_parameter('pose_topic', '/grid/tag_pose').value
        tag_id = self.declare_parameter('tag_id', 0).value
        sample_count = self.declare_parameter('sample_count', 30).value
        output_file = self.declare_parameter(
            'output_file', '/tmp/tag_reference.yaml').value

        self.output_file = Path(output_file)
        self.collector = TagReferenceCollector(tag_id, sample_count)
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscription = self.create_subscription(
            Float64MultiArray, pose_topic, self._pose_callback, qos)
        self.get_logger().info(
            f'align the vehicle on Tag {tag_id}; collecting {sample_count} '
            f'pose samples from {pose_topic}')

    def _pose_callback(self, message):
        finished = self.collector.add(message.data)
        count = len(self.collector.samples)
        if count and count % 5 == 0:
            self.get_logger().info(f'accepted {count}/{self.collector.sample_count} samples')
        if not finished:
            return
        reference = self.collector.reference()
        self.output_file.parent.mkdir(parents=True, exist_ok=True)
        self.output_file.write_text(reference_yaml(reference), encoding='utf-8')
        self.get_logger().info(f'reference saved to {self.output_file}')
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = TagReferenceRecorder()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
