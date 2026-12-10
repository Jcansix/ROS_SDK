import math

import cv2
from cv_bridge import CvBridge
import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from tag_distance_mission.references import load_calibration
from tag_distance_mission.ros_support import run_node, seconds
from tag_distance_mission.vision import Detector
from tag_distance_mission.route import DEFAULT_ROUTE, validate_route


class VisionNode(Node):
    def __init__(self):
        super().__init__('distance_tag_detector')
        path = self.declare_parameter('references_file', '').value
        self.calibration = load_calibration(path)
        self.route = validate_route(self.declare_parameter('route', list(DEFAULT_ROUTE)).value)
        # Bound native CPU contention so detections remain within pose freshness.
        cv2.setNumThreads(1)
        self.detector = Detector(
            self.calibration['tag_size_m'],
            np.array(self.calibration['camera_matrix'], dtype=float).reshape(3, 3),
            np.array(self.calibration['distortion_coefficients'], dtype=float), self.route)
        self.bridge = CvBridge()
        self.publishers_by_id = {tag: self.create_publisher(
            PoseStamped, f'/distance/tag_{tag}/pose', 10) for tag in self.route}
        self.counts = {tag: 0 for tag in self.route}
        self.last_stamp = 0.
        self.last_warning = -float('inf')
        topic = self.declare_parameter('image_topic', '/image_raw').value
        # Detection can be slower than the camera. Process the latest frame
        # instead of spending the freshness budget on queued older images.
        image_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                               reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscription = self.create_subscription(
            Image, topic, self.image_callback, image_qos)

    def image_callback(self, message):
        now = self.get_clock().now().nanoseconds / 1e9
        stamp = seconds(message.header.stamp)
        try:
            if stamp <= self.last_stamp or stamp <= 0 or not 0 <= now-stamp <= .5:
                raise ValueError('image timestamp is missing, duplicated, future or stale')
            if (message.width != self.calibration['image_width'] or
                    message.height != self.calibration['image_height'] or
                    message.header.frame_id != self.calibration['camera_frame']):
                raise ValueError('image dimensions/frame do not match calibration')
            if stamp - self.last_stamp > .5:
                self.counts = dict.fromkeys(self.route, 0)
            self.last_stamp = stamp
            gray = self.bridge.imgmsg_to_cv2(message, desired_encoding='mono8')
            detections = self.detector.detect(gray)
            for tag in self.route:
                self.counts[tag] = self.counts[tag] + 1 if tag in detections else 0
                if self.counts[tag] < 3:
                    continue
                matrix = detections[tag]
                vector, _ = cv2.Rodrigues(matrix[:3, :3])
                vector = vector.reshape(3)
                angle = float(np.linalg.norm(vector))
                q = np.zeros(4)
                q[3] = math.cos(angle/2)
                if angle > 1e-12:
                    q[:3] = vector / angle * math.sin(angle/2)
                output = PoseStamped()
                output.header = message.header
                p, o = output.pose.position, output.pose.orientation
                p.x, p.y, p.z = (float(v) for v in matrix[:3, 3])
                o.x, o.y, o.z, o.w = (float(v) for v in q)
                self.publishers_by_id[tag].publish(output)
        except (ValueError, TypeError, cv2.error) as error:
            self.counts = dict.fromkeys(self.route, 0)
            if now - self.last_warning >= 2.:
                self.get_logger().warning(str(error))
                self.last_warning = now


def main(args=None):
    run_node(VisionNode, args)
