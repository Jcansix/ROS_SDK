"""Check that a busy vision subscriber resumes with the newest camera frame."""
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
class RosVisionQueueTests(unittest.TestCase):
    def test_camera_backlog_processes_newest_frame_first(self):
        import numpy as np
        from cv_bridge import CvBridge
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        from tag_distance_mission.vision_node import VisionNode

        calibration = dict(
            calibration_verified=True, tag_size_m=.05, image_width=640,
            image_height=480, camera_frame='camera', base_from_camera=np.eye(4).tolist(),
            camera_matrix=[400., 0., 320., 0., 400., 240., 0., 0., 1.],
            distortion_coefficients=[0.] * 5, stations={})
        topic = f'/vision_queue_test_{os.getpid()}/image'
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'calibration.yaml'
            path.write_text(yaml.safe_dump(calibration), encoding='utf-8')
            rclpy.init(args=['--ros-args', '-p', f'references_file:={path}',
                            '-p', f'image_topic:={topic}'])
            vision = sender = None
            try:
                vision = VisionNode()
                sender = Node('vision_queue_test_sender')
                publisher = sender.create_publisher(Image, topic, qos_profile_sensor_data)
                deadline = time.monotonic() + 5.
                while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                    rclpy.spin_once(sender, timeout_sec=.05)
                self.assertGreater(publisher.get_subscription_count(), 0)

                # The consumer is deliberately busy while fresh frames arrive.
                # No motor topics or services are used by this test.
                image = CvBridge().cv2_to_imgmsg(np.full((480, 640), 255, np.uint8), 'mono8')
                image.header.frame_id = 'camera'
                for _ in range(8):
                    image.header.stamp = sender.get_clock().now().to_msg()
                    publisher.publish(image)
                    time.sleep(.02)
                newest = image.header.stamp.sec + image.header.stamp.nanosec * 1e-9
                time.sleep(.05)
                deadline = time.monotonic() + 2.
                while vision.last_stamp == 0. and time.monotonic() < deadline:
                    rclpy.spin_once(vision, timeout_sec=.05)
                self.assertEqual(vision.last_stamp, newest,
                                 'queued older frames add avoidable pose latency')
            finally:
                if vision is not None:
                    vision.destroy_node()
                if sender is not None:
                    sender.destroy_node()
                rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
