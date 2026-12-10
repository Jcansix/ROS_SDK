import cv2
import numpy as np

from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray, Int16

from grid_line_mission.tag_confirmation import TagConfirmation
from grid_line_mission.camera_calibration import load_camera_calibration
from grid_line_mission.detection_diagnostics import DetectionDiagnostics
from grid_line_mission.tag_pose import pose_vector


class AprilTagDetector(Node):
    """Detect stable tag36h11 IDs in a ROS image stream."""

    def __init__(self):
        super().__init__('apriltag_detector')
        self.image_topic = self.declare_parameter(
            'image_topic', '/image_raw').value
        self.tag_topic = self.declare_parameter(
            'tag_topic', '/grid/tag_id').value
        self.tag_pose_topic = self.declare_parameter(
            'tag_pose_topic', '/grid/tag_pose').value
        valid_ids = self.declare_parameter(
            'valid_tag_ids', list(range(10))).value
        confirm_frames = self.declare_parameter('confirm_frames', 3).value
        diagnostic_mode = self.declare_parameter('diagnostic_mode', False).value
        diagnostic_interval_sec = max(0.1, float(self.declare_parameter(
            'diagnostic_interval_sec', 1.0).value))
        self.tag_size_m = float(self.declare_parameter('tag_size_m', 0.05).value)
        camera_info_file = self.declare_parameter(
            'camera_info_file', '').value
        matrix_values = self.declare_parameter('camera_matrix', [
            302.9872197, 0.0, 305.9790068,
            0.0, 303.7793262, 203.8689593,
            0.0, 0.0, 1.0]).value
        distortion_values = self.declare_parameter('distortion_coefficients', [
            0.05972112273, -0.1346435185, 0.001054253329,
            -0.002846053374, 0.05233214159]).value

        if not hasattr(cv2, 'aruco'):
            raise RuntimeError(
                'OpenCV ArUco module is unavailable. Install python3-opencv.')
        if not hasattr(cv2.aruco, 'DICT_APRILTAG_36h11'):
            raise RuntimeError(
                'OpenCV does not support DICT_APRILTAG_36h11. '
                'Install OpenCV 4.7 or newer with the ArUco module.')

        self.bridge = CvBridge()
        if camera_info_file:
            try:
                self.camera_matrix, self.distortion_coefficients = load_camera_calibration(
                    camera_info_file)
            except (OSError, TypeError, ValueError) as error:
                raise RuntimeError(
                    f'failed to load camera_info_file {camera_info_file}: {error}') from error
        else:
            self.camera_matrix = np.array(
                matrix_values, dtype=np.float64).reshape(3, 3)
            self.distortion_coefficients = np.array(
                distortion_values, dtype=np.float64).reshape(-1, 1)
        self.confirmation = TagConfirmation(valid_ids, confirm_frames)
        self.diagnostic_mode = bool(diagnostic_mode)
        self.diagnostic_interval_sec = diagnostic_interval_sec
        self.diagnostics = DetectionDiagnostics()
        dictionary_id = cv2.aruco.DICT_APRILTAG_36h11
        self.dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        self.detector = self._create_detector()
        tag_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tag_publisher = self.create_publisher(Int16, self.tag_topic, tag_qos)
        self.tag_pose_publisher = self.create_publisher(
            Float64MultiArray, self.tag_pose_topic, tag_qos)
        self.image_subscription = self.create_subscription(
            Image, self.image_topic, self._image_callback, qos_profile_sensor_data)
        self.last_error_time = self.get_clock().now()
        self.last_diagnostic_time = self.get_clock().now()

        self.get_logger().info(
            f'AprilTag detector started: image={self.image_topic}, '
            f'tag_topic={self.tag_topic}, pose_topic={self.tag_pose_topic}, '
            f'tag_size_m={self.tag_size_m:.3f}, valid_ids={list(valid_ids)}, '
            f'confirm_frames={confirm_frames}, diagnostic_mode={self.diagnostic_mode}')

    def _create_detector(self):
        if hasattr(cv2.aruco, 'ArucoDetector'):
            parameters = cv2.aruco.DetectorParameters()
            return cv2.aruco.ArucoDetector(self.dictionary, parameters)
        return cv2.aruco.DetectorParameters_create()

    def _detect_tags(self, gray_image):
        if hasattr(cv2.aruco, 'ArucoDetector'):
            corners, ids, rejected = self.detector.detectMarkers(gray_image)
        else:
            corners, ids, rejected = cv2.aruco.detectMarkers(
                gray_image, self.dictionary, parameters=self.detector)
        if ids is None:
            return [], [], rejected
        return [int(tag_id) for tag_id in ids.flatten()], corners, rejected

    def _publish_pose(self, tag_id, corners):
        tag_half_size = self.tag_size_m / 2.0
        object_points = np.array([
            [-tag_half_size, tag_half_size, 0.0],
            [tag_half_size, tag_half_size, 0.0],
            [tag_half_size, -tag_half_size, 0.0],
            [-tag_half_size, -tag_half_size, 0.0],
        ], dtype=np.float64)
        image_points = corners.reshape(4, 2)
        solved, rotation, translation = cv2.solvePnP(
            object_points, image_points, self.camera_matrix,
            self.distortion_coefficients, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not solved:
            return
        pose = Float64MultiArray()
        pose.data = pose_vector(tag_id, translation.flatten(), rotation.flatten())
        self.tag_pose_publisher.publish(pose)

    def _image_callback(self, image_message):
        try:
            image = self.bridge.imgmsg_to_cv2(
                image_message, desired_encoding='bgr8')
            gray_image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            detected_ids, detected_corners, rejected_corners = self._detect_tags(gray_image)
            confirmed_id = self.confirmation.observe(detected_ids)
            stable_id = self.confirmation.stable_tag_id()
        except Exception as error:
            now = self.get_clock().now()
            if (now - self.last_error_time).nanoseconds > 2000000000:
                self.get_logger().error(f'AprilTag image processing failed: {error}')
                self.last_error_time = now
            return

        self._publish_diagnostics(
            image.shape, detected_ids, detected_corners, len(rejected_corners))

        if confirmed_id is not None:
            message = Int16()
            message.data = confirmed_id
            self.tag_publisher.publish(message)
            for tag_id, corners in zip(detected_ids, detected_corners):
                if tag_id == confirmed_id:
                    self._publish_pose(tag_id, corners)
                    break
            self.get_logger().info(f'confirmed AprilTag ID {confirmed_id}')

        if stable_id is not None and confirmed_id is None:
            for tag_id, corners in zip(detected_ids, detected_corners):
                if tag_id == stable_id:
                    self._publish_pose(tag_id, corners)
                    break

    def _publish_diagnostics(self, image_shape, detected_ids, detected_corners,
                             rejected_count):
        if not self.diagnostic_mode:
            return
        confirmation = self.confirmation.debug_state()
        self.diagnostics.observe(
            image_shape=image_shape,
            detected_ids=detected_ids,
            detected_corners=detected_corners,
            rejected_count=rejected_count,
            candidate_id=confirmation['candidate_id'],
            candidate_count=confirmation['candidate_count'],
            stable_id=confirmation['stable_id'])
        now = self.get_clock().now()
        elapsed = (now - self.last_diagnostic_time).nanoseconds / 1e9
        if elapsed < self.diagnostic_interval_sec:
            return
        summary = self.diagnostics.summary()
        tag_summary = ', '.join(
            f'{tag_id}:{summary["tag_frames"][tag_id]}f/{summary["tag_side_px"][tag_id]:.1f}px'
            for tag_id in sorted(summary['tag_frames'])) or 'none'
        self.get_logger().info(
            f'diagnostic: image={summary["image_size"]}, frames={summary["frames"]}, '
            f'rejected={summary["rejected_candidates"]}, tags={tag_summary}, '
            f'candidate={summary["candidate_id"]}/{summary["candidate_count"]}, '
            f'stable={summary["stable_id"]}')
        self.diagnostics.reset()
        self.last_diagnostic_time = now


def main(args=None):
    rclpy.init(args=args)
    node = AprilTagDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
