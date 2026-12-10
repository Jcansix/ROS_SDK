import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray, Int16, Int16MultiArray, String

from grid_line_mission.pose_correction import (
    load_tag_reference,
    yaw_error_from_tag_pose,
)
from grid_line_mission.two_point_cycle_logic import TwoPointCycleLogic
from grid_line_mission.turn_control import angle_delta, yaw_from_quaternion


class TwoPointCycleMission(Node):
    """Forward line-following cycle with odometry-controlled endpoint turns."""

    def __init__(self):
        super().__init__('two_point_cycle_mission')
        tag_topic = self.declare_parameter('tag_topic', '/grid/tag_id').value
        pose_topic = self.declare_parameter('pose_topic', '/grid/tag_pose').value
        imu_topic = self.declare_parameter('imu_topic', '/imu/data').value
        line_topic = self.declare_parameter('line_topic', '/em_line').value
        follow_enable_topic = self.declare_parameter(
            'follow_enable_topic', '/em_line_follow_enable').value
        cmd_vel_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel').value
        status_topic = self.declare_parameter(
            'status_topic', '/grid/two_point_cycle_status').value
        tag_a_id = self.declare_parameter('tag_a_id', 0).value
        tag_b_id = self.declare_parameter('tag_b_id', 1).value
        self.turn_speed = abs(float(self.declare_parameter(
            'turn_speed_rad_s', 0.18).value))
        self.turn_tolerance = abs(float(self.declare_parameter(
            'turn_tolerance_rad', 0.087).value))
        self.turn_timeout_sec = max(1.0, float(self.declare_parameter(
            'turn_timeout_sec', 25.0).value))
        self.line_confirm_count = max(1, int(self.declare_parameter(
            'line_confirm_count', 3).value))

        self.logic = TwoPointCycleLogic(int(tag_a_id), int(tag_b_id))
        default_reference_dir = Path(get_package_share_directory(
            'grid_line_mission')) / 'config'
        configured_reference_dir = self.declare_parameter(
            'reference_dir', '').value
        reference_dir = (Path(configured_reference_dir).expanduser()
                         if configured_reference_dir else default_reference_dir)
        tag_a_reference_file = self.declare_parameter(
            'tag_a_reference_file', '').value
        tag_b_reference_file = self.declare_parameter(
            'tag_b_reference_file', '').value
        self.pose_tolerance = math.radians(abs(float(self.declare_parameter(
            'pose_yaw_tolerance_deg', 5.0).value)))
        self.pose_max_error = math.radians(abs(float(self.declare_parameter(
            'pose_max_error_deg', 20.0).value)))
        self.pose_correction_speed = abs(float(self.declare_parameter(
            'pose_correction_speed_rad_s', 0.10).value))
        self.pose_correction_kp = abs(float(self.declare_parameter(
            'pose_correction_kp', 0.8).value))
        self.pose_confirm_count = max(1, int(self.declare_parameter(
            'pose_confirm_count', 3).value))
        self.pose_max_age_sec = max(0.1, float(self.declare_parameter(
            'pose_max_age_sec', 0.5).value))
        self.pose_correction_timeout_sec = max(1.0, float(
            self.declare_parameter('pose_correction_timeout_sec', 8.0).value))
        try:
            self.references = {
                int(tag_a_id): load_tag_reference(
                    tag_a_reference_file or reference_dir / f'tag_{int(tag_a_id)}_reference.yaml',
                    int(tag_a_id)),
                int(tag_b_id): load_tag_reference(
                    tag_b_reference_file or reference_dir / f'tag_{int(tag_b_id)}_reference.yaml',
                    int(tag_b_id)),
            }
        except (OSError, TypeError, ValueError) as error:
            raise RuntimeError(f'failed to load Tag reference pose: {error}') from error
        self.current_yaw = None
        self.previous_yaw = None
        self.accumulated_turn = 0.0
        self.turn_start_time = None
        self.line_count = 0
        self.error_state = False
        self.latest_tag_pose = None
        self.latest_tag_pose_time = None
        self.correction_start_time = None
        self.correction_good_count = 0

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
        self.pose_subscription = self.create_subscription(
            Float64MultiArray, pose_topic, self._pose_callback, durable_qos)
        self.imu_subscription = self.create_subscription(
            Imu, imu_topic, self._imu_callback, 20)
        self.line_subscription = self.create_subscription(
            Int16MultiArray, line_topic, self._line_callback, 20)
        self.control_timer = self.create_timer(0.05, self._control)

        self._disable_follower_and_stop('WAIT_START')
        self.get_logger().info(
            f'two-point pose-corrected cycle ready: Tag {self.logic.tag_a_id} '
            f'<-> Tag {self.logic.tag_b_id}; references loaded')

    def _tag_callback(self, message):
        if self.error_state:
            return
        event = self.logic.observe_tag(message.data)
        if event == 'START_FOLLOWING':
            self._set_follower_enabled(True)
            self._publish_status(f'FOLLOWING_TO_{self.logic.expected_tag_id}')
            self.get_logger().info(
                f'Tag {message.data} confirmed; following toward '
                f'Tag {self.logic.expected_tag_id}')
        elif event == 'START_TURN':
            self._begin_turn(message.data)
        elif event == 'START_CORRECTION':
            self._begin_correction(message.data)

    def _pose_callback(self, message):
        if len(message.data) != 7:
            return
        tag_id = int(round(message.data[0]))
        if tag_id not in self.references:
            return
        self.latest_tag_pose = [float(value) for value in message.data]
        self.latest_tag_pose_time = self.get_clock().now()

    def _imu_callback(self, message):
        q = message.orientation
        if q.x == 0.0 and q.y == 0.0 and q.z == 0.0 and q.w == 0.0:
            return
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.current_yaw = yaw
        if self.logic.state == TwoPointCycleLogic.TURNING:
            if self.previous_yaw is not None:
                self.accumulated_turn += angle_delta(yaw, self.previous_yaw)
            self.previous_yaw = yaw

    def _line_callback(self, message):
        if not message.data or message.data[0] == 0:
            self.line_count = 0
        else:
            self.line_count += 1

    def _begin_turn(self, tag_id):
        self._disable_follower_and_stop(f'TURNING_AT_{tag_id}')
        if self.current_yaw is None:
            self._enter_error('no IMU yaw received; cannot turn safely')
            return
        self.previous_yaw = self.current_yaw
        self.accumulated_turn = 0.0
        self.turn_start_time = self.get_clock().now()
        self.get_logger().info(f'Tag {tag_id} confirmed; starting 180-degree turn')

    def _control(self):
        if self.error_state:
            return
        if self.logic.state == TwoPointCycleLogic.WAIT_LINE:
            self._line_ready_control()
            return
        if self.logic.state == TwoPointCycleLogic.CORRECTING:
            self._pose_correction_control()
            return
        if self.logic.state != TwoPointCycleLogic.TURNING:
            return
        if self.turn_start_time is None:
            return
        elapsed = (self.get_clock().now() - self.turn_start_time).nanoseconds / 1e9
        if elapsed > self.turn_timeout_sec:
            self._enter_error('180-degree turn timed out; vehicle stopped')
            return
        if abs(self.accumulated_turn) >= math.pi - self.turn_tolerance:
            self._publish_stop()
            self.logic.finish_turn()
            self.turn_start_time = None
            self.line_count = 0
            self._publish_status('WAIT_LINE')
            self.get_logger().info('turn complete; waiting for electromagnetic line')
            return
        command = Twist()
        command.angular.z = -self.turn_speed
        self.cmd_vel_publisher.publish(command)

    def _begin_correction(self, tag_id):
        self._disable_follower_and_stop(f'CORRECTING_AT_{tag_id}')
        # Do not reuse a pose from the previous endpoint or previous cycle.
        self.latest_tag_pose = None
        self.latest_tag_pose_time = None
        self.correction_start_time = self.get_clock().now()
        self.correction_good_count = 0
        self.get_logger().info(
            f'Tag {tag_id} confirmed; starting pose correction '
            f'(tolerance {math.degrees(self.pose_tolerance):.1f} deg)')

    def _pose_correction_control(self):
        if self.correction_start_time is None:
            return
        now = self.get_clock().now()
        elapsed = (now - self.correction_start_time).nanoseconds / 1e9
        if elapsed > self.pose_correction_timeout_sec:
            self._enter_error('Tag pose correction timed out; vehicle stopped')
            return
        if self.latest_tag_pose is None or self.latest_tag_pose_time is None:
            self._publish_stop()
            return
        pose_age = (now - self.latest_tag_pose_time).nanoseconds / 1e9
        if pose_age > self.pose_max_age_sec:
            self._publish_stop()
            return
        tag_id = int(round(self.latest_tag_pose[0]))
        if tag_id != self.logic.turning_at_tag_id:
            self._publish_stop()
            return
        try:
            error = yaw_error_from_tag_pose(
                self.latest_tag_pose, self.references[tag_id])
        except (KeyError, ValueError, TypeError) as conversion_error:
            self._enter_error(f'invalid Tag pose for correction: {conversion_error}')
            return
        absolute_error = abs(error)
        if absolute_error > self.pose_max_error:
            self._enter_error(
                f'Tag pose yaw error {math.degrees(absolute_error):.1f} deg '
                f'exceeds limit; vehicle stopped')
            return
        if absolute_error <= self.pose_tolerance:
            self._publish_stop()
            self.correction_good_count += 1
            if self.correction_good_count < self.pose_confirm_count:
                return
            self.correction_start_time = None
            self.correction_good_count = 0
            self.logic.finish_correction()
            self.get_logger().info(
                f'Tag {tag_id} pose correction complete; starting 180-degree turn')
            self._begin_turn(tag_id)
            return
        self.correction_good_count = 0
        command = Twist()
        command.angular.z = max(
            -self.pose_correction_speed,
            min(self.pose_correction_speed, self.pose_correction_kp * error))
        self.cmd_vel_publisher.publish(command)

    def _line_ready_control(self):
        if self.logic.state != TwoPointCycleLogic.WAIT_LINE:
            return
        if self.line_count >= self.line_confirm_count:
            event = self.logic.observe_line(True)
            if event == 'RESUME_FOLLOWING':
                self._set_follower_enabled(True)
                self._publish_status(f'FOLLOWING_TO_{self.logic.expected_tag_id}')
                self.get_logger().info(
                    f'line reacquired; following toward Tag '
                    f'{self.logic.expected_tag_id}')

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

    def _enter_error(self, message):
        self.error_state = True
        self._disable_follower_and_stop('ERROR')
        self.get_logger().error(message)

    def destroy_node(self):
        self._disable_follower_and_stop('STOPPED')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TwoPointCycleMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
