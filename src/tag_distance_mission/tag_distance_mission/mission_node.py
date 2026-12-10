from dataclasses import fields
import json
import math
import time

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from em_line_sensor.msg import EmLinePair

from tag_distance_mission.control import Controller, Settings
from tag_distance_mission.geometry import pose_matrix, station_offset
from tag_distance_mission.references import load_calibration, station_matrix, yaml
from tag_distance_mission.teaching import CALIBRATION_KEYS
from tag_distance_mission.ros_support import matrix_from_message, run_node, seconds
from tag_distance_mission.reflector import (
    LAYOUT_KEYS, layout_parameters, reference_stations, reflector_offset, reflector_taught_offset, validate_layout,
)


class MissionNode(Node):
    def __init__(self):
        super().__init__('tag_distance_mission')
        defaults = Settings()
        values = {}
        for field in fields(Settings):
            value = getattr(defaults, field.name)
            values[field.name] = self.declare_parameter(
                field.name, list(value) if field.name == 'route' else value).value
        values['route'] = tuple(values['route'])
        settings = Settings(**values)
        self.layout = layout_parameters(vars(settings))
        self.references_file = self.declare_parameter('references_file', '').value
        self.calibration = load_calibration(
            self.references_file,
            reference_stations(settings.route, settings.reference_mode))
        validate_layout(self.calibration, settings.route, self.layout)
        point = None
        if settings.reference_mode == 'reflector_next_tag':
            point = (self.calibration['base_from_camera'][0][3] + settings.reflector_camera_x_m,
                     self.calibration['base_from_camera'][1][3] + settings.reflector_camera_y_m)
        self.controller = Controller(settings, point_in_base=point)
        self.capture_heartbeat_at = -math.inf
        self.capture_heartbeat_sub = self.create_subscription(
            String, '/distance/capture/heartbeat', self.capture_heartbeat, 10)
        self.capture_ack_sub = self.create_subscription(
            String, '/distance/capture/complete', self.capture_complete, 10)
        self.cmd_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel').value
        self.cmd = self.create_publisher(Twist, self.cmd_topic, 10)
        self.status = self.create_publisher(String, '/distance/status', 10)
        self.odom_frames = None
        self.odom_sub = self.create_subscription(
            Odometry, self.declare_parameter('odom_topic', '/odom').value,
            self.odom_callback, qos_profile_sensor_data)
        self.line_pair_sub = self.create_subscription(
            EmLinePair, self.declare_parameter('line_pair_topic', '/em_line_pair').value,
            self.line_pair_callback, qos_profile_sensor_data)
        self.front_follow_sub = self.create_subscription(
            Twist, self.declare_parameter(
                'front_follow_topic', '/distance/follow_cmd_front').value,
            self.front_follow_callback, 10)
        self.rear_follow_sub = self.create_subscription(
            Twist, self.declare_parameter(
                'rear_follow_topic', '/distance/follow_cmd_rear').value,
            self.rear_follow_callback, 10)
        self.pose_subs = [self.create_subscription(
            PoseStamped, f'/distance/tag_{tag}/pose',
            lambda msg, tag_id=tag: self.pose_callback(tag_id, msg), 10) for tag in settings.route]
        self.start_service = self.create_service(Trigger, '/distance/start', self.start_callback)
        self.stop_service = self.create_service(Trigger, '/distance/stop', self.stop_callback)
        self.reset_service = self.create_service(Trigger, '/distance/reset', self.reset_callback)
        self.reload_service = self.create_service(
            Trigger, '/distance/reload_references', self.reload_references_callback)
        self.timer = self.create_timer(.05, self.control)
        self.last_status = -math.inf
        self.last_state = None
        self.last_graph_check = -math.inf
        self.cmd.publish(Twist())
        self.get_logger().info('Ready in IDLE; /distance/start explicitly starts motion')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def capture_heartbeat(self, message):
        if message.data == self.controller.capture_run_id:
            self.capture_heartbeat_at = time.monotonic()

    def capture_complete(self, message):
        if not self.controller.config.external_capture:
            return
        try:
            if time.monotonic()-self.capture_heartbeat_at > 3.:
                raise ValueError('capture coordinator heartbeat expired')
            try:
                payload = json.loads(message.data)
            except (TypeError, json.JSONDecodeError):
                payload = {'token': message.data, 'final': False}
            if not isinstance(payload, dict):
                raise ValueError('capture acknowledgement must be a JSON object')
            self.controller.acknowledge_capture(payload.get('token'), payload.get('final', False))
        except ValueError as error:
            self.get_logger().warning(str(error))

    def odom_callback(self, message):
        stamp = seconds(message.header.stamp)
        if stamp <= 0 or not 0 <= self.now() - stamp <= self.controller.config.sensor_timeout_sec:
            return
        frames = (message.header.frame_id, message.child_frame_id)
        if not all(frames) or (self.odom_frames is not None and frames != self.odom_frames):
            self.controller.invalidate_odometry('odometry coordinate frames missing or changed')
            return
        self.odom_frames = frames
        try:
            q = message.pose.pose.orientation
            p = message.pose.pose.position
            matrix = pose_matrix([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
            p, velocity = message.pose.pose.position, message.twist.twist
            self.controller.odometry(stamp, p.x, p.y,
                                     math.atan2(matrix[1, 0], matrix[0, 0]),
                                     math.hypot(velocity.linear.x, velocity.linear.y), velocity.angular.z)
        except (ValueError, TypeError):
            self.controller.invalidate_odometry('invalid odometry pose')

    def line_pair_callback(self, message):
        stamp = self.now()
        self.controller.line(stamp, message.front_detected, 'front',
                             error=(message.front_error if message.front_detected else None))
        self.controller.line(stamp, message.rear_detected, 'rear',
                             error=(message.rear_error if message.rear_detected else None))

    def front_follow_callback(self, message):
        self.controller.follow(self.now(), message.linear.x, message.angular.z, 'front')

    def rear_follow_callback(self, message):
        self.controller.follow(self.now(), message.linear.x, message.angular.z, 'rear')

    def pose_callback(self, tag, message):
        if tag != self.controller.observation_tag:
            return
        stamp = seconds(message.header.stamp)
        if (message.header.frame_id != self.calibration['camera_frame'] or stamp <= 0 or
                not 0 <= self.now()-stamp <= self.controller.config.pose_timeout_sec):
            return
        try:
            target = self.controller.expected_tag
            reference = station_matrix(self.calibration, target)
            current = matrix_from_message(message)
            if self.controller.config.use_taught_parking:
                offset = reflector_taught_offset(reference, current, self.calibration['base_from_camera'],
                                                 self.layout['reflector_camera_xy_m'])
            elif self.controller.config.reference_mode == 'reflector_next_tag':
                offset = reflector_offset(reference, current, self.calibration['base_from_camera'],
                                          self.layout['reflector_camera_xy_m'],
                                          self.layout['station_spacing_m'])
            else:
                offset = station_offset(reference, current, self.calibration['base_from_camera'])
            self.controller.pose(stamp, target, *offset)
        except (ValueError, TypeError):
            return

    def start_callback(self, request, response):
        now = self.now()
        try:
            cfg = self.controller.config
            if cfg.external_capture and time.monotonic()-self.capture_heartbeat_at > 3.:
                raise ValueError('start from the local capture coordinator; heartbeat required')
            for sample in (self.controller.odom, self.controller.active_line_sample(),
                           self.controller.active_follow_sample()):
                if sample is None or not 0 <= now - sample[0] <= cfg.sensor_timeout_sec:
                    raise ValueError('wait for fresh odometry, electromagnetic line and follower data')
            if self.count_publishers(self.cmd.topic_name) != 1:
                raise ValueError('another publisher is connected to the final cmd_vel topic')
            self.controller.start(now)
            response.success = True
            response.message = f'Starting; acquiring a stationary Tag {self.controller.expected_tag} reference'
        except ValueError as error:
            response.success, response.message = False, str(error)
        return response

    def stop_callback(self, request, response):
        self.controller.abort('operator stop')
        self.cmd.publish(Twist())
        response.success, response.message = True, 'Stopped; wait until stationary, then call /distance/reset'
        return response

    def reset_callback(self, request, response):
        try:
            if self.count_publishers(self.cmd.topic_name) != 1:
                raise ValueError('another publisher is connected to the final cmd_vel topic')
            self.controller.reset(self.now())
            self.control()  # Publish zero velocity and the new IDLE status now.
            response.success = True
            response.message = (
                f'Reset to IDLE; place vehicle at Tag {self.controller.expected_tag}, '
                'then call /distance/start')
        except ValueError as error:
            response.success, response.message = False, str(error)
        return response

    def reload_references_callback(self, request, response):
        """Reload station poses only, at standstill, without authorizing motion."""
        try:
            if self.controller.state not in ('IDLE', 'DONE', 'ERROR'):
                raise ValueError('stop the active task before reloading references')
            if self.count_publishers(self.cmd.topic_name) != 1:
                raise ValueError('another publisher is connected to the final cmd_vel topic')
            cfg = self.controller.config
            references_file = self.get_parameter('references_file').value
            updated = load_calibration(references_file,
                                       reference_stations(cfg.route, cfg.reference_mode))
            validate_layout(updated, cfg.route, self.layout)
            for key in CALIBRATION_KEYS + LAYOUT_KEYS:
                if updated.get(key) != self.calibration.get(key):
                    raise ValueError(f'camera/layout setting changed: {key}; restart the full environment')
            # reset verifies fresh stationary odometry before discarding any
            # controller state; a validation failure leaves old data in place.
            self.controller.reset(self.now())
            self.calibration = updated
            self.references_file = references_file
            self.control()
            response.success = True
            response.message = 'Station references reloaded; IDLE at route start; no motion started'
        except (ValueError, TypeError, KeyError, OSError, yaml.YAMLError) as error:
            response.success, response.message = False, str(error)
        return response

    def control(self):
        now = self.now()
        if (self.controller.config.external_capture and
                self.controller.state not in ('IDLE', 'DONE', 'ERROR') and
                time.monotonic()-self.capture_heartbeat_at > 3.):
            self.controller.abort('local capture coordinator disconnected')
        if now - self.last_graph_check >= 1.:
            self.last_graph_check = now
            if self.controller.state not in ('IDLE', 'DONE', 'ERROR') and self.count_publishers(self.cmd.topic_name) != 1:
                self.controller.abort('another cmd_vel publisher appeared')
        velocity, angular = self.controller.step(now)
        command = Twist()
        command.linear.x, command.angular.z = velocity, angular
        self.cmd.publish(command)
        if self.last_state != self.controller.state or now-self.last_status >= .5:
            payload = json.dumps(self.controller.status(), allow_nan=False)
            self.status.publish(String(data=payload))
            if self.last_state != self.controller.state:
                self.get_logger().info(payload)
            self.last_state = self.controller.state
            self.last_status = now

    def destroy_node(self):
        if hasattr(self, 'cmd') and self.context.ok():
            self.cmd.publish(Twist())
            self.cmd.wait_for_all_acked(Duration(seconds=.2))
        super().destroy_node()


def main(args=None):
    run_node(MissionNode, args)
