"""Teach one surveyed station without publishing any motor commands."""
from pathlib import Path
import json
import math
import time

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int16MultiArray, String
from ament_index_python.packages import get_package_share_directory

from tag_distance_mission.references import load_calibration, PoseWindow
from tag_distance_mission.ros_support import matrix_from_message, run_node, seconds
from tag_distance_mission.teaching import save_station_reference
from tag_distance_mission.reflector import reflector_offset
from tag_distance_mission.route import load_mission_parameters


class RecordNode(Node):
    def __init__(self):
        super().__init__('distance_record_station')
        self.path = Path(self.declare_parameter('references_file', '').value).expanduser()
        self.document = load_calibration(str(self.path))
        mission_file = Path(get_package_share_directory('tag_distance_mission')) / 'config/mission.yaml'
        default_tolerance = float(load_mission_parameters(mission_file).get('station_tolerance_m', .05))
        self.station_tolerance_m = float(self.declare_parameter(
            'station_tolerance_m', default_tolerance).value)
        if not math.isfinite(self.station_tolerance_m) or self.station_tolerance_m <= 0:
            raise ValueError('station_tolerance_m must be positive and finite')
        self.tag = int(self.declare_parameter('tag_id', 0).value)
        self.observation_tag = int(self.declare_parameter('observation_tag_id', self.tag).value)
        if self.document.get('reference_mode') == 'reflector_next_tag' and self.observation_tag == self.tag:
            raise ValueError('角反模式必须指定 observation_tag_id；推荐使用 distance_teach 向导')
        self.overwrite = self.declare_parameter('overwrite', False).value
        stations = self.document.get('stations') or {}
        if (str(self.tag) in stations or self.tag in stations) and not self.overwrite:
            raise ValueError('station already recorded; use overwrite:=true intentionally')
        self.window = PoseWindow(int(self.declare_parameter('sample_count', 30).value))
        self.still_since = None
        self.last_odom = 0.
        self.last_pose = 0.
        self.started_at = self.now()
        self.started_monotonic = time.monotonic()
        self.timeout_sec = float(self.declare_parameter('timeout_sec', 120.).value)
        if not math.isfinite(self.timeout_sec) or self.timeout_sec <= 0:
            raise ValueError('timeout_sec must be positive and finite')
        self.require_line = self.declare_parameter('require_line', True).value
        self.last_line = 0.
        self.detected_line = False
        self.command_blocked = False
        self.mission_blocked = False
        self.last_status = 0.
        self.capture_after = self.started_at
        self.pose_problem = ''
        self.last_diagnostic = -float('inf')
        self.finished = False
        self.odom_sub = self.create_subscription(
            Odometry, self.declare_parameter('odom_topic', '/odom').value,
            self.odom_callback, qos_profile_sensor_data)
        self.pose_sub = self.create_subscription(
            PoseStamped, f'/distance/tag_{self.observation_tag}/pose', self.pose_callback, 10)
        self.line_sub = self.create_subscription(
            Int16MultiArray, self.declare_parameter('line_topic', '/em_line').value,
            self.line_callback, qos_profile_sensor_data)
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.status_sub = self.create_subscription(String, '/distance/status', self.status_callback, 10)
        self.timer = self.create_timer(.2, self.watchdog)
        self.get_logger().info(f'Teaching target Tag {self.tag} using observation Tag '
                               f'{self.observation_tag}: vehicle must be aligned and stationary')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def invalidate(self, reset_still=False):
        self.window.reset()
        self.capture_after = self.now()
        if reset_still:
            self.still_since = None

    def line_callback(self, message):
        self.last_line = self.now()
        self.detected_line = len(message.data) >= 7 and message.data[0] != 0
        if self.require_line and not self.detected_line:
            self.invalidate()

    def cmd_callback(self, message):
        values = (message.linear.x, message.linear.y, message.angular.z)
        self.command_blocked = any(not math.isfinite(v) or abs(v) > 1e-6 for v in values)
        if self.command_blocked:
            self.invalidate(reset_still=True)

    def status_callback(self, message):
        self.last_status = self.now()
        try:
            state = json.loads(message.data)['state']
        except (ValueError, KeyError, TypeError):
            state = None
        self.mission_blocked = state not in ('IDLE', 'DONE', 'ERROR')
        if self.mission_blocked:
            self.invalidate(reset_still=True)

    def blocked_reason(self):
        now = self.now()
        if self.command_blocked or self.mission_blocked:
            return '任务仍在执行或收到非零速度指令；请先停止运动任务'
        if (self.count_publishers(self.status_sub.topic_name) > 0 and
                not 0 <= now-self.last_status <= 1.5):
            return '等待任务状态，确认任务已停止'
        if not 0 <= now-self.last_odom <= .3:
            return '等待新鲜里程计 /odom'
        if self.require_line and (not 0 <= now-self.last_line <= .3 or not self.detected_line):
            return '等待有效电磁线；请检查通电和传感器位置'
        if self.still_since is None or self.last_odom-self.still_since < .5:
            return '等待车辆连续停稳 0.5 秒'
        return ''

    def odom_callback(self, message):
        stamp = seconds(message.header.stamp)
        if not math.isfinite(stamp) or not 0 <= self.now()-stamp <= .3:
            self.invalidate(reset_still=True)
            return
        if stamp <= self.last_odom:
            return
        v = message.twist.twist
        speed = math.hypot(v.linear.x, v.linear.y)
        angular = v.angular.z
        if (not math.isfinite(speed) or not math.isfinite(angular) or
                speed > .005 or abs(angular) > .02 or stamp-self.last_odom > .3):
            self.invalidate(reset_still=True)
        elif self.still_since is None:
            self.still_since = stamp
        self.last_odom = stamp

    def pose_callback(self, message):
        now = self.now()
        stamp = seconds(message.header.stamp)
        if self.finished:
            return
        if self.blocked_reason():
            self.invalidate()
            return
        if (stamp <= self.capture_after or stamp < self.still_since+.5 or
                not 0 <= now-stamp <= .5):
            self.pose_problem = 'Tag 图像时间戳不满足新鲜度要求'
            return
        if message.header.frame_id != self.document['camera_frame']:
            self.pose_problem = 'Tag 图像坐标系与相机标定不一致'
            self.invalidate()
            return
        self.last_pose = now
        self.pose_problem = ''
        try:
            result = self.window.add(stamp, matrix_from_message(message))
        except (TypeError, ValueError):
            self.invalidate()
            self.pose_problem = 'Tag 位姿无效，等待有效观测'
            return
        if result is None:
            if len(self.window.samples) >= self.window.count:
                self.pose_problem = 'Tag 位姿波动较大；保持车辆静止并检查反光'
            return
        if self.document.get('reference_mode') == 'reflector_next_tag':
            forward, lateral, _ = reflector_offset(
                result, result, self.document['base_from_camera'],
                self.document['reflector_camera_xy_m'], self.document['station_spacing_m'])
            if math.hypot(forward, lateral) > self.station_tolerance_m:
                raise ValueError(f'角反参考与目标中心偏差约 {math.hypot(forward, lateral):.3f} m，'
                                 f'超过{self.station_tolerance_m*100:g}cm；检查角反对齐、相机标定和Tag尺寸')
        backup = save_station_reference(self.path, self.document, self.tag, result,
                                        self.window.count, stamp, overwrite=self.overwrite,
                                        observation_tag_id=self.observation_tag)
        self.finished = True
        self.get_logger().info(f'Saved Tag {self.tag} reference to {self.path}')
        self.get_logger().info(f'Previous reference file backed up to {backup}')

    def watchdog(self):
        if self.finished:
            return
        reason = self.blocked_reason()
        if reason:
            self.invalidate(reset_still=not 0 <= self.now()-self.last_odom <= .3)
        elapsed = time.monotonic()-self.started_monotonic
        if elapsed > self.timeout_sec:
            raise RuntimeError('recording timed out: need fresh odometry and stable visible Tag')
        if elapsed-self.last_diagnostic >= 2.:
            detail = reason or self.pose_problem
            if not detail and self.now()-self.last_pose > .5:
                detail = f'等待清晰可见的观测 Tag {self.observation_tag}（角反目标 {self.tag}）'
            self.get_logger().info(f'Tag {self.tag}: {len(self.window.samples)}/{self.window.count} '
                                   f'帧；{detail or "正在采集"}')
            self.last_diagnostic = elapsed


def main(args=None):
    run_node(RecordNode, args, finished=lambda node: node.finished)
