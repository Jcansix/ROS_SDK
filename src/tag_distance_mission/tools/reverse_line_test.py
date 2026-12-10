#!/usr/bin/env python3
"""Bounded, explicitly started rear-line test. No AprilTag or mission dependency."""
import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from em_line_sensor.msg import EmLinePair
from tag_distance_mission.control import ReverseHeadingAssist, Settings
import yaml


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


class ReverseTest(Node):
    def __init__(self, args, offset, folder):
        super().__init__('reverse_line_test')
        self.args, self.offset = args, offset
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10) if args.run else None
        self.line = self.odom = None
        self.line_at = self.odom_at = -math.inf
        self.sequence = None
        self.active = False
        self.owns_command = False
        self.progress = self.path = self.turn = 0.
        self.reason = None
        self.stationary_since = None
        self.started = None
        self.heading_assist = ReverseHeadingAssist(
            args.center_gain, args.front_heading_gain,
            args.yaw_damping, args.yaw_filter_sec)
        self.center_offset = 0.
        self.heading_drift = 0.
        self.guidance_correction = 0.
        self.damping_correction = 0.
        self.heading_correction = 0.
        self.last_control = time.monotonic()
        self.last_report = -math.inf
        self.file = (folder / 'samples.csv').open('w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['elapsed_s', 'state', 'sequence',
            'front_detected', 'front_error', 'front_position', 'front_sum', 'front_left', 'front_middle', 'front_right',
            'rear_detected', 'rear_error_raw', 'rear_position', 'rear_sum', 'rear_left', 'rear_middle', 'rear_right',
            'rear_error_corrected', 'front_heading_available', 'center_offset',
            'front_rear_drift', 'guidance_correction', 'filtered_yaw_rate',
            'damping_correction', 'front_heading_correction',
            'line_age_s', 'odom_age_s', 'reverse_distance_m', 'path_m',
            'odom_x', 'odom_y', 'odom_yaw', 'odom_vx', 'odom_vy', 'odom_wz', 'cmd_vx', 'cmd_wz'])
        self.line_sub = self.create_subscription(EmLinePair, '/em_line_pair', self.on_line, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)

    def on_line(self, m):
        if m.sequence == self.sequence:
            return
        self.sequence = m.sequence
        self.line, self.line_at = m, time.monotonic()
        self.heading_correction = self.heading_assist.update(
            (self.line_at, m.front_detected, m.front_error),
            (self.line_at, m.rear_detected, m.rear_error),
            self.odom[6] if self.odom is not None else 0.,
            stamp=self.line_at)
        self.center_offset = self.heading_assist.center_offset
        self.heading_drift = self.heading_assist.drift
        self.guidance_correction = self.heading_assist.guidance_correction
        self.damping_correction = self.heading_assist.damping_correction
        if self.active and not m.rear_detected:
            self.reason = 'rear electromagnetic line lost'
            self.publish(0., 0.)

    def on_odom(self, m):
        p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        stamp = m.header.stamp.sec + m.header.stamp.nanosec / 1e9
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        values = [p.x, p.y, q.x, q.y, q.z, q.w, v.linear.x, v.linear.y, v.angular.z, stamp]
        if (not all(math.isfinite(x) for x in values) or abs(norm-1.) > .05 or
                not 0 <= self.get_clock().now().nanoseconds/1e9-stamp <= .3):
            if self.active:
                self.reason = 'invalid or stale odometry'
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        current = (stamp, p.x, p.y, yaw, v.linear.x, v.linear.y, v.angular.z,
                   m.header.frame_id, m.child_frame_id)
        if self.odom:
            dt = stamp-self.odom[0]
            if dt <= 0:
                if dt < 0 and self.active:
                    self.reason = 'odometry clock moved backwards'
                return
            if self.active:
                dx, dy = p.x-self.odom[1], p.y-self.odom[2]
                dyaw = wrap(yaw-self.odom[3])
                if (dt > .3 or current[7:] != self.odom[7:] or
                        math.hypot(dx, dy) > .02+.3*dt or abs(dyaw) > .05+dt):
                    self.reason = 'odometry gap, frame change or discontinuity'
                    return
                heading = self.odom[3]+dyaw/2
                self.progress -= dx*math.cos(heading)+dy*math.sin(heading)
                self.path += math.hypot(dx, dy)
        now = time.monotonic()
        if math.hypot(v.linear.x, v.linear.y) <= .005 and abs(v.angular.z) <= .02:
            if self.stationary_since is None:
                self.stationary_since = now
        else:
            self.stationary_since = None
        self.odom, self.odom_at = current, now

    def publish(self, vx, wz):
        if self.pub is None:
            return
        msg = Twist()
        msg.linear.x, msg.angular.z = float(vx), float(wz)
        self.pub.publish(msg)

    def ready(self):
        now = time.monotonic()
        return (self.line is not None and self.line.rear_detected and self.odom is not None and
                all(self.odom[7:]) and now-self.line_at < .3 and now-self.odom_at < .3 and
                self.stationary_since is not None and now-self.stationary_since >= .5)

    def tick(self):
        now = time.monotonic()
        dt = now-self.last_control
        self.last_control = now
        vx = wz = 0.
        if self.count_publishers('/cmd_vel') != 1:
            self.reason = 'another /cmd_vel publisher is connected; stop the mission first'
        elif now-self.line_at > .3 or now-self.odom_at > .3:
            self.reason = 'electromagnetic or odometry data timed out'
        elif not self.line.rear_detected:
            self.reason = 'rear electromagnetic line lost'
        elif dt > .3:
            self.reason = 'control loop delayed'
        elif self.progress < -.02:
            self.reason = 'unexpected forward travel'
        elif now-self.started > self.args.distance/self.args.speed*3+10:
            self.reason = 'travel timeout'
        elif self.progress >= self.args.distance-.008:
            self.reason = 'distance reached'
        if self.reason is None:
            error = self.line.rear_error-self.offset
            follower_speed = .2*(1-.55*min(1., abs(error)/100.))
            remaining = self.args.distance-self.progress
            allowed = min(self.args.speed, max(.015, self.args.speed*remaining/.10))
            scale = min(1., allowed/follower_speed)
            heading_scale = max(scale, self.args.front_heading_min_scale)
            if self.heading_assist.available:
                desired = self.guidance_correction * heading_scale
                if (desired != 0. and
                        max(abs(self.center_offset), abs(self.heading_drift)) >=
                        self.args.turn_activation_error):
                    desired = math.copysign(
                        max(abs(desired), self.args.min_turn_radps),
                        desired)
                desired += self.damping_correction
            else:
                desired = (-.003 * error * scale +
                           self.damping_correction)
            desired = max(-.15, min(.15, desired))
            change = .3*min(dt, .1)
            self.turn += max(-change, min(change, desired-self.turn))
            vx, wz = -follower_speed*scale, self.turn
        self.publish(vx, wz)
        self.record(now, vx, wz)
        if now-self.last_report >= .5:
            self.file.flush()
            self.last_report = now
            print(f'distance={self.progress:.3f}/{self.args.distance:.3f} m  '
                  f'rear_raw={self.line.rear_error} corrected={self.line.rear_error-self.offset:+d} '
                  f'center={self.center_offset:+.1f} heading={self.heading_drift:+.1f} '
                  f'guidance={self.guidance_correction:+.3f} '
                  f'damping={self.damping_correction:+.3f} '
                  f'sum={self.line.rear_sum}  vx={vx:.3f} wz={wz:+.3f}', flush=True)

    def record(self, now, vx, wz):
        if self.line is None or self.odom is None:
            return
        m = self.line
        raw = [getattr(m, side+'_'+key) for side in ('front', 'rear')
               for key in ('detected', 'error', 'position', 'sum', 'left', 'middle', 'right')]
        self.writer.writerow([now-self.started, self.reason or ('REVERSING' if self.active else 'OBSERVE'), m.sequence,
            *raw, m.rear_error-self.offset, self.heading_assist.available,
            self.center_offset, self.heading_drift, self.guidance_correction,
            self.heading_assist.filtered_yaw_rate, self.damping_correction,
            self.heading_correction,
            now-self.line_at, now-self.odom_at,
            self.progress, self.path, *self.odom[1:7], vx, wz])


def main():
    parser = argparse.ArgumentParser(description='独立车尾巡线倒车测试；默认只采集，--run 才行驶。')
    parser.add_argument('--run', action='store_true', help='明确启动有限距离倒车')
    parser.add_argument('--speed', type=float, default=.05, help='倒车速度上限 m/s（0.015～0.2）')
    parser.add_argument('--distance', type=float, default=.5, help='倒车距离 m（0.1～8）')
    parser.add_argument('--observe-seconds', type=float, default=10.)
    parser.add_argument('--front-heading-gain', type=float,
                        default=Settings().reverse_front_heading_gain,
                        help='车头辅助航向修正增益 rad/s per error unit（0.0001～0.01）')
    parser.add_argument('--center-gain', type=float,
                        default=Settings().reverse_center_gain,
                        help='车体中心线横向修正增益 rad/s per error unit（0.0001～0.01）')
    parser.add_argument('--yaw-damping', type=float,
                        default=Settings().reverse_yaw_damping,
                        help='底盘实际角速度反馈阻尼（0～1）')
    parser.add_argument('--yaw-filter-sec', type=float,
                        default=Settings().reverse_heading_filter_sec,
                        help='角速度反馈低通时间常数 s（0.02～1）')
    parser.add_argument('--turn-activation-error', type=float,
                        default=Settings().reverse_turn_activation_error,
                        help='启用最小有效转向的误差阈值（0.1～100）')
    parser.add_argument('--min-turn-radps', type=float,
                        default=Settings().reverse_min_effective_angular_radps,
                        help='超过阈值后的最小有效转向角速度 rad/s（0.005～0.15）')
    parser.add_argument('--front-heading-min-scale', type=float,
                        default=Settings().reverse_heading_min_scale,
                        help='低速时车头辅助的最低比例（0.1～1.0）')
    parser.add_argument('--calibration', type=Path)
    parser.add_argument('--output', type=Path, default=Path.home()/'wheeltec_ros2/log/reverse_tests')
    args = parser.parse_args()
    if not (.015 <= args.speed <= .2 and .1 <= args.distance <= 8. and
            .0001 <= args.front_heading_gain <= .01 and
            .0001 <= args.center_gain <= .01 and
            0. <= args.yaw_damping <= 1. and
            .02 <= args.yaw_filter_sec <= 1. and
            .1 <= args.front_heading_min_scale <= 1. and
            .1 <= args.turn_activation_error <= 100. and
            .005 <= args.min_turn_radps <= .15 and
            math.isfinite(args.observe_seconds) and 0 < args.observe_seconds <= 600):
        parser.error('参数超出允许范围')
    if args.calibration is None:
        from ament_index_python.packages import get_package_share_directory
        args.calibration = Path(get_package_share_directory('tag_distance_mission'))/'config/rear_line_calibration.yaml'
    offset = yaml.safe_load(args.calibration.read_text())['distance_rear_line_follower']['ros__parameters']['error_offset']
    if type(offset) is not int or not -32768 <= offset <= 32767:
        parser.error('invalid calibration offset')
    folder = args.output/('reverse_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+str(time.time_ns()))
    folder.mkdir(parents=True)
    print(f'日志：{folder}\n车尾零点补偿：{offset}；增益放大应保持开启。', flush=True)
    rclpy.init()
    node = ReverseTest(args, offset, folder)
    result = 1
    try:
        # Discovery and stationary sensor acquisition, without taking control.
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if args.run:
            if node.count_publishers('/cmd_vel') != 1:
                raise RuntimeError('存在其他 /cmd_vel 发布者；请先停止任务程序，保留底盘和电磁采集')
            if not node.ready():
                raise RuntimeError('需要新鲜里程计、车尾检测到线且车辆停稳；未发出行驶指令')
            node.owns_command = True
            node.active = True
            node.heading_assist.reset()
            node.center_offset = 0.
            node.heading_drift = 0.
            node.guidance_correction = 0.
            node.damping_correction = 0.
            node.heading_correction = 0.
            node.started = node.last_control = time.monotonic()
            print('开始倒车；Ctrl+C 停车。', flush=True)
            while rclpy.ok() and node.reason is None:
                rclpy.spin_once(node, timeout_sec=.01)
                if time.monotonic()-node.last_control >= .05:
                    node.tick()
            result = 0 if node.reason == 'distance reached' else 1
        else:
            # Observe mode intentionally never publishes velocity.
            node.started = time.monotonic()
            print('只读模式，不发布速度；加 --run 才倒车。', flush=True)
            while time.monotonic()-node.started < args.observe_seconds:
                rclpy.spin_once(node, timeout_sec=.05)
                if time.monotonic()-node.last_control >= .05:
                    node.last_control = time.monotonic()
                    node.record(node.last_control, '', '')
                if node.line and time.monotonic()-node.last_report >= .5:
                    node.last_report = time.monotonic()
                    print(f'rear_raw={node.line.rear_error} corrected={node.line.rear_error-offset:+d} '
                          f'detected={node.line.rear_detected} sum={node.line.rear_sum}', flush=True)
            node.reason = 'observe only; no motion requested'
            result = 0
    except KeyboardInterrupt:
        node.reason = 'operator interrupt'
        result = 130
    except Exception as error:
        node.reason = str(error)
    finally:
        if node.owns_command and rclpy.ok():
            deadline = time.monotonic()+1.
            while time.monotonic() < deadline:
                node.publish(0., 0.)
                rclpy.spin_once(node, timeout_sec=.05)
                node.record(time.monotonic(), 0., 0.)
        summary = dict(reason=node.reason, reverse_distance_m=node.progress,
                       odometry_path_m=node.path, speed_limit=args.speed,
                       requested_distance=args.distance, error_offset=offset,
                       center_gain=args.center_gain,
                       front_heading_gain=args.front_heading_gain,
                       front_heading_min_scale=args.front_heading_min_scale,
                       yaw_damping=args.yaw_damping,
                       yaw_filter_sec=args.yaw_filter_sec,
                       turn_activation_error=args.turn_activation_error,
                       min_turn_radps=args.min_turn_radps,
                       mode='run' if args.run else 'observe',
                       stationary_at_exit=(time.monotonic()-node.odom_at < .3 and
                           node.stationary_since is not None and
                           time.monotonic()-node.stationary_since >= .5),
                       warning='Host clock may be incorrect; filenames use host time. Distance is odometry, not ground truth.')
        (folder/'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
        node.file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print(f'结束：{node.reason}\n日志：{folder}', flush=True)
    return result


if __name__ == '__main__':
    raise SystemExit(main())
