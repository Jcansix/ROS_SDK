#!/usr/bin/env python3
"""Static zero check with opt-in, confirmed station saves. Never commands motion."""
import argparse
import json
import math
from pathlib import Path
import statistics
import queue
import threading
import time


def read_operator_choice(node, rclpy):
    """Keep receiving standstill/pose updates while the operator reads results."""
    pending = queue.Queue(maxsize=1)

    def read():
        try:
            answer = input('\n确认角反已在准确停车点：s=重新采样并写入本站，r=重新验零，q/回车=不写退出：')
        except EOFError:
            answer = 'q'
        pending.put(answer.strip().lower())

    threading.Thread(target=read, daemon=True).start()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.05)
        try:
            return pending.get_nowait()
        except queue.Empty:
            pass
    return 'q'


def reload_running_references(node, rclpy, path):
    """Apply only to the matching running file; never call start or stop."""
    from rcl_interfaces.srv import GetParameters
    from std_srvs.srv import Trigger

    def request(client, message, applying=False):
        if not client.wait_for_service(timeout_sec=2.):
            raise RuntimeError('重载接口不可用，请更新或重启任务节点')
        future = client.call_async(message)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
        if not future.done() or future.result() is None:
            if applying:
                raise TimeoutError('未及时收到重载响应，任务可能已经应用新参考')
            raise RuntimeError('读取任务参数超时，未请求重载')
        return future.result()

    try:
        parameters = node.create_client(GetParameters, '/tag_distance_mission/get_parameters')
        query = GetParameters.Request()
        query.names = ['references_file']
        result = request(parameters, query)
        if (len(result.values) != 1 or
                Path(result.values[0].string_value).expanduser().resolve() != Path(path).expanduser().resolve()):
            raise RuntimeError('所写文件不是当前任务使用的参考文件，未重载任务')
        client = node.create_client(Trigger, '/distance/reload_references')
        result = request(client, Trigger.Request(), applying=True)
        if not result.success:
            raise RuntimeError(result.message)
        print('任务已重载新参考，处于IDLE；没有启动行驶。', flush=True)
        return ''
    except TimeoutError as error:
        print(f'参考文件已保存；重载结果尚未确认：{error}', flush=True)
        return str(error)
    except (RuntimeError, ValueError) as error:
        print(f'参考文件已保存，但自动重载未完成：{error}', flush=True)
        return str(error)


def main():
    parser = argparse.ArgumentParser(description='静态验零；默认只读，--write允许确认后保存本站。不会控制车辆行驶。')
    parser.add_argument('--target-tag', type=int, choices=range(1, 17), default=15,
                        help='角反对准的物理停车Tag，默认15；Tag0没有视觉参考')
    parser.add_argument('--samples', type=int, default=30)
    parser.add_argument('--timeout', type=float, default=60.)
    parser.add_argument('--write', action='store_true',
                        help='显示验零结果后，允许输入s确认重新采样、备份并更新当前站点')
    parser.add_argument('--references-file', type=Path, default=Path.home()/
                        'wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml')
    args = parser.parse_args()
    if args.samples < 3 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('samples至少3，timeout须为正数')

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from tag_distance_mission.references import load_calibration, station_matrix
    from tag_distance_mission.reflector import reflector_taught_offset
    from tag_distance_mission.ros_support import matrix_from_message, seconds
    from tag_distance_mission.zero_reference import commit_zero_reference, zero_observation

    calibration = load_calibration(str(args.references_file), (args.target_tag,))
    observation = zero_observation(calibration, args.target_tag)
    reference = station_matrix(calibration, args.target_tag)

    class ZeroProbe(Node):
        def __init__(self):
            super().__init__('distance_static_zero_check')
            self.state = None
            self.state_time = self.odom_time = self.command_time = -math.inf
            self.last_pose = -math.inf
            self.still_since = None
            self.command_zero = False
            self.samples = []
            self.capture_after = self.now()
            self.subscriptions_ = [
                self.create_subscription(String, '/distance/status', self.status_callback, 10),
                self.create_subscription(Twist, '/cmd_vel', self.command_callback, 10),
                self.create_subscription(Odometry, '/odom', self.odom_callback, qos_profile_sensor_data),
                self.create_subscription(PoseStamped, f'/distance/tag_{observation}/pose',
                                         self.pose_callback, 10),
            ]

        def reset_capture(self):
            self.samples.clear()
            self.last_pose = -math.inf
            self.capture_after = self.now()

        def now(self):
            return self.get_clock().now().nanoseconds / 1e9

        def status_callback(self, message):
            try:
                self.state = json.loads(message.data)['state']
                self.state_time = self.now()
            except (ValueError, KeyError, TypeError):
                self.state = None

        def command_callback(self, message):
            values = [message.linear.x, message.linear.y, message.linear.z,
                      message.angular.x, message.angular.y, message.angular.z]
            self.command_zero = all(math.isfinite(v) and abs(v) < 1e-6 for v in values)
            self.command_time = self.now()
            if not self.command_zero:
                self.samples.clear()

        def odom_callback(self, message):
            stamp = seconds(message.header.stamp)
            v = message.twist.twist
            speed, turn = math.hypot(v.linear.x, v.linear.y), abs(v.angular.z)
            if stamp <= self.odom_time:
                return
            gap = stamp-self.odom_time
            self.odom_time = stamp
            if (not 0 <= self.now()-stamp <= .3 or not math.isfinite(speed+turn) or
                    speed > .005 or turn > .02):
                self.still_since = None
                self.samples.clear()
            elif self.still_since is None or gap > .3:
                self.still_since = stamp
                self.samples.clear()

        def blocked(self):
            now = self.now()
            if self.state not in ('IDLE', 'DONE', 'ERROR') or not 0 <= now-self.state_time <= 2.:
                return '任务尚未确认停止；先调用 /distance/stop，不要调用 /distance/start'
            if not 0 <= now-self.command_time <= .3 or not self.command_zero:
                return '等待新鲜的零速度指令 /cmd_vel'
            if not 0 <= now-self.odom_time <= .3:
                return '等待新鲜里程计 /odom'
            if self.still_since is None or self.odom_time-self.still_since < .5:
                return '等待车辆连续停稳0.5秒；请勿移动车辆'
            return ''

        def pose_callback(self, message):
            stamp = seconds(message.header.stamp)
            if (stamp <= self.last_pose or stamp <= self.capture_after or
                    message.header.frame_id != calibration['camera_frame'] or
                    not 0 <= self.now()-stamp <= .5):
                return
            if self.blocked() or self.still_since is None or stamp <= self.still_since + .5:
                self.samples.clear()
                return
            if stamp-self.last_pose > .5:
                self.samples.clear()
            self.last_pose = stamp
            try:
                matrix = matrix_from_message(message)
                error = reflector_taught_offset(reference, matrix,
                                                calibration['base_from_camera'],
                                                calibration['reflector_camera_xy_m'])
            except (ValueError, TypeError):
                self.samples.clear()
                return
            self.samples.append((stamp, *error, matrix))
            self.samples = self.samples[-args.samples:]

    rclpy.init(args=[])
    node = ZeroProbe()
    mode = '验零/确认写入' if args.write else '只读验零'
    print(f'{mode}：角反目标Tag {args.target_tag}，摄像头观察Tag {observation}。', flush=True)
    print('请放回该站准确的实物停车位置并保持静止。本程序不会移动小车。', flush=True)
    print(f'参考文件：{args.references_file}', flush=True)
    if args.write:
        print('只有明确输入s后才更新本站；会自动备份，其余点不变。', flush=True)
    deadline, next_notice = time.monotonic()+args.timeout, 0.
    phase, saved, reload_problem = 'measure', False, ''
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            reason = node.blocked()
            if reason:
                if phase == 'save':
                    print(f'写入已取消：确认后停稳条件发生变化（{reason}）。请重新验零并确认位置。')
                    return 1
                node.samples.clear()
            elif node.now()-node.last_pose > .5:
                # A valid frame can age past .5s between normal arrivals when
                # camera processing adds latency. Do not discard the window:
                # pose_callback checks each new frame's age and capture-time
                # gap; motion and missing odometry still clear samples above.
                reason = f'等待下一帧有效的观测Tag {observation} 位姿'
            if not reason and len(node.samples) >= args.samples:
                values = list(node.samples)
                if phase == 'save':
                    try:
                        backup = commit_zero_reference(
                            args.references_file, calibration, args.target_tag,
                            [(r[0], r[4]) for r in values], confirmed=True)
                    except (ValueError, TypeError, KeyError, OSError) as error:
                        print(f'保存未完成：{error}；请确认位置和稳定性后重新运行。')
                        return 1
                    saved = True
                    print(f'已更新Tag {args.target_tag}（观测Tag {observation}），备份：{backup}', flush=True)
                    calibration = load_calibration(str(args.references_file), (args.target_tag,))
                    reference = station_matrix(calibration, args.target_tag)
                    reload_problem = reload_running_references(node, rclpy, args.references_file)
                    print('请继续保持静止，使用另一批新图像复核写入后的零点。', flush=True)
                    phase = 'verify'
                    node.reset_capture()
                    deadline, next_notice = time.monotonic()+args.timeout, 0.
                    continue
                forward = [r[1]*100 for r in values]
                lateral = [r[2]*100 for r in values]
                yaw_mean = math.atan2(statistics.mean(math.sin(r[3]) for r in values),
                                      statistics.mean(math.cos(r[3]) for r in values))
                yaw = [math.degrees(yaw_mean + (r[3]-yaw_mean+math.pi)%(2*math.pi)-math.pi)
                       for r in values]
                title = '写入后的独立复核' if phase == 'verify' else '验零结果'
                print(f'\n{title}（视觉估计相对当前参考）：')
                for label, data, unit in [('前后', forward, 'cm'), ('左右', lateral, 'cm'),
                                          ('朝向', yaw, '度')]:
                    print(f'{label}：平均 {statistics.mean(data):+.2f} {unit}；'
                          f'标准差 {statistics.pstdev(data):.2f}；'
                          f'范围 {min(data):+.2f} ～ {max(data):+.2f}')
                print('前后正值=视觉估计在采集点前方，负值=后方；左右正值=左侧。')
                print('验零看是否接近0及波动大小；不要为了凑零按这些数字移车。')
                if phase == 'verify':
                    print('本站写入和独立复核已完成；下一点请手动移动，修改 --target-tag 后重运行。')
                    return 2 if reload_problem else 0
                if not args.write:
                    return 0
                choice = read_operator_choice(node, rclpy)
                while choice not in ('s', 'r', 'q', ''):
                    print('请输入s、r或q；回车不写入退出。')
                    choice = read_operator_choice(node, rclpy)
                if choice in ('q', ''):
                    print('已退出，没有修改参考。')
                    return 0
                phase = 'save' if choice == 's' else 'measure'
                node.reset_capture()
                deadline, next_notice = time.monotonic()+args.timeout, 0.
                print('重新采集稳定的新图像，请保持静止。', flush=True)
                continue
            if time.monotonic() >= next_notice:
                print(f'{len(node.samples)}/{args.samples} 帧：{reason or "采样中，请保持静止"}', flush=True)
                next_notice = time.monotonic()+2.
        print('参考已保存，但独立复核未完成。' if saved else
              '验零未完成：没有足够的新鲜静止观测；没有修改参考。')
        return 1
    except KeyboardInterrupt:
        print('\n参考已保存，后续复核已取消。' if saved else '\n已取消验零，没有修改参考。')
        return 130
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
