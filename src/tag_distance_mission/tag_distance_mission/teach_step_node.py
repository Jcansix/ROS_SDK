"""One explicitly requested teaching step; normal mission guards stay enabled."""
import json
import math
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from std_srvs.srv import Trigger

from tag_distance_mission.mission_node import MissionNode
from tag_distance_mission.ros_support import run_node


class TeachStepNode(MissionNode):
    def __init__(self):
        self.follower_process = None
        super().__init__()
        cfg = self.controller.config
        if (len(cfg.route) != 2 or cfg.reference_mode != 'reflector_next_tag' or
                cfg.compensate_station_offset or cfg.intermediate_stop_m != 0.):
            raise ValueError('teaching step requires two reflector stations, no midpoint, '
                             'and compensate_station_offset:=false')
        wait = float(self.declare_parameter('step_preflight_timeout_sec', 15.).value)
        if not math.isfinite(wait) or wait <= 0:
            raise ValueError('step_preflight_timeout_sec must be positive and finite')
        self.ready_after = time.monotonic() + 1.
        self.ready_deadline = time.monotonic() + wait
        self.last_start_problem = 'waiting for sensor discovery'
        self.arm_timer = self.create_timer(.05, self.arm_once)

    def start_follower(self):
        executable = (Path(get_package_prefix('em_line_sensor')) /
                      'lib/em_line_sensor/em_line_follower_node')
        parameters = {
            'line_topic': self.line_sub.topic_name,
            'cmd_vel_topic': self.follow_sub.topic_name,
            'follow_enable_topic': self.follow_sub.topic_name + '_enable',
            'follow_enabled': 'true', 'base_speed': .2, 'kp': .008, 'kd': 0.,
            'max_angular_z': self.controller.config.max_angular_radps,
            'search_when_lost': 'false',
            'lost_timeout_ms': max(1, int(self.controller.config.sensor_timeout_sec * 1000)),
        }
        command = [str(executable), '--ros-args', '-r', '__node:=distance_teaching_follower']
        for name, value in parameters.items():
            command += ['-p', f'{name}:={value}']
        # Inherit the step's process group so parent cancellation reaches both.
        self.follower_process = subprocess.Popen(command, stdin=subprocess.DEVNULL)

    def stop_follower(self):
        process = self.follower_process
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        self.follower_process = None

    def arm_once(self):
        if self.controller.state != 'IDLE':
            self.arm_timer.cancel()
            return
        if self.follower_process is not None and self.follower_process.poll() is not None:
            self.controller.abort('teaching line follower exited before starting')
            return
        if time.monotonic() > self.ready_deadline:
            self.controller.abort('teaching preflight timed out: ' + self.last_start_problem)
            return
        if time.monotonic() < self.ready_after:
            return
        if self.count_publishers(self.cmd.topic_name) > 1:
            self.controller.abort('another cmd_vel publisher is active; stop other motion tasks')
            return
        response = self.start_callback(Trigger.Request(), Trigger.Response())
        if response.success:
            self.arm_timer.cancel()
        else:
            self.last_start_problem = response.message

    def control(self):
        if (self.controller.state not in ('IDLE', 'DONE', 'ERROR') and
                self.count_publishers(self.cmd.topic_name) != 1):
            self.controller.abort('another cmd_vel publisher appeared during teaching')
        super().control()

    def destroy_node(self):
        try:
            super().destroy_node()  # Send/acknowledge zero before removing the follower.
        finally:
            self.stop_follower()


def main(args=None):
    nodes = []

    def factory():
        node = TeachStepNode()
        nodes.append(node)
        try:
            node.start_follower()
        except BaseException:
            node.destroy_node()
            raise
        return node

    try:
        run_node(factory, args, finished=lambda node: node.controller.state in ('DONE', 'ERROR'))
    finally:
        for node in nodes:
            node.stop_follower()
    status = nodes[0].controller.status() if nodes else {'state': 'ERROR', 'reason': 'no controller'}
    print('TEACHING_STEP_RESULT ' + json.dumps(status, allow_nan=False), flush=True)
    if status['state'] != 'DONE':
        raise SystemExit(1)


if __name__ == '__main__':
    main()
