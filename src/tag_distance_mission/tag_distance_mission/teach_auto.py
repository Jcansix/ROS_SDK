"""Opt-in teaching: save, take one stopped step, then await manual alignment.

The route index is the presumed physical station, never the first missing file
entry. A failed step makes that position uncertain until manual arrival is
explicitly confirmed; another full-distance step is never used as a retry.
"""
import math
from functools import partial
from pathlib import Path
import sys
import time

from tag_distance_mission import teach_cli
from tag_distance_mission.references import load_calibration
from tag_distance_mission.reflector import observed_tag, reference_stations
from tag_distance_mission.route import validate_route
from tag_distance_mission.teaching import get_station, station_progress


def teaching_step_timeout(parameters):
    """Bound child lifetime while allowing its configured waits and stop grace."""
    durations = [float(parameters.get(name, default)) for name, default in (
        ('tag_wait_sec', 30.), ('travel_timeout_sec', 60.),
        ('dwell_sec', 5.), ('settle_sec', .5))]
    if any(not math.isfinite(value) or value < 0 for value in durations):
        raise ValueError('invalid teaching motion timeout parameters')
    return sum(durations) + 30.


def run_teaching_step(path, current, following, spacing, params_file, timeout,
                      station_tolerance=.06, odom_topic='/odom', line_topic='/em_line'):
    """Run one motion owner and reap it before returning to manual adjustment."""
    validate_route((current, following))
    if params_file is None or any(not math.isfinite(value) or value <= 0
                                  for value in (spacing, timeout, station_tolerance)):
        raise ValueError('a mission file and positive finite step settings are required')
    command = [sys.executable, '-c',
               'from tag_distance_mission.teach_step_node import main; main()',
               '--ros-args', '--params-file', str(Path(params_file).expanduser())]
    parameters = dict(references_file=str(Path(path).expanduser()),
                      route=f'[{current},{following}]', segment_m=float(spacing),
                      compensate_station_offset='false', use_taught_parking='false', intermediate_stop_m=0.,
                      max_start_error_m=float(station_tolerance), odom_topic=odom_topic)
    for name, value in parameters.items():
        command += ['-p', f'{name}:={value}']
    command += ['-r', '/distance/follow_cmd:=/distance/teaching_follow_cmd',
                '-r', f'/em_line:={line_topic}']
    return teach_cli.run_capture_process(command, timeout)


def teach_auto_interactively(path, route, spacing, from_tag, sample_count=30,
                             timeout=120., odom_topic='/odom', line_topic='/em_line',
                             input_fn=input, output=print, runner=None, mover=None,
                             sleep_fn=time.sleep, layout=None, params_file=None,
                             step_timeout=120., station_tolerance=.06):
    """Teach from an explicitly declared physical station without skipping IDs.

    ``runner`` records a station and ``mover`` returns zero only after a complete
    stopped segment. Injectable boundaries allow tests to use actual temporary
    reference files without importing ROS or commanding hardware.
    """
    path = Path(path).expanduser()
    route = validate_route(route)
    if (type(from_tag) is not int or from_tag not in route or
            type(sample_count) is not int or sample_count < 3 or
            any(not math.isfinite(value) or value <= 0 for value in (
                spacing, timeout, step_timeout, station_tolerance))):
        raise ValueError('invalid physical start, spacing, samples or timeout settings')
    if mover is None and params_file is None:
        raise ValueError('automatic teaching requires the mission parameter file')
    runner = (partial(teach_cli.run_capture, station_tolerance=station_tolerance)
              if runner is None else runner)
    mover = run_teaching_step if mover is None else mover
    mode = layout['reference_mode'] if layout is not None else 'tag_station'
    if mode != 'reflector_next_tag':
        raise ValueError('--auto-step requires reference_mode: reflector_next_tag '
                         'in the mission parameter file; use manual teaching for tag_station')
    required = reference_stations(route, mode)
    index = route.index(from_tag)
    redo = False
    recovering = False
    output(f'自动步进采集，参考文件：{path}\n'
           f'已声明车辆当前在 Tag {from_tag}；每段 {spacing:.2f} m。启动不会移动车辆。\n'
           '请先停止导航、遥控和其他巡线/任务控制器，仅保留传感器与视觉节点。\n'
           '回车=摆正停稳后采集；n=当前站已保存时明确前进一步；'
           'r 当前编号=选择重采（仍须回车）；p=进度；q=退出。\n'
           '新参考保存成功后等待2秒，再自动前进一段并停稳；Ctrl+C可取消。')
    try:
        while True:
            current = route[index]
            complete, pending = station_progress(path, route, layout)
            output(f'已完成 {len(complete)}/{len(required)}：{complete}；待采集：{pending}')
            if current not in required:
                output(f'已停在终点 Tag {current}；此站不采集视觉参考，自动采集结束。')
                return
            document = load_calibration(path)
            exists = get_station(document, current) is not None
            following = route[index+1] if index+1 < len(route) else None
            if recovering:
                answer = input_fn(
                    f'上段行驶未确认完成，禁止重试整段 {spacing:.2f} m。'
                    f'请人工移至并对准预期 Tag {following}，完全停稳后输入 c 确认到站；'
                    'q 退出，p 查看进度：').strip().lower()
            else:
                position = index * spacing
                observation = observed_tag(route, index, mode)
                detail = (f'；摄像头应看到 Tag {observation}'
                          if mode == 'reflector_next_tag' else '')
                status = ('已保存，n 明确前进，或 r 当前编号 选择重采'
                          if exists and not redo else '请人工摆正并停稳，回车开始采集')
                answer = input_fn(f'当前物理目标 Tag {current}，位置 {position:.2f} m'
                                  f'{detail}；{status}：').strip().lower()
            if answer in ('q', 'quit', 'exit'):
                output('已退出；之前保存的数据保留。')
                return
            if answer == 'p':
                continue
            if recovering:
                if answer != 'c':
                    output(f'只能人工到达 Tag {following} 后输入 c，或 q 退出；不会再次自动行驶。')
                    continue
                index += 1
                recovering, redo = False, False
                output(f'人工确认已到 Tag {route[index]}；下一次回车才会开始采集。')
                continue
            if answer.startswith('r '):
                try:
                    selected = int(answer[2:].strip())
                except ValueError:
                    selected = None
                if selected != current:
                    output(f'自动模式只允许 r {current}；选择其他编号不会改变车辆实际位置。'
                           '如需其他站点，请退出、人工到位后用 --from-tag 重新启动。')
                else:
                    redo = True
                continue
            advance = False
            if answer == 'n':
                if current not in complete:
                    output(f'Tag {current} 尚无有效参考，不能前进；请先回车采集。')
                    continue
                advance = True
            elif answer == '':
                if exists and not redo:
                    output(f'Tag {current} 已保存，不会覆盖或自动跳过。'
                           f'输入 n 明确前进，或 r {current} 后回车重采。')
                    continue
                before = get_station(document, current)
                output(f'正在采集目标 Tag {current} 的 {sample_count} 帧；请勿移动车辆，Ctrl+C取消。')
                kwargs = ({'observation_tag_id': observed_tag(route, index, mode)}
                          if mode == 'reflector_next_tag' else {})
                code = runner(path, current, sample_count, redo, timeout,
                              odom_topic, line_topic, **kwargs)
                complete, _ = station_progress(path, route, layout)
                changed = get_station(load_calibration(path), current) != before
                # A cancelled process may already have saved atomically. Preserve
                # that data, but cancellation must never authorize motor movement.
                if code != 0 or not changed or current not in complete:
                    output(f'Tag {current} 采集未正常完成或参考未更新（退出码 {code}）；'
                           '车辆不会自动移动。已落盘的数据保留。')
                    redo = False
                    continue
                redo = False
                output(f'已保存 Tag {current}；2秒后自动前进 {spacing:.2f} m，Ctrl+C取消。')
                sleep_fn(2.)
                advance = True
            else:
                output(f'请输入回车、n、r {current}、p 或 q。')
                continue
            if advance:
                if following is None:
                    output('全部参考已采集，已结束。')
                    return
                output(f'正在从 Tag {current} 前进 {spacing:.2f} m 到 Tag {following}；请勿手动调整。')
                try:
                    code = mover(path, current, following, spacing, params_file,
                                 step_timeout, station_tolerance=station_tolerance,
                                 odom_topic=odom_topic, line_topic=line_topic)
                except OSError as error:
                    output(f'运动子进程未正常完成：{error}')
                    code = 1
                if code != 0:
                    recovering = True
                    output(f'行驶未确认完成（退出码 {code}）；可能只走了一部分，'
                           f'请人工到达 Tag {following} 后输入 c，不会重试整段。')
                    continue
                index += 1
                redo = False
                output(f'已停止在预期 Tag {route[index]}；请人工精调对齐，回车才采集下一站。')
    except (EOFError, KeyboardInterrupt):
        output('\n已取消并退出；之前保存的数据保留，不会启动后续运动。'
               '若行驶中断，请人工确认位置后用 --from-tag 重新启动。')
