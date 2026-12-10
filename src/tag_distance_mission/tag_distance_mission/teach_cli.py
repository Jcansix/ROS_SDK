"""Interactive station teaching, with an explicit opt-in single-step mode."""
import argparse
from contextlib import contextmanager
import math
import os
from pathlib import Path
import signal
import subprocess
import sys

from tag_distance_mission.references import load_calibration
from tag_distance_mission.route import DEFAULT_ROUTE, load_mission_parameters, validate_route
from tag_distance_mission.teaching import ensure_reference_file, get_station, station_progress
from tag_distance_mission.reflector import layout_parameters, observed_tag, reference_stations


class ExitTeaching(KeyboardInterrupt):
    """Termination or terminal hangup exits the whole wizard after cleanup."""


@contextmanager
def exit_signals(ignore=False):
    signals = [signal.SIGINT, signal.SIGTERM]
    if hasattr(signal, 'SIGHUP'):
        signals.append(signal.SIGHUP)
    previous = {sig: signal.getsignal(sig) for sig in signals}

    def interrupt(signum, frame):
        if signum == signal.SIGINT:
            raise KeyboardInterrupt
        raise ExitTeaching

    try:
        for sig in signals:
            signal.signal(sig, signal.SIG_IGN if ignore else interrupt)
        yield
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def run_capture_process(command, timeout):
    process = None
    try:
        process = subprocess.Popen(command, stdin=subprocess.DEVNULL, start_new_session=True)
        return process.wait(timeout=timeout)
    except ExitTeaching:
        raise
    except (KeyboardInterrupt, subprocess.TimeoutExpired):
        return 130
    finally:
        if process is not None:
            # A second Ctrl+C must not interrupt cleanup. On POSIX the owned
            # session includes the step's follower, even after its leader exits.
            with exit_signals(ignore=True):
                if os.name == 'posix':
                    try:
                        if process.poll() is None:
                            try:
                                os.killpg(process.pid, signal.SIGINT)
                            except ProcessLookupError:
                                pass
                            try:
                                process.wait(timeout=5.)
                            except subprocess.TimeoutExpired:
                                try:
                                    os.killpg(process.pid, signal.SIGKILL)
                                except ProcessLookupError:
                                    pass
                                process.wait(timeout=5.)
                    finally:
                        # The leader can finish/crash before its descendants.
                        # Only this new-session process group belongs to us.
                        try:
                            os.killpg(process.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                elif process.poll() is None:
                    try:
                        process.terminate()
                    except ProcessLookupError:
                        pass
                    try:
                        process.wait(timeout=5.)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=5.)


def run_capture(path, tag, sample_count, overwrite, timeout, odom_topic, line_topic,
                observation_tag_id=None, station_tolerance=None):
    command = [sys.executable, '-c',
               'from tag_distance_mission.record_node import main; main()', '--ros-args']
    params = dict(references_file=str(path), tag_id=tag, sample_count=sample_count,
                  overwrite=str(overwrite).lower(), timeout_sec=float(timeout),
                  odom_topic=odom_topic, line_topic=line_topic, require_line='true')
    if observation_tag_id is not None:
        params['observation_tag_id'] = observation_tag_id
    if station_tolerance is not None:
        params['station_tolerance_m'] = float(station_tolerance)
    for name, value in params.items():
        command += ['-p', f'{name}:={value}']
    return run_capture_process(command, timeout+10.)


def teach_interactively(path, route, spacing, sample_count=30, timeout=120.,
                        odom_topic='/odom', line_topic='/em_line', input_fn=input,
                        output=print, runner=run_capture, layout=None):
    path = Path(path).expanduser()
    route = validate_route(route)
    if (not math.isfinite(spacing) or spacing <= 0 or type(sample_count) is not int or
            sample_count < 3 or not math.isfinite(timeout) or timeout <= 0):
        raise ValueError('invalid spacing, sample count or timeout')
    selected = None
    redo = False
    mode = layout['reference_mode'] if layout is not None else 'tag_station'
    required = reference_stations(route, mode)
    output(f'参考文件：{path}\n顺序：{list(route)}；间距 {spacing:.2f} m。'
           '\n本工具只采集数据，不移动车辆。先停止导航、遥控和巡线任务。'
           '\n确保底盘里程计、电磁模块和 distance_tag_detector 正在运行。'
           '\n命令：回车=采集；r 编号=选择重采；p=查看进度；q=保存进度并退出。')
    if mode == 'reflector_next_tag':
        output(f'角反停车模式：角反投影对准目标 Tag，摄像头观察前方下一张。'
               f'终点 Tag {route[-1]} 由里程计停车，不需要视觉采集。')
    while True:
        complete, pending = station_progress(path, route, layout)
        if selected is None:
            selected = pending[0] if pending else None
        output(f'已完成 {len(complete)}/{len(required)}：{complete}；待采集：{pending}')
        if selected is None:
            prompt = '全部参考齐全。回车/q 退出，或 r 编号 重采：'
        else:
            position = route.index(selected)*spacing
            action = '重采' if redo else '采集'
            prompt = (f'当前 Tag {selected}，位置 {position:.2f} m。'
                      f'请人工摆正车、对准通电导线并停稳，回车开始{action}：')
            if mode == 'reflector_next_tag':
                observation = observed_tag(route, route.index(selected), mode)
                prompt = (f'角反目标 Tag {selected}，位置 {position:.2f} m；'
                          f'摄像头应看到 Tag {observation}。请让角反中心投影对准目标 Tag 中心，'
                          f'车身沿线摆正并停稳，回车开始{action}：')
        try:
            answer = input_fn(prompt).strip().lower()
        except (EOFError, KeyboardInterrupt):
            output('\n已退出；之前保存的数据保留。')
            return
        if answer in ('q', 'quit', 'exit') or (answer == '' and selected is None):
            output('已退出；之前保存的数据保留。')
            return
        if answer == 'p':
            continue
        if answer.startswith('r '):
            try:
                tag = int(answer[2:].strip())
                if tag not in required:
                    raise ValueError
            except ValueError:
                output('编号不在当前路线中，例如输入 r 3。')
                continue
            selected, redo = tag, True
            continue  # Selecting a tag alone never starts capture.
        if answer != '':
            output('请输入回车、r 编号、p 或 q。')
            continue
        document = load_calibration(path)
        if get_station(document, selected) is not None and not redo:
            output(f'Tag {selected} 已有记录；若需覆盖请先输入 r {selected}。')
            continue
        before = get_station(document, selected)
        output(f'正在采集 Tag {selected} 的 {sample_count} 帧稳定数据；请勿移动车辆。'
               'Ctrl+C 可取消本次采集。')
        kwargs = ({'observation_tag_id': observed_tag(route, route.index(selected), mode)}
                  if mode == 'reflector_next_tag' else {})
        code = runner(path, selected, sample_count, redo, timeout, odom_topic, line_topic, **kwargs)
        complete, _ = station_progress(path, route, layout)
        changed = get_station(load_calibration(path), selected) != before
        if selected in complete and changed and code in (0, 130):
            output(f'已保存 Tag {selected}；下一站仍需人工移动车辆。')
            selected, redo = None, False
        else:
            output(f'Tag {selected} 未保存（退出码 {code}），不会跳到下一站。'
                   '检查提示后回车重试，或 q 退出。')


def main(args=None):
    parser = argparse.ArgumentParser(description='依次采集 Tag 停车参考，支持断点继续和单站重采')
    parser.add_argument('--references-file', type=Path,
                        default=Path.home()/'wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml')
    parser.add_argument('--calibration-file', type=Path,
                        help='首次创建参考文件时继承已核实相机参数；不复制旧站点位姿')
    parser.add_argument('--params-file', type=Path, help='任务 YAML；默认使用包内 config/mission.yaml')
    parser.add_argument('--sample-count', type=int, default=30)
    parser.add_argument('--timeout', type=float, default=120.)
    parser.add_argument('--odom-topic', default='/odom')
    parser.add_argument('--line-topic', default='/em_line')
    parser.add_argument('--auto-step', action='store_true',
                        help='保存成功后自动前进一段，再停下等待人工摆正')
    parser.add_argument('--from-tag', type=int,
                        help='自动模式必填：车辆目前实际对准的目标Tag，不按文件猜测位置')
    options = parser.parse_args(args)
    if options.auto_step and options.from_tag is None:
        parser.error('--auto-step requires --from-tag to declare the current physical station')
    if options.from_tag is not None and not options.auto_step:
        parser.error('--from-tag requires --auto-step')
    try:
        with exit_signals():
            if options.params_file is None:
                from ament_index_python.packages import get_package_share_directory
                options.params_file = Path(get_package_share_directory('tag_distance_mission'))/'config/mission.yaml'
            parameters = load_mission_parameters(options.params_file)
            route = validate_route(parameters.get('route', DEFAULT_ROUTE))
            spacing = parameters.get('segment_m', .5)
            layout = layout_parameters(parameters)
            path = ensure_reference_file(options.references_file, options.calibration_file, layout)
            if options.auto_step:
                from tag_distance_mission.teach_auto import (
                    teach_auto_interactively, teaching_step_timeout)
                teach_auto_interactively(
                    path, route, spacing, options.from_tag, options.sample_count,
                    options.timeout, options.odom_topic, options.line_topic, layout=layout,
                    params_file=options.params_file, step_timeout=teaching_step_timeout(parameters),
                    station_tolerance=float(parameters.get('station_tolerance_m', .06)))
            else:
                teach_interactively(path, route, spacing, options.sample_count, options.timeout,
                                    options.odom_topic, options.line_topic, layout=layout)
    except KeyboardInterrupt:
        print('\n已退出，采集子进程已结束；之前保存的数据保留。')
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f'采集无法继续：{error}\n')


if __name__ == '__main__':
    main()
