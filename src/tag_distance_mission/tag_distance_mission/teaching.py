"""Reference-file preparation, progress and atomic station saves."""
import copy
import math
import os
from pathlib import Path
import tempfile
import time

from tag_distance_mission.geometry import validate_transform
from tag_distance_mission.references import load_calibration, yaml
from tag_distance_mission.reflector import LAYOUT_KEYS, reference_stations, validate_layout

CALIBRATION_KEYS = ('calibration_verified', 'camera_matrix', 'distortion_coefficients',
                    'base_from_camera', 'camera_frame', 'tag_size_m', 'image_width', 'image_height')


def ensure_reference_file(path, calibration_file=None, layout=None):
    path = Path(path).expanduser()
    if path.exists():
        document = load_calibration(path)
        if layout is not None:
            for key in LAYOUT_KEYS:
                if document.get(key) != layout[key] and layout['reference_mode'] != 'tag_station':
                    raise ValueError('已有文件的停车基准不匹配，请使用新的角反参考文件')
        return path
    if not calibration_file:
        raise ValueError('首次创建文件需要 --calibration-file 指向已核实的相机标定文件；'
                         '或先填写 stations.template.yaml，再设置 calibration_verified: true')
    document = copy.deepcopy(load_calibration(calibration_file))
    document['stations'] = {}  # Never reuse poses from a different physical route.
    if layout is not None:
        document.update(copy.deepcopy(layout))
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as stream:
        yaml.safe_dump(document, stream, allow_unicode=True)
        stream.flush()
        os.fsync(stream.fileno())
    return path


def get_station(document, tag):
    stations = document.get('stations', {})
    if stations is None:
        stations = {}
    if not isinstance(stations, dict):
        raise ValueError('stations must be a mapping')
    if tag in stations and str(tag) in stations and stations[tag] != stations[str(tag)]:
        raise ValueError(f'Tag {tag} has conflicting string/integer reference keys')
    return stations.get(str(tag), stations.get(tag))


def station_progress(path, route, layout=None):
    document = load_calibration(path)
    if layout is not None:
        validate_layout(document, route, layout, require_complete=False)
        route = reference_stations(route, layout['reference_mode'])
    complete, pending = [], []
    for tag in route:
        entry = get_station(document, tag)
        try:
            validate_transform(entry['camera_from_tag'])
        except (TypeError, KeyError, ValueError):
            pending.append(tag)
        else:
            complete.append(tag)
    return complete, pending


def save_station_reference(path, original, tag, matrix, sample_count, stamp, overwrite=False,
                           observation_tag_id=None):
    path = Path(path).expanduser()
    matrix = validate_transform(matrix)
    if (type(tag) is not int or not 0 <= tag <= 586 or type(sample_count) is not int or
            sample_count < 3 or not math.isfinite(stamp) or stamp <= 0):
        raise ValueError('invalid station recording metadata')
    if observation_tag_id is not None and (
            type(observation_tag_id) is not int or not 0 <= observation_tag_id <= 586):
        raise ValueError('invalid observed Tag ID')
    if original.get('reference_mode') == 'reflector_next_tag' and (
            observation_tag_id is None or observation_tag_id == tag):
        raise ValueError('reflector recording requires a different observation Tag')
    lock = path.with_name(path.name + '.save.lock')
    try:
        fd = os.open(str(lock), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    except FileExistsError as error:
        raise FileExistsError(f'另一个采集器正在保存：{lock}；确认没有采集进程后才能清理遗留锁') from error
    temporary = None
    try:
        with os.fdopen(fd, 'w') as stream:
            stream.write(str(os.getpid()))
        document = load_calibration(path)
        for key in CALIBRATION_KEYS + LAYOUT_KEYS:
            if document.get(key) != original.get(key):
                raise ValueError('calibration changed during station recording')
        current = get_station(document, tag)
        if current != get_station(original, tag):
            raise ValueError(f'Tag {tag} reference changed during recording; retry explicitly')
        if current is not None and not overwrite:
            raise ValueError(f'Tag {tag} already exists; explicit overwrite required')
        backups = path.parent / 'reference_backups'
        backups.mkdir(exist_ok=True)
        backup = backups / f'{path.name}.{time.time_ns()}.bak'
        with backup.open('xb') as stream:
            stream.write(path.read_bytes())
        stations = document.get('stations') or {}
        document['stations'] = stations
        stations.pop(tag, None)
        stations[str(tag)] = dict(camera_from_tag=matrix.tolist(), sample_count=sample_count,
                                  recorded_stamp=float(stamp))
        if observation_tag_id is not None:
            stations[str(tag)]['observation_tag_id'] = observation_tag_id
        with tempfile.NamedTemporaryFile('w', dir=path.parent, prefix=path.name+'.',
                                         suffix='.tmp', encoding='utf-8', delete=False) as stream:
            temporary = Path(stream.name)
            yaml.safe_dump(document, stream, allow_unicode=True)
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(path)
        return backup
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()
        lock.unlink()
