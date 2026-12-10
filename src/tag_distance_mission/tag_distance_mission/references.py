"""Explicit calibration and station references, shared by teach/vision/mission."""
from pathlib import Path
import collections
import collections.abc

import numpy as np
import yaml

from tag_distance_mission.geometry import mean_pose, validate_transform

# Match the existing mission's compatibility with older PyYAML installations
# when development is performed on Python 3.10+.
if not hasattr(collections, 'Hashable'):
    collections.Hashable = collections.abc.Hashable


def validate_calibration(document, route=()):
    if not isinstance(document, dict) or document.get('calibration_verified') is not True:
        raise ValueError('confirm actual tag size, camera intrinsics/extrinsics before setting calibration_verified: true')
    for name in ('tag_size_m', 'image_width', 'image_height'):
        value = float(document[name])
        if not np.isfinite(value) or value <= 0:
            raise ValueError(f'invalid {name}')
    if any(int(document[n]) != float(document[n]) for n in ('image_width', 'image_height')):
        raise ValueError('image dimensions must be integers')
    matrix = np.asarray(document['camera_matrix'], dtype=float).reshape(3, 3)
    distortion = np.asarray(document['distortion_coefficients'], dtype=float)
    if (not np.isfinite(matrix).all() or matrix[0, 0] <= 0 or matrix[1, 1] <= 0 or
            not np.allclose(matrix[2], [0, 0, 1]) or distortion.ndim != 1 or
            len(distortion) not in (4, 5, 8, 12, 14) or not np.isfinite(distortion).all()):
        raise ValueError('invalid camera intrinsics/distortion')
    if not document.get('camera_frame'):
        raise ValueError('camera_frame is required')
    validate_transform(document['base_from_camera'])
    stations = document.get('stations') or {}
    for tag in route:
        data = stations.get(str(tag), stations.get(tag))
        if not isinstance(data, dict) or 'camera_from_tag' not in data:
            raise ValueError(f'missing taught reference for Tag {tag}')
        validate_transform(data['camera_from_tag'])
    return document


def load_calibration(path, route=()):
    if not path:
        raise ValueError('references_file is required')
    with Path(path).expanduser().open(encoding='utf-8') as stream:
        return validate_calibration(yaml.safe_load(stream), route)


def station_matrix(document, tag):
    stations = document['stations']
    return validate_transform(stations.get(str(tag), stations.get(tag))['camera_from_tag'])


class PoseWindow:
    def __init__(self, count=30, max_gap=.5):
        if count < 3:
            raise ValueError('at least three pose samples are required')
        self.count, self.max_gap = count, max_gap
        self.samples = []
        self.last_stamp = -float('inf')

    def reset(self):
        self.samples.clear()

    def add(self, stamp, matrix):
        if not np.isfinite(stamp) or stamp <= self.last_stamp:
            return None
        if stamp - self.last_stamp > self.max_gap:
            self.reset()
        self.last_stamp = stamp
        self.samples.append(validate_transform(matrix))
        self.samples = self.samples[-self.count:]
        if len(self.samples) < self.count:
            return None
        try:
            return mean_pose(self.samples)
        except ValueError:
            return None
