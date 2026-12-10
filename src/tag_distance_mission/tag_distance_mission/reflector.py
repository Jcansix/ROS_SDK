"""Planar reflector geometry and explicit target/observed-Tag mapping."""
import math

import numpy as np

from tag_distance_mission.geometry import station_offset, validate_transform
from tag_distance_mission.route import validate_route

MODES = ('tag_station', 'reflector_next_tag')
LAYOUT_KEYS = ('reference_mode', 'station_spacing_m', 'reflector_camera_xy_m')


def observed_tag(route, station, mode):
    if mode not in MODES:
        raise ValueError('unknown reference_mode')
    if mode == 'tag_station':
        return route[station]
    return route[station+1] if station+1 < len(route) else None


def reference_stations(route, mode):
    validate_route(route)
    if mode not in MODES:
        raise ValueError('unknown reference_mode')
    return tuple(route[:-1] if mode == 'reflector_next_tag' else route)


def layout_parameters(parameters):
    mode = parameters.get('reference_mode', 'tag_station')
    if mode not in MODES:
        raise ValueError('unknown reference_mode')
    spacing = float(parameters.get('segment_m', .5))
    xy = [float(parameters.get('reflector_camera_x_m', -.39)),
          float(parameters.get('reflector_camera_y_m', 0.))]
    if not all(math.isfinite(v) for v in [spacing, *xy]) or spacing <= 0:
        raise ValueError('invalid reflector geometry')
    return dict(reference_mode=mode, station_spacing_m=spacing, reflector_camera_xy_m=xy)


def validate_layout(document, route, layout, require_complete=True):
    mode = layout['reference_mode']
    if mode == 'tag_station':
        if document.get('reference_mode', 'tag_station') != mode:
            raise ValueError('reflector references cannot be used by direct-Tag mode')
        return
    for key in LAYOUT_KEYS:
        if document.get(key) != layout[key]:
            raise ValueError(f'reference layout mismatch: {key}; use a new reflector reference file')
    stations = document.get('stations') or {}
    for index, target in enumerate(reference_stations(route, mode)):
        entry = stations.get(str(target), stations.get(target))
        if entry is None and not require_complete:
            continue
        if not isinstance(entry, dict) or entry.get('observation_tag_id') != observed_tag(route, index, mode):
            raise ValueError(f'station {target} requires observation Tag {observed_tag(route, index, mode)}')
        validate_transform(entry['camera_from_tag'])


def reflector_offset(reference, current, base_camera, camera_to_reflector_xy, spacing):
    """Return reflector displacement from target center, in taught heading axes.

    camera_to_reflector_xy is a horizontal vector in vehicle axes (not optical
    axes). The observed Tag is spacing metres ahead of the target ground Tag.
    The taught rotation defines road heading; current translation determines
    the metric position, so an inaccurately taught translation is not zeroed.
    """
    current, base_camera = map(validate_transform, (current, base_camera))
    xy = np.asarray(camera_to_reflector_xy, dtype=float)
    if xy.shape != (2,) or not np.isfinite(xy).all() or not math.isfinite(spacing) or spacing <= 0:
        raise ValueError('invalid reflector geometry')
    yaw = station_offset(reference, current, base_camera)[2]
    tag_base = (base_camera @ current)[:2, 3]
    reflector_base = base_camera[:2, 3] + xy
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s], [s, c]])
    error = np.array([spacing, 0.]) - rotation @ (tag_base-reflector_base)
    return float(error[0]), float(error[1]), yaw


def reflector_taught_offset(reference, current, base_camera, camera_to_reflector_xy):
    """Reflector displacement relative to the complete manually taught pose.

    Unlike reflector_offset's geometric sanity check, identical observations
    give zero displacement regardless of nominal Tag spacing or pose bias.
    """
    reference, current, base_camera = map(validate_transform, (reference, current, base_camera))
    xy = np.asarray(camera_to_reflector_xy, dtype=float)
    if xy.shape != (2,) or not np.isfinite(xy).all():
        raise ValueError('invalid reflector geometry')
    delta = base_camera @ reference @ np.linalg.inv(current) @ np.linalg.inv(base_camera)
    point = np.array([base_camera[0, 3]+xy[0], base_camera[1, 3]+xy[1], 0., 1.])
    error = (delta @ point - point)[:2]
    return float(error[0]), float(error[1]), math.atan2(delta[1, 0], delta[0, 0])
