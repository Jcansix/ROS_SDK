"""Shared route selection for mission control and AprilTag detection."""
from pathlib import Path

DEFAULT_ROUTE = tuple(range(16, -1, -1))


def validate_route(route):
    if (not isinstance(route, (list, tuple)) or len(route) < 2 or
            any(type(tag) is not int or not 0 <= tag <= 586 for tag in route) or
            len(set(route)) != len(route)):
        raise ValueError('route must contain at least two distinct tag36h11 integer IDs')
    return tuple(route)


def load_mission_parameters(params_file):
    """Match global and named-node parameters used by the mission launch."""
    import collections
    import collections.abc
    import yaml
    if not hasattr(collections, 'Hashable'):
        collections.Hashable = collections.abc.Hashable
    with Path(params_file).expanduser().open(encoding='utf-8') as stream:
        document = yaml.safe_load(stream) or {}
    if not isinstance(document, dict):
        raise ValueError('mission parameter YAML must be a mapping')
    parameters = {}
    for name in ('/**', 'tag_distance_mission', '/tag_distance_mission'):
        block = document.get(name, {})
        if not isinstance(block, dict) or not isinstance(block.get('ros__parameters', {}), dict):
            raise ValueError(f'invalid ROS parameter block for {name}')
        parameters.update(block.get('ros__parameters', {}))
    return parameters


def load_route(params_file):
    return validate_route(load_mission_parameters(params_file).get('route', DEFAULT_ROUTE))
