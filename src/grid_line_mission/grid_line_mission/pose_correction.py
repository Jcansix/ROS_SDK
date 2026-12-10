import math
import collections
import collections.abc
from pathlib import Path

import numpy as np
import yaml


# Ubuntu images with an older PyYAML can run on Python 3.11, where this alias
# was removed from collections.
if not hasattr(collections, 'Hashable'):
    collections.Hashable = collections.abc.Hashable


def _rotation_matrix(rotation_vector):
    vector = np.asarray(rotation_vector, dtype=float).reshape(3)
    theta = float(np.linalg.norm(vector))
    if theta < 1e-12:
        return np.eye(3)
    axis = vector / theta
    x, y, z = axis
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return (math.cos(theta) * np.eye(3) +
            (1.0 - math.cos(theta)) * np.outer(axis, axis) +
            math.sin(theta) * cross)


def load_tag_reference(path, expected_tag_id):
    """Load one recorder-generated reference YAML and validate its tag ID."""
    reference_path = Path(path).expanduser()
    with reference_path.open('r', encoding='utf-8') as stream:
        document = yaml.safe_load(stream) or {}
    key = f'tag_{int(expected_tag_id)}'
    data = document.get(key)
    if not isinstance(data, dict):
        raise ValueError(f'{reference_path} does not contain {key}')
    translation = data.get('translation')
    rotation = data.get('rotation')
    if len(translation) != 3 or len(rotation) != 3:
        raise ValueError(f'{reference_path} has invalid pose dimensions')
    return {
        'tag_id': int(expected_tag_id),
        'translation': [float(value) for value in translation],
        'rotation': [float(value) for value in rotation],
    }


def yaw_error_from_tag_pose(current_pose, reference_pose):
    """Return current-minus-reference planar yaw in radians.

    The detector publishes a tag-to-camera Rodrigues pose. The tag normal is
    used as the signed rotation axis, so camera pitch does not get mistaken
    for vehicle yaw. A positive result means the vehicle should rotate right.
    """
    if len(current_pose) != 7 or len(reference_pose['rotation']) != 3:
        raise ValueError('tag poses must contain ID plus 6 pose values')
    current_rotation = _rotation_matrix(current_pose[4:7])
    reference_rotation = _rotation_matrix(reference_pose['rotation'])
    relative = current_rotation @ reference_rotation.T
    normal = current_rotation[:, 2]
    normal = normal / np.linalg.norm(normal)
    skew_vector = np.array([
        relative[2, 1] - relative[1, 2],
        relative[0, 2] - relative[2, 0],
        relative[1, 0] - relative[0, 1],
    ]) / 2.0
    cosine = max(-1.0, min(1.0, (np.trace(relative) - 1.0) / 2.0))
    sine = float(np.dot(normal, skew_vector))
    # The camera pose changes in the opposite direction to the vehicle yaw.
    return -math.atan2(sine, cosine)
