import collections
import collections.abc
from pathlib import Path

import numpy as np
import yaml


if not hasattr(collections, 'Hashable'):
    collections.Hashable = collections.abc.Hashable


def load_camera_calibration(path):
    """Load a ROS camera_info YAML and return K and D numpy arrays."""
    calibration_path = Path(path).expanduser()
    with calibration_path.open('r', encoding='utf-8') as stream:
        document = yaml.safe_load(stream) or {}
    matrix_data = (document.get('camera_matrix') or {}).get('data')
    distortion_data = (document.get('distortion_coefficients') or {}).get('data')
    if not isinstance(matrix_data, (list, tuple)) or len(matrix_data) != 9:
        raise ValueError(f'{calibration_path} has invalid camera_matrix.data')
    if not isinstance(distortion_data, (list, tuple)) or len(distortion_data) < 4:
        raise ValueError(
            f'{calibration_path} has invalid distortion_coefficients.data')
    matrix = np.asarray([float(value) for value in matrix_data], dtype=np.float64).reshape(3, 3)
    distortion = np.asarray(
        [float(value) for value in distortion_data], dtype=np.float64).reshape(-1, 1)
    return matrix, distortion
