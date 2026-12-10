"""Rigid transforms. T_A_B maps coordinates in frame B into frame A."""
import math

import numpy as np


def validate_transform(value):
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError('transform must be a finite 4x4 matrix')
    rotation = matrix[:3, :3]
    if (not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-6) or
            not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5) or
            not np.isclose(np.linalg.det(rotation), 1., atol=1e-5)):
        raise ValueError('transform must contain a proper orthonormal rotation')
    return matrix


def pose_matrix(translation, quaternion):
    translation = np.asarray(translation, dtype=float)
    q = np.asarray(quaternion, dtype=float)
    if (translation.shape != (3,) or q.shape != (4,) or
            not np.isfinite(translation).all() or not np.isfinite(q).all()):
        raise ValueError('invalid pose')
    norm = float(np.linalg.norm(q))
    if not .9 <= norm <= 1.1:
        raise ValueError('invalid quaternion norm')
    x, y, z, w = q / norm
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]]
    matrix[:3, 3] = translation
    return matrix


def station_offset(reference, current, base_camera):
    reference, current, base_camera = map(
        validate_transform, (reference, current, base_camera))
    delta = base_camera @ reference @ np.linalg.inv(current) @ np.linalg.inv(base_camera)
    return (float(delta[0, 3]), float(delta[1, 3]),
            math.atan2(delta[1, 0], delta[0, 0]))


def mean_pose(poses, max_translation_spread=.01, max_angle_spread=.05):
    if not poses:
        raise ValueError('no pose observations')
    matrices = np.asarray([validate_transform(p) for p in poses])
    result = np.eye(4)
    result[:3, 3] = np.mean(matrices[:, :3, 3], axis=0)
    u, _, vt = np.linalg.svd(np.mean(matrices[:, :3, :3], axis=0))
    result[:3, :3] = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    for matrix in matrices:
        distance = np.linalg.norm(matrix[:3, 3] - result[:3, 3])
        relative = result[:3, :3].T @ matrix[:3, :3]
        angle = math.acos(float(np.clip((np.trace(relative) - 1) / 2, -1, 1)))
        if distance > max_translation_spread or angle > max_angle_spread:
            raise ValueError('pose samples are not stable')
    return result
