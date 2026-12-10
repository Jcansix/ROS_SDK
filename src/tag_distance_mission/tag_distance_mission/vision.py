"""AprilTag detection and metric pose estimation, independently testable."""
import cv2
import numpy as np

from tag_distance_mission.route import DEFAULT_ROUTE


def object_corners(size):
    h = size / 2.
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=float)


def estimate_pose(corners, size, matrix, distortion, min_side_px=20., max_reprojection_px=2.):
    points = np.asarray(corners, dtype=float).reshape(4, 2)
    if not np.isfinite(points).all() or size <= 0:
        return None
    sides = np.linalg.norm(points - np.roll(points, -1, axis=0), axis=1)
    if min(sides) < min_side_px:
        return None
    world = object_corners(size)
    solved, rotation, translation = cv2.solvePnP(
        world, points, matrix, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not solved or not np.isfinite(rotation).all() or not np.isfinite(translation).all():
        return None
    if not .08 <= translation[2, 0] <= 2.:
        return None
    projected, _ = cv2.projectPoints(world, rotation, translation, matrix, distortion)
    rms = np.sqrt(np.mean(np.sum((projected.reshape(4, 2) - points)**2, axis=1)))
    if rms > max_reprojection_px:
        return None
    result = np.eye(4)
    result[:3, :3], _ = cv2.Rodrigues(rotation)
    result[:3, 3] = translation.reshape(3)
    return result


class Detector:
    def __init__(self, size, matrix, distortion, valid_ids=DEFAULT_ROUTE):
        self.size, self.matrix, self.distortion = size, matrix, distortion
        self.valid_ids = set(valid_ids)
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        parameters = (cv2.aruco.DetectorParameters()
                      if hasattr(cv2.aruco, 'ArucoDetector')
                      else cv2.aruco.DetectorParameters_create())
        # The robot's OpenCV 4.10 default quad extraction misses the recorded
        # Tag14 approach frames. AprilTag extraction recovers the same ID while
        # retaining dictionary decoding and the existing metric-pose gates.
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        # Wider, denser threshold windows recover the 50 mm floor tags under
        # uneven illumination. Keep pose quality and consecutive-frame gates.
        parameters.adaptiveThreshWinSizeMax = 63
        parameters.adaptiveThreshWinSizeStep = 4
        # Floor labels can have irregular contours from reflective coverings.
        # Relax quadrilateral approximation, retaining code/pose quality checks.
        parameters.polygonalApproxAccuracyRate = .08
        # Retain the original extractor for frames that the AprilTag backend
        # cannot turn into a valid metric pose (including existing references).
        fallback = (cv2.aruco.DetectorParameters()
                    if hasattr(cv2.aruco, 'ArucoDetector')
                    else cv2.aruco.DetectorParameters_create())
        fallback.adaptiveThreshWinSizeMax = 63
        fallback.adaptiveThreshWinSizeStep = 4
        fallback.polygonalApproxAccuracyRate = .08
        self.parameters, self.fallback_parameters = parameters, fallback
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.detector = cv2.aruco.ArucoDetector(self.dictionary, parameters)
            self.fallback_detector = cv2.aruco.ArucoDetector(self.dictionary, fallback)
        else:
            self.detector = None
            self.fallback_detector = None

    def detect(self, gray):
        results = self._detect_backend(gray, self.detector, self.parameters)
        if results:
            return results
        return self._detect_backend(gray, self.fallback_detector, self.fallback_parameters)

    def _detect_backend(self, gray, detector, parameters):
        if detector is not None:
            corners, ids, _ = detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=parameters)
        results = {}
        if ids is None:
            return results
        all_ids = [int(i) for i in ids.flatten()]
        height, width = gray.shape[:2]
        for tag, points in zip(all_ids, corners):
            if tag not in self.valid_ids or all_ids.count(tag) != 1:
                continue
            p = points.reshape(4, 2)
            if (np.any(p[:, 0] < 3) or np.any(p[:, 0] > width-4) or
                    np.any(p[:, 1] < 3) or np.any(p[:, 1] > height-4)):
                continue
            matrix = estimate_pose(points, self.size, self.matrix, self.distortion)
            if matrix is not None:
                results[tag] = matrix
        return results
