import math

import numpy as np


class DetectionDiagnostics:
    """Aggregate AprilTag detector evidence over one reporting interval."""

    def __init__(self):
        self.reset()

    def observe(self, image_shape, detected_ids, detected_corners, rejected_count,
                candidate_id, candidate_count, stable_id):
        self.frames += 1
        self.image_size = (int(image_shape[1]), int(image_shape[0]))
        self.rejected_candidates += int(rejected_count)
        self.candidate_id = candidate_id
        self.candidate_count = int(candidate_count)
        self.stable_id = stable_id
        for tag_id, corners in zip(detected_ids, detected_corners):
            tag_id = int(tag_id)
            self.tag_frames[tag_id] = self.tag_frames.get(tag_id, 0) + 1
            self.tag_side_sum[tag_id] = self.tag_side_sum.get(tag_id, 0.0) + self._side_px(corners)

    def summary(self):
        tag_side_px = {
            tag_id: self.tag_side_sum[tag_id] / self.tag_frames[tag_id]
            for tag_id in self.tag_frames
        }
        return {
            'frames': self.frames,
            'image_size': self.image_size,
            'rejected_candidates': self.rejected_candidates,
            'tag_frames': dict(self.tag_frames),
            'tag_side_px': tag_side_px,
            'candidate_id': self.candidate_id,
            'candidate_count': self.candidate_count,
            'stable_id': self.stable_id,
        }

    def reset(self):
        self.frames = 0
        self.image_size = None
        self.rejected_candidates = 0
        self.tag_frames = {}
        self.tag_side_sum = {}
        self.candidate_id = None
        self.candidate_count = 0
        self.stable_id = None

    @staticmethod
    def _side_px(corners):
        points = np.asarray(corners, dtype=float).reshape(4, 2)
        edges = [
            math.hypot(*(points[(index + 1) % 4] - points[index]))
            for index in range(4)
        ]
        return sum(edges) / len(edges)
