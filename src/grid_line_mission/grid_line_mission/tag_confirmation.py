class TagConfirmation:
    """Confirm one valid tag after repeated unambiguous observations."""

    def __init__(self, valid_ids, required_frames):
        self._valid_ids = set(valid_ids)
        self._required_frames = max(1, int(required_frames))
        self._candidate_id = None
        self._candidate_count = 0
        self._last_published_id = None

    def observe(self, detected_ids):
        valid_ids = sorted(set(detected_ids) & self._valid_ids)
        if len(valid_ids) != 1:
            self._candidate_id = None
            self._candidate_count = 0
            return None

        tag_id = valid_ids[0]
        if tag_id == self._candidate_id:
            self._candidate_count += 1
        else:
            self._candidate_id = tag_id
            self._candidate_count = 1

        if (self._candidate_count >= self._required_frames and
                tag_id != self._last_published_id):
            self._last_published_id = tag_id
            return tag_id
        return None

    def stable_tag_id(self):
        if self._candidate_count >= self._required_frames:
            return self._candidate_id
        return None

    def debug_state(self):
        """Return the current confirmation state without changing it."""
        return {
            'candidate_id': self._candidate_id,
            'candidate_count': self._candidate_count,
            'stable_id': self.stable_tag_id(),
        }
