class TwoPointCycleLogic:
    """Track forward line-following trips between two tags with end turns."""

    WAIT_START = 'WAIT_START'
    FOLLOWING = 'FOLLOWING'
    CORRECTING = 'CORRECTING'
    TURNING = 'TURNING'
    WAIT_LINE = 'WAIT_LINE'

    def __init__(self, tag_a_id, tag_b_id):
        if tag_a_id == tag_b_id:
            raise ValueError('tag_a_id and tag_b_id must differ')
        self.tag_a_id = tag_a_id
        self.tag_b_id = tag_b_id
        self.state = self.WAIT_START
        self.expected_tag_id = tag_a_id
        self.turning_at_tag_id = None

    def observe_tag(self, tag_id):
        if self.state == self.WAIT_START and tag_id == self.expected_tag_id:
            self.state = self.FOLLOWING
            self.expected_tag_id = self._other_tag(tag_id)
            return 'START_FOLLOWING'
        if self.state == self.FOLLOWING and tag_id == self.expected_tag_id:
            self.state = self.CORRECTING
            self.turning_at_tag_id = tag_id
            return 'START_CORRECTION'
        return None

    def finish_correction(self):
        if self.state != self.CORRECTING:
            return None
        self.state = self.TURNING
        return 'START_TURN'

    def finish_turn(self):
        if self.state != self.TURNING:
            return None
        self.state = self.WAIT_LINE
        self.expected_tag_id = self._other_tag(self.turning_at_tag_id)
        self.turning_at_tag_id = None
        return 'WAIT_LINE'

    def observe_line(self, detected):
        if self.state == self.WAIT_LINE and detected:
            self.state = self.FOLLOWING
            return 'RESUME_FOLLOWING'
        return None

    def _other_tag(self, tag_id):
        if tag_id == self.tag_a_id:
            return self.tag_b_id
        return self.tag_a_id
