class SingleEdgeLogic:
    """Track one start-tag to goal-tag line-following mission."""

    WAIT_START = 'WAIT_START'
    FOLLOWING = 'FOLLOWING'
    ARRIVED = 'ARRIVED'

    def __init__(self, start_tag_id, goal_tag_id):
        if start_tag_id == goal_tag_id:
            raise ValueError('start_tag_id and goal_tag_id must differ')
        self.start_tag_id = start_tag_id
        self.goal_tag_id = goal_tag_id
        self.state = self.WAIT_START

    def observe_tag(self, tag_id):
        if self.state == self.WAIT_START and tag_id == self.start_tag_id:
            self.state = self.FOLLOWING
            return 'START_FOLLOWING'
        if self.state == self.FOLLOWING and tag_id == self.goal_tag_id:
            self.state = self.ARRIVED
            return 'ARRIVED'
        return None
