"""Follow behaviour. States: SEARCH, FOLLOW, HOLD, GOTO_LAST_SEEN."""
import math
from . import config as C
from .controller import follow_path
from .path_planning import plan

KEEP = 0.9   # preferred distance to the person


class PersonFollower:
    def __init__(self):
        self.reset()

    def reset(self):
        self.last_seen, self.last_time, self.path, self.next_plan = None, -1e9, [], 0.0
        self.state, self.turn = "SEARCH", 1.0

    def update(self, now, pose, detection, grid, occ):
        x, y, yaw = pose
        if detection:
            dist, bearing = detection
            self.last_seen = (x + dist * math.cos(yaw + bearing), y + dist * math.sin(yaw + bearing))
            self.last_time = now
            self.turn = 1.0 if bearing >= 0 else -1.0
            if dist <= KEEP + 0.1:
                self.state, self.path = "HOLD", []
                return 0.0, max(-C.MAX_W, min(C.MAX_W, 2.0 * bearing))
            self.state = "FOLLOW"
        elif self.last_seen is None or math.dist((x, y), self.last_seen) < KEEP:
            self.last_seen, self.path, self.state = None, [], "SEARCH"
            return 0.0, 0.9 * self.turn
        elif now - self.last_time > 0.5:
            self.state = "GOTO_LAST_SEEN"
        if now >= self.next_plan or not self.path:
            self.path = plan(grid, occ, (x, y), self.last_seen) or []
            self.next_plan = now + 0.5
            if len(self.path) > 1:
                self.path.pop(0)
        if not self.path:
            self.last_seen = None
            return 0.0, 0.9 * self.turn
        return follow_path(pose, self.path)
