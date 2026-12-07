"""Path following: turns a list of waypoints into a walking command (v, w)."""
import math
import numpy as np
from . import config as C


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def follow_path(pose, path, tolerance=0.1):
    """Return (v, w). Removes waypoints from `path` as they are reached."""
    x, y, yaw = pose
    while path and math.dist((x, y), path[0]) < tolerance:
        path.pop(0)
    if not path:
        return 0.0, 0.0
    err = wrap(math.atan2(path[0][1] - y, path[0][0] - x) - yaw)
    w = float(np.clip(1.5 * err, -C.MAX_W, C.MAX_W))
    if abs(err) > 0.5:                       # turn on the spot first
        return 0.0, w
    return C.MAX_V, w
