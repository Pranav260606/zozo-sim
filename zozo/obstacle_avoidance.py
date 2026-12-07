"""Last-line safety layer: slow down or stop if something is close in front."""
import math


def limit(v, w, scan, stop=0.10, slow=0.35):
    if v <= 0:
        return v, w
    # distance to the closest hit inside the strip the robot is about to drive through
    ahead = [d * math.cos(a) for a, d, _ in scan if abs(d * math.sin(a)) < 0.09]
    if not ahead:
        return v, w
    nearest = min(ahead)
    if nearest < stop:
        return 0.0, w
    if nearest < slow:
        return v * (nearest - stop) / (slow - stop), w
    return v, w
