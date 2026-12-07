"""Simulated depth sensor (ray casting, imitates stereo depth). Idealised: one height only."""
import math
import mujoco
import numpy as np

HALF_FOV = math.radians(42)
GROUPS = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)  # only group 0 (walls, tables, box) is hit


class Sensors:
    def __init__(self, model, data):
        self.m, self.d = model, data

    def depth_scan(self, pose, max_range=1.6, n=43):
        """List of (relative_angle, distance, (hit_x, hit_y))."""
        x, y, yaw = pose
        origin = np.array([x + 0.05 * math.cos(yaw), y + 0.05 * math.sin(yaw), 0.14])
        out = []
        gid = np.zeros(1, dtype=np.int32)
        for a in np.linspace(-HALF_FOV, HALF_FOV, n):
            v = np.array([math.cos(yaw + a), math.sin(yaw + a), 0.0])
            dist = mujoco.mj_ray(self.m, self.d, origin, v, GROUPS, 1, -1, gid)
            if 0 <= dist <= max_range:
                hit = origin + v * dist
                out.append((a, dist, (hit[0], hit[1])))
        return out
