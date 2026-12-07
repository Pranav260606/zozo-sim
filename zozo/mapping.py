"""2D occupancy grid: fixed map from config plus temporary obstacles seen by sensors."""
import numpy as np
from . import config as C


class GridMap:
    def __init__(self):
        self.res = C.RESOLUTION
        self.nx, self.ny = round(C.MAP_W / self.res), round(C.MAP_H / self.res)
        xs = (np.arange(self.nx) + 0.5) * self.res
        ys = (np.arange(self.ny) + 0.5) * self.res
        self.X, self.Y = np.meshgrid(xs, ys, indexing="ij")
        boxes = list(C.WALLS.values()) + list(C.FURNITURE.values())
        self.static = self._inflate(boxes, C.INFLATION)
        self.near_static = self._inflate(boxes, 0.08)
        self.dynamic = {}   # (x, y) rounded -> expiry time

    def _inflate(self, boxes, margin):
        occ = ((self.X < margin) | (self.X > C.MAP_W - margin) |
               (self.Y < margin) | (self.Y > C.MAP_H - margin))
        for x, y, sx, sy, _ in boxes:
            dx = np.maximum(np.abs(self.X - x) - sx / 2, 0)
            dy = np.maximum(np.abs(self.Y - y) - sy / 2, 0)
            occ |= np.hypot(dx, dy) < margin
        return occ

    def cell(self, p):
        return (int(np.clip(p[0] / self.res, 0, self.nx - 1)),
                int(np.clip(p[1] / self.res, 0, self.ny - 1)))

    def point(self, c):
        return ((c[0] + 0.5) * self.res, (c[1] + 0.5) * self.res)

    def add_hit(self, p, now, ttl=20.0):
        """Remember a sensor hit only if the fixed map does not already explain it."""
        if 0 < p[0] < C.MAP_W and 0 < p[1] < C.MAP_H and not self.near_static[self.cell(p)]:
            self.dynamic[(round(p[0], 1), round(p[1], 1))] = now + ttl

    def occupancy(self, now):
        self.dynamic = {k: t for k, t in self.dynamic.items() if t > now}
        occ = self.static.copy()
        for x, y in self.dynamic:
            occ |= np.hypot(self.X - x, self.Y - y) < 0.24
        return occ
