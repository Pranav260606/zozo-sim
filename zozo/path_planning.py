"""A* on the occupancy grid (8-connected), with line-of-sight path shortening."""
import heapq
import math


def _nearest_free(occ, c):
    if not occ[c]:
        return c
    free = [(i, j) for i in range(occ.shape[0]) for j in range(occ.shape[1]) if not occ[i, j]]
    return min(free, key=lambda f: (f[0] - c[0]) ** 2 + (f[1] - c[1]) ** 2) if free else None


def _clear(occ, a, b):
    n = 2 * max(abs(b[0] - a[0]), abs(b[1] - a[1]), 1)
    return not any(occ[round(a[0] + (b[0] - a[0]) * k / n),
                       round(a[1] + (b[1] - a[1]) * k / n)] for k in range(n + 1))


def astar(occ, start, goal):
    h = lambda c: math.dist(c, goal)
    queue, cost, parent = [(h(start), start)], {start: 0.0}, {}
    done = set()
    while queue:
        _, c = heapq.heappop(queue)
        if c == goal:
            path = [c]
            while c in parent:
                c = parent[c]
                path.append(c)
            return path[::-1]
        if c in done:
            continue
        done.add(c)
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                n = (c[0] + di, c[1] + dj)
                if (di, dj) == (0, 0) or not (0 <= n[0] < occ.shape[0] and 0 <= n[1] < occ.shape[1]):
                    continue
                if occ[n] or (di and dj and (occ[c[0] + di, c[1]] or occ[c[0], c[1] + dj])):
                    continue
                g = cost[c] + math.hypot(di, dj)
                if g < cost.get(n, 1e18):
                    cost[n], parent[n] = g, c
                    heapq.heappush(queue, (g + h(n), n))
    return None


def plan(grid, occ, start_xy, goal_xy):
    """Return a list of (x, y) waypoints, or None if there is no route."""
    s = _nearest_free(occ, grid.cell(start_xy))
    g = grid.cell(goal_xy)
    if s is None or occ[g]:
        g = _nearest_free(occ, g)
    if s is None or g is None:
        return None
    cells = astar(occ, s, g)
    if cells is None:
        return None
    short, i = [cells[0]], 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not _clear(occ, cells[i], cells[j]):
            j -= 1
        short.append(cells[j])
        i = j
    return [grid.point(c) for c in short]


def path_blocked(grid, occ, pose, path):
    pts = [grid.cell(pose)] + [grid.cell(p) for p in path]
    # Skip the robot's own cell so standing near an obstacle is not a permanent "blocked".
    for k, (a, b) in enumerate(zip(pts, pts[1:])):
        n = 2 * max(abs(b[0] - a[0]), abs(b[1] - a[1]), 1)
        for t in range(n + 1):
            c = (round(a[0] + (b[0] - a[0]) * t / n), round(a[1] + (b[1] - a[1]) * t / n))
            if occ[c] and not (k == 0 and math.dist(c, pts[0]) < 3):
                return True
    return False
