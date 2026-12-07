"""Headless tests (no window, no microphone). Takes a few minutes: the biped walks slowly. Run: python3 test_sim.py"""
import heapq
import math
from zozo import config as C
from zozo.simulation import Simulation
from zozo.path_planning import plan, astar
from zozo.voice import Interpreter, apply

results = []


def check(name, ok, info=""):
    results.append(ok)
    print(("PASS " if ok else "FAIL ") + name, info)


def contacts(sim):
    """Names of non-floor things currently touching the robot."""
    hit = set()
    for c in sim.d.contact[:sim.d.ncon]:
        g = [c.geom1, c.geom2]
        robot = [sim.m.geom_group[i] == 1 for i in g]
        if robot[0] != robot[1]:
            name = sim.m.geom(g[1] if robot[0] else g[0]).name
            if name != "floor":
                hit.add(name)
    return hit


def run(sim, seconds, until=None):
    hit, end = set(), sim.d.time + seconds
    while sim.d.time < end and not (until and until()):
        sim.step()
        hit |= contacts(sim)
    return hit


def dijkstra_cost(occ, start, goal):
    """Independent shortest-path check (no heuristic)."""
    best, queue = {start: 0.0}, [(0.0, start)]
    while queue:
        g, c = heapq.heappop(queue)
        if c == goal:
            return g
        if g > best[c]:
            continue
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                n = (c[0] + di, c[1] + dj)
                if (di, dj) == (0, 0) or not (0 <= n[0] < occ.shape[0] and 0 <= n[1] < occ.shape[1]):
                    continue
                if occ[n] or (di and dj and (occ[c[0] + di, c[1]] or occ[c[0], c[1] + dj])):
                    continue
                ng = g + math.hypot(di, dj)
                if ng < best.get(n, 1e18):
                    best[n] = ng
                    heapq.heappush(queue, (ng, n))
    return None


# 0. map sanity and A* optimality
s = Simulation()
for name, xy in C.LOCATIONS.items():
    free = not s.grid.static[s.grid.cell(xy)]
    route = plan(s.grid, s.grid.static, C.LOCATIONS["entrance"], xy)
    check(f"map: {name} free and reachable", free and route is not None)
start = s.grid.cell(C.LOCATIONS["entrance"])
for name, xy in C.LOCATIONS.items():
    if name == "entrance":
        continue
    cells = astar(s.grid.static, start, s.grid.cell(xy))
    a_cost = sum(math.dist(p, q) for p, q in zip(cells, cells[1:]))
    d_cost = dijkstra_cost(s.grid.static, start, s.grid.cell(xy))
    check(f"A* is shortest to {name}", abs(a_cost - d_cost) < 1e-6, f"A*={a_cost:.2f} Dijkstra={d_cost:.2f} cells")

# 1. voice understanding (text only)
PHRASES = [
    ("Hey Zozo go to software wing", "go", "software"),
    ("hey zozo, go to the hardware wing", "go", "hardware"),
    ("Hey Zozo take me to mechanical wing", "go", "mechanical"),
    ("Hey Zozo go to admin desk", "go", "admin"),
    ("hey zozo go to work station", "go", "workstation"),
    ("Hey Zozo go to the soldering area", "go", "soldering"),
    ("hey zozo go to the entrance", "go", "entrance"),
    ("hey zo zo go to software", "go", "software"),
    ("hey jojo go to hardware wing", "go", "hardware"),
    ("Hey Zozo go from software to hardware", "go", "hardware"),
    ("hey zozo stop", "stop", None),
    ("Hey Zozo spin", "spin", None),
    ("hey zozo rotate", "spin", None),
    ("Hey Zozo turn around", "spin", None),
    ("Hey Zozo where are you", "where", None),
    ("hey zozo dance", "unknown", None),
]
for text, kind, place in PHRASES:
    c = Interpreter().interpret(text, 0.0)
    check(f'voice: "{text}"', c is not None and c.kind == kind and c.place == place,
          f"-> {c.kind if c else None} {c.place if c else ''}")
check("voice: ignores speech without wake word", Interpreter().interpret("go to software wing", 0.0) is None)
i = Interpreter()
c1, c2 = i.interpret("hey zozo", 0.0), i.interpret("go to hardware wing", 3.0)
check("voice: wake word then command in a separate sentence", c1.kind == "listening" and c2.kind == "go" and c2.place == "hardware")
i = Interpreter()
i.interpret("hey zozo", 0.0)
check("voice: command after the 6 s window is ignored", i.interpret("go to hardware wing", 9.0) is None)

# 2. standing, walking, turning and stopping (physics biped)
def walk(sim, v, w, seconds):
    sim.drive(v, w)
    sim.manual_until = sim.d.time + seconds + 1
    x0, y0, a0 = sim.pose
    last, total, hit = a0, 0.0, set()
    end = sim.d.time + seconds
    while sim.d.time < end and not sim.fell:
        sim.step()
        hit |= contacts(sim)
        if int(sim.d.time * 20) % 4 == 0:
            yaw = sim.pose[2]
            total += math.atan2(math.sin(yaw - last), math.cos(yaw - last))
            last = yaw
    x1, y1, _ = sim.pose
    along = (x1 - x0) * math.cos(a0) + (y1 - y0) * math.sin(a0)
    sim.stop()
    return along, total, hit


s = Simulation()
run(s, 3)
check("stands upright", abs(s.d.qpos[2] - C.HIP_HEIGHT) < 0.01 and s.d.body("zozo").xmat[8] > 0.99 and not s.fell,
      f"height={s.d.qpos[2]:.3f} m")
for label, v, w, need in (("walks forward", 0.1, 0.0, lambda a, t: a > 0.3 and abs(t) < 0.3),
                          ("walks backward", -0.1, 0.0, lambda a, t: a < -0.3 and abs(t) < 0.3),
                          ("turns left on the spot", 0.0, 0.35, lambda a, t: t > 1.0 and abs(a) < 0.15),
                          ("turns right on the spot", 0.0, -0.35, lambda a, t: t < -1.0 and abs(a) < 0.15)):
    along, turned, hit = walk(s, v, w, 12)
    check(label, need(along, turned) and not s.fell, f"moved={along:+.2f} m turned={turned:+.2f} rad")
    run(s, 4)                                          # finish the last step
p0 = s.pose
run(s, 3)
check("stands still after stopping", math.dist(p0[:2], s.pose[:2]) < 0.01 and not s.fell)

# 3. voice commands drive the robot to every place, along the A* path
s, interp, t = Simulation(), Interpreter(), 0.0
for text, place in [("Hey Zozo go to software wing", "software"), ("hey zozo go to hardware wing", "hardware"),
                    ("Hey Zozo go to mechanical wing", "mechanical"), ("hey zozo go to soldering", "soldering"),
                    ("Hey Zozo go to admin desk", "admin"), ("hey zozo go to work station", "workstation"),
                    ("Hey Zozo go to the entrance", "entrance")]:
    t += 1000
    apply(s, interp.interpret(text, t))
    s.run_for(0.2)
    planned = s.path_length()
    driven, last = 0.0, s.pose[:2]
    hit, t0 = set(), s.d.time
    while s.mode != "IDLE" and s.d.time - t0 < 900 and not s.fell:
        s.step()
        hit |= contacts(s)
        if int(s.d.time * 20) % 40 == 0:                # once per two steps: the side-to-side sway cancels
            driven += math.dist(last, s.pose[:2])
            last = s.pose[:2]
    run(s, 4)                                          # let it finish its last step
    err = math.dist(s.pose[:2], C.LOCATIONS[place])
    ratio = (driven + 0.2) / max(planned, 0.1)
    check(f'voice trip: {text}', s.mode == "IDLE" and err < 0.25 and not hit and not s.fell and ratio < 1.3,
          f"error={err:.2f} m time={s.d.time - t0:.0f} s planned={planned:.1f} m driven/planned={ratio:.2f} fell={s.fell} contacts={hit or 'none'}")

# 3b. spin in place (to see the bot from every side), by voice and then stop
s = Simulation()
run(s, 2)
p0 = s.pose
apply(s, Interpreter().interpret("hey zozo spin", 0))
total, last = 0.0, s.pose[2]
for _ in range(240):                      # 12 s, adding up the rotation (the angle wraps at pi)
    s.run_for(0.05)
    total += math.atan2(math.sin(s.pose[2] - last), math.cos(s.pose[2] - last))
    last = s.pose[2]
drift = math.dist(p0[:2], s.pose[:2])
check("spins in place", 1.5 < total < 3.5 and drift < 0.1 and not s.fell, f"rotated {total:.2f} rad in 12 s, drift={drift:.3f} m")
apply(s, Interpreter().interpret("hey zozo stop", 0))
s.run_for(4)
p1 = s.pose
s.run_for(3)
check("spin stops", s.mode == "IDLE" and math.dist(p1[:2], s.pose[:2]) < 0.01 and abs(p1[2] - s.pose[2]) < 0.02 and not s.fell)

# 4. stop by voice during a trip
s, interp = Simulation(), Interpreter()
apply(s, interp.interpret("hey zozo go to hardware wing", 0))
s.run_for(20)
moving = math.dist(s.pose[:2], C.LOCATIONS["entrance"]) > 0.3
apply(s, interp.interpret("hey zozo stop", 100))
s.run_for(4)
p0 = s.pose
s.run_for(3)
check("voice stop halts the robot", moving and s.mode == "IDLE" and math.dist(p0[:2], s.pose[:2]) < 0.01 and not s.fell)

# 5. a new obstacle on the route: robot replans around it
s = Simulation()
apply(s, Interpreter().interpret("hey zozo go to hardware wing", 0))
run(s, 1)
placed = s.block_path()
hit = run(s, 900, lambda: s.mode == "IDLE" or s.fell)
run(s, 4)
err = math.dist(s.pose[:2], C.LOCATIONS["hardware"])
check("replans around box", placed and err < 0.25 and not hit and not s.fell, f"error={err:.2f} contacts={hit or 'none'}")

print(f"\n{sum(results)}/{len(results)} passed")
raise SystemExit(0 if all(results) else 1)
