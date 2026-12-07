"""Connects physics, sensors, A* planning and the controller. Control runs at 20 Hz.

Robot pose is MuJoCo ground truth (stands in for future SLAM + odometry).
"""
import math
import mujoco
from . import config as C
from .environment import build_xml
from .mapping import GridMap
from .path_planning import plan, path_blocked
from .controller import follow_path
from .walker import Walker
from .obstacle_avoidance import limit
from .sensors import Sensors
from .face import Face

CONTROL_DT = 0.05


class Simulation:
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_string(build_xml())
        self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)
        self.grid = GridMap()
        self.sensors = Sensors(self.m, self.d)
        self.face = Face(self.m)
        self.walker = Walker(self.m, self.d)
        self.emotion, self.emotion_until = "idle", 0.0
        self.blocker_mocap = self.m.body("blocker").mocapid[0]
        self.mode, self.goal, self.path, self.manual = "IDLE", None, [], (0.0, 0.0)
        self.manual_until = 0.0
        self.status = "ready"
        self.next_control = 0.0

    @property
    def fell(self):
        """True once the torso has tipped over."""
        return self.d.body("zozo").xmat[8] < 0.7

    @property
    def pose(self):
        q = self.d.qpos
        w, x, y, z = q[3:7]
        return (float(q[0]), float(q[1]),
                math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))

    # ---- commands ----
    def stop(self):
        self.mode, self.path, self.goal, self.status = "IDLE", [], None, "stopped"

    def drive(self, v, w):
        self.stop()
        self.mode, self.manual, self.status = "MANUAL", (v, w), "manual drive"
        self.manual_until = self.d.time + 1.5

    def spin(self, w=1.2):
        """Turn on the spot (to look at the bot from every side). Stop with stop()."""
        self.stop()
        self.mode, self.status = "SPIN", "spinning"

    def goto(self, name):
        """Drive to a named destination along the A* shortest path."""
        self.stop()
        self.mode, self.goal, self.status = "GOTO", name, f"going to {C.LABELS[name]}"

    def emote(self, name, seconds=2.5):
        """Show an eye expression for a while: listening, happy, confused."""
        self.emotion, self.emotion_until = name, self.d.time + seconds

    def _update_face(self):
        now = self.d.time
        if now < self.emotion_until:
            self.face.show(self.emotion)
        elif now % 4.0 < 0.15:                      # blink every 4 s
            self.face.show("blink")
        else:
            self.face.show("idle")

    def path_length(self):
        pts = [self.pose[:2]] + list(self.path)
        return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))

    def block_path(self):
        """Drop a box on the current route, at least 1 m ahead. True on success."""
        pts = [self.pose[:2]] + list(self.path)
        travelled = 0.0
        for a, b in zip(pts, pts[1:]):
            seg = math.dist(a, b)
            for k in range(1, int(seg / 0.1) + 1):
                p = (a[0] + (b[0] - a[0]) * k * 0.1 / seg, a[1] + (b[1] - a[1]) * k * 0.1 / seg)
                far_from_goal = self.goal and math.dist(p, C.LOCATIONS[self.goal]) > 0.9
                if travelled + k * 0.1 > 1.2 and far_from_goal:
                    self.d.mocap_pos[self.blocker_mocap] = (p[0], p[1], 0.2)
                    return True
            travelled += seg
        return False

    def clear_block(self):
        self.d.mocap_pos[self.blocker_mocap] = (0, 0, -2)
        self.grid.dynamic.clear()

    def location_name(self):
        name, xy = min(C.LOCATIONS.items(), key=lambda kv: math.dist(kv[1], self.pose[:2]))
        return f"{C.LABELS[name]} ({math.dist(xy, self.pose[:2]):.1f} m away)"

    # ---- loop ----
    def _control(self):
        now, pose = self.d.time, self.pose
        scan = self.sensors.depth_scan(pose)
        for _, _, hit in scan:
            self.grid.add_hit(hit, now)
        v = w = 0.0
        if self.mode == "MANUAL":
            v, w = self.manual
            if now > self.manual_until:
                self.stop()
                v = w = 0.0
        elif self.mode == "SPIN":
            w = C.MAX_W
        elif self.mode == "GOTO":
            occ = self.grid.occupancy(now)
            target = C.LOCATIONS[self.goal]
            label = C.LABELS[self.goal]
            if math.dist(pose[:2], target) < 0.12:
                self.mode, self.path, self.status = "IDLE", [], f"arrived at {label}"
                self.emote("happy", 3.0)
            else:
                if not self.path or path_blocked(self.grid, occ, pose, self.path):
                    new = plan(self.grid, occ, pose[:2], target)    # A* shortest path
                    self.path = []
                    if new:
                        self.path = new[1:] or [target]
                        self.path[-1] = target          # end exactly on the destination
                    self.status = (f"going to {label} ({self.path_length():.1f} m)"
                                   if self.path else "no route, waiting")
                v, w = follow_path(pose, self.path)
        v, w = limit(v, w, scan)
        self.walker.set_command(v, w)

    def step(self):
        if self.d.time >= self.next_control:
            self._control()
            self._update_face()
            self.next_control = self.d.time + CONTROL_DT
        self.walker.update(self.m.opt.timestep)
        mujoco.mj_step(self.m, self.d)

    def run_for(self, seconds):
        end = self.d.time + seconds
        while self.d.time < end:
            self.step()
