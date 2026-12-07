"""Biped walking gait. Turns a walking command (v, w) into joint targets for both legs.

How it walks (slow and steady, like a toy robot):
  1. shift the body sideways over one foot       (both feet on the floor)
  2. lift the other foot, swing it forward, put it down
  3. repeat with the other foot
One "step" takes STEP_TIME seconds. Steps are chosen one at a time from the latest command:
  walk forward/backward, turn on the spot, or "close" the feet together to stand still.
Joint targets come from inverse kinematics of each leg; the feet are kept flat.
"""
import math
from . import config as C
from .robot_model import JOINTS

L1, L2 = C.THIGH, C.SHIN
SIDES = ("left", "right")
HIP = {"left": C.HIP_Y, "right": -C.HIP_Y}
VTH, WTH = 0.04, 0.05           # command thresholds to start walking / turning


def leg_ik(x, y, z, yaw):
    """Ankle target (x, y, z) relative to the hip, foot yaw -> six joint angles (flat foot)."""
    c, s = math.cos(yaw), math.sin(yaw)
    xp, yp = c * x + s * y, -s * x + c * y
    roll = math.atan2(yp, -z)
    dp = math.hypot(yp, z)
    d = min(max(math.hypot(xp, dp), 0.05), L1 + L2 - 1e-3)
    q2 = math.acos(max(-1.0, min(1.0, (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2))))
    q1 = math.atan2(-xp, dp) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
    return (yaw, roll, q1, q2, -(q1 + q2), -roll)


def _ease(t):
    t = min(1.0, max(0.0, t))
    return 0.5 - 0.5 * math.cos(math.pi * t)


class Walker:
    def __init__(self, model, data):
        self.m, self.d = model, data
        self.act = {s: [model.actuator(f"{s}_{j}").id for j in JOINTS] for s in SIDES}
        self.x = {s: 0.0 for s in SIDES}                 # foot x relative to the body, at step start
        self.y = {"left": C.HIP_Y, "right": -C.HIP_Y}
        self.yaw = {s: 0.0 for s in SIDES}
        self.sway = 0.0
        self.swing = "left"
        self.last_e = 0.0                                # how far ahead the last foot was placed
        self.step = None
        self.ph = 0.0
        self.cmd = (0.0, 0.0)
        self.walking = False
        self._write(self._targets(None, 0.0))

    def set_command(self, v, w):
        self.cmd = (v, w)

    @property
    def busy(self):
        return self.step is not None or abs(self.last_e) > 1e-9

    # ---- choosing the next step ----
    def _choose(self):
        v, w = self.cmd
        direction = 1 if v > VTH else -1 if v < -VTH else 0
        turning = abs(w) > WTH
        turn = max(-C.TURN_MAX, min(C.TURN_MAX, w * C.STEP_TIME)) if (direction or turning) else 0.0
        L = C.STEP_LENGTH
        stagger = abs(self.last_e) > 1e-9
        if stagger:
            if direction and direction == (1 if self.last_e > 0 else -1):
                a, e = direction * L, direction * L / 2          # keep walking
            else:
                a, e, turn = self.last_e, 0.0, 0.0                # close the feet together
        elif direction:
            a, e = direction * L / 2, direction * L / 2          # first step
        elif turning:
            a, e = 0.0, 0.0                                       # turn on the spot
        else:
            return None
        stance = "right" if self.swing == "left" else "left"
        sway1 = C.SWAY if stance == "left" else -C.SWAY
        return dict(a=a, e=e, turn=turn, stance=stance, swing=self.swing, sway0=self.sway, sway1=sway1)

    # ---- foot placement during a step ----
    def _targets(self, st, ph):
        out = {}
        if st is None:                                        # standing: only the sway recentres
            for s in SIDES:
                out[s] = (self.x[s], self.y[s] - self.sway, 0.0, self.yaw[s])
            return out
        a, e, D = st["a"], st["e"], st["turn"]
        psi = D * ph
        cp, sp = math.cos(psi), math.sin(psi)
        tx = a * ph
        eta = _ease(ph / C.SHIFT_END)
        sway = st["sway0"] + (st["sway1"] - st["sway0"]) * eta
        u = (ph - C.SHIFT_END) / (C.SWING_END - C.SHIFT_END)
        k = _ease(u)
        lift = C.LIFT * math.sin(math.pi * min(1.0, max(0.0, u)))
        for s in SIDES:
            wx, wy, wyaw = self.x[s], self.y[s], self.yaw[s]       # world pose (start frame)
            lz = 0.0
            if s == st["swing"]:
                ye = C.HIP_Y if s == "left" else -C.HIP_Y
                cd, sd = math.cos(D), math.sin(D)
                ex, ey = a + cd * st["e"] - sd * ye, sd * st["e"] + cd * ye
                wx, wy, wyaw = wx + (ex - wx) * k, wy + (ey - wy) * k, wyaw + (D - wyaw) * k
                lz = lift
            dx, dy = wx - tx, wy
            out[s] = (cp * dx + sp * dy, -sp * dx + cp * dy - sway, lz, wyaw - psi)
        return out

    def _write(self, tg):
        for s in SIDES:
            x, y, lz, yaw = tg[s]
            q = leg_ik(x, y - HIP[s], -(C.STAND_D - lz), yaw)
            for aid, val in zip(self.act[s], q):
                self.d.ctrl[aid] = val

    # ---- called every physics step ----
    def update(self, dt):
        if self.step is None:
            self.step = self._choose()
            self.ph = 0.0
            if self.step is None:                             # idle: recentre the body
                self.sway *= math.exp(-dt / 0.25)
                if abs(self.sway) < 1e-5:
                    self.sway = 0.0
                self._write(self._targets(None, 0.0))
                return
        st = self.step
        self.ph += dt / C.STEP_TIME
        if self.ph >= 1.0:
            self._finish(st)
            self._write(self._targets(None, 0.0))
            return
        self._write(self._targets(st, self.ph))

    def _finish(self, st):
        end = self._targets(st, 1.0)
        for s in SIDES:
            ex, ey, _, eyaw = end[s]
            self.x[s], self.y[s], self.yaw[s] = ex, ey + st["sway1"], eyaw    # sway is tracked separately
        self.sway = st["sway1"]
        self.last_e = st["e"]
        self.swing = st["stance"]
        self.step = None
