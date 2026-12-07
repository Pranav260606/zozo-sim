"""Zozo = Pranav's STL servo biped. The visible parts are the real STL files (zozo/meshes, already
cut into per-link pieces, straight-leg pose). Collision uses simple shapes so the sim stays fast.

Joints per leg: hip yaw / hip roll / hip pitch / knee / ankle pitch / ankle roll.
The STL legs only show pitch servos (hip, knee, ankle); yaw and roll are ASSUMED extra servos that
a biped needs to balance and turn. Body origin = middle of the two hip axes."""
import os
from . import config as C

JOINTS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
MESHDIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "meshes")

_COL = {"hip": "0.25 0.55 0.9 1", "shin": "0.9 0.55 0.2 1", "link": "0.85 0.85 0.9 1",
        "foot": "0.3 0.8 0.4 1", "bridge": "0.8 0.3 0.4 1", "plate": "0.95 0.95 0.97 1"}
_PARTS = [("hip", "hip"), ("bearinglink", "link"), ("hornlink", "link"), ("shin", "shin"), ("foot", "foot")]


def robot_assets():
    names = [f"{p}_{t}" for t in "LR" for p, _ in _PARTS] + ["bridge", "elec_plate"]
    return "".join(f'<mesh name="{n}" file="{n}.stl"/>' for n in names)


def _vis(mesh, rgba):
    return f'<geom type="mesh" mesh="{mesh}" rgba="{rgba}" contype="0" conaffinity="0" group="1" density="0"/>'


def _leg(side, s):
    t = "L" if s > 0 else "R"
    j = 'damping="0.1" armature="0.01"'
    col = 'contype="2" conaffinity="1" group="1" rgba="0 0 0 0"'
    return f"""
      <body name="{side}_hip" pos="0 {s * C.HIP_Y} 0">
        <joint name="{side}_hip_yaw" type="hinge" axis="0 0 1" range="-0.8 0.8" {j}/>
        <joint name="{side}_hip_roll" type="hinge" axis="1 0 0" range="-0.7 0.7" {j}/>
        <joint name="{side}_hip_pitch" type="hinge" axis="0 1 0" range="-1.6 1.6" {j}/>
        {_vis("bearinglink_" + t, _COL["link"])}{_vis("hornlink_" + t, _COL["link"])}
        <geom type="capsule" fromto="0 0 0 0 0 {-C.THIGH}" size="0.010" mass="0.12" {col}/>
        <body name="{side}_shin" pos="0 0 {-C.THIGH}">
          <joint name="{side}_knee" type="hinge" axis="0 1 0" range="0 2.5" {j}/>
          {_vis("shin_" + t, _COL["shin"])}
          <geom type="capsule" fromto="0 0 0 0 0 {-C.SHIN}" size="0.010" mass="0.12" {col}/>
          <body name="{side}_foot" pos="0 0 {-C.SHIN}">
            <joint name="{side}_ankle_pitch" type="hinge" axis="0 1 0" range="-1.3 1.3" {j}/>
            <joint name="{side}_ankle_roll" type="hinge" axis="1 0 0" range="-0.7 0.7" {j}/>
            {_vis("foot_" + t, _COL["foot"])}
            <geom type="box" size="0.045 0.026 0.0025" pos="0.008 0 {0.0025 - C.ANKLE_H}" rgba="0.15 0.15 0.18 1"
                  contype="0" conaffinity="0" group="1" density="0"/>
            <geom name="{side}_sole" type="box" size="0.045 0.026 0.0025" pos="0.008 0 {0.0025 - C.ANKLE_H}"
                  mass="0.08" friction="1.5 0.01 0.001" {col}/>
          </body>
        </body>
      </body>"""


def robot_xml():
    x, y, yaw = C.START
    vis = 'contype="0" conaffinity="0" group="1"'
    zc = 0.0795                                     # electronics plate centre above the hip axis
    body = f"""
    <body name="zozo" pos="{x} {y} {C.HIP_HEIGHT + 0.002}" euler="0 0 {yaw}">
      <freejoint name="root"/>
      {_vis("hip_L", _COL["hip"])}{_vis("hip_R", _COL["hip"])}
      {_vis("bridge", _COL["bridge"])}{_vis("elec_plate", _COL["plate"])}
      <geom name="chassis" type="box" size="0.012 0.040 0.026" pos="0 0 0.016" mass="0.35"
            rgba="0 0 0 0" contype="2" conaffinity="1" group="1"/>
      <geom name="plate_col" type="box" size="0.0025 0.040 0.035" pos="0.0019 0 {zc}" mass="0.20"
            rgba="0 0 0 0" contype="2" conaffinity="1" group="1"/>
      <geom name="screen" type="box" size="0.0012 0.034 0.030" pos="0.0056 0 {zc}" mass="0.001"
            rgba="0.02 0.02 0.05 1" {vis}/>
      <geom name="eye_l" type="ellipsoid" size="0.0015 0.010 0.015" pos="0.0072 0.015 {zc + 0.004}"
            mass="0.0001" rgba="0.2 0.9 1 1" {vis}/>
      <geom name="eye_r" type="ellipsoid" size="0.0015 0.010 0.015" pos="0.0072 -0.015 {zc + 0.004}"
            mass="0.0001" rgba="0.2 0.9 1 1" {vis}/>{_leg("left", 1)}{_leg("right", -1)}
    </body>"""
    act = "".join(
        f'<position name="{side}_{j}" joint="{side}_{j}" kp="40" kv="1.2" forcerange="-{C.SERVO_TORQUE} {C.SERVO_TORQUE}"/>'
        for side in ("left", "right") for j in JOINTS)
    return body, f"<actuator>{act}</actuator>"
