"""Builds the full MuJoCo world: floor, walls, tables, labelled destination pins, movable box."""
from . import config as C
from .robot_model import robot_xml, robot_assets, MESHDIR


def _shade(rgb, k):
    return " ".join(f"{min(1.0, c * k):.2f}" for c in rgb) + " 1"


def _wall(name, spec):
    x, y, sx, sy, h = spec
    return (f'<geom name="{name}" type="box" pos="{x} {y} {h/2}" '
            f'size="{sx/2} {sy/2} {h/2}" rgba="0.82 0.83 0.87 1"/>')


def _table(name, spec, rgb):
    """Solid base (what the sensors and physics see) plus a slightly wider visual top."""
    x, y, sx, sy, h = spec
    base_h = h - 0.04
    return (f'<geom name="{name}" type="box" pos="{x} {y} {base_h/2}" '
            f'size="{sx/2} {sy/2} {base_h/2}" rgba="{_shade(rgb, 0.55)}"/>'
            f'<geom type="box" pos="{x} {y} {h - 0.02}" size="{sx/2 + 0.03} {sy/2 + 0.03} 0.02" '
            f'rgba="{_shade(rgb, 1.0)}" contype="0" conaffinity="0" group="2"/>')


def _pin(name, x, y):
    """Floor disk plus a floating, labelled pin. Only the named site shows a text label.
    The disk and pole are visual-only geoms (no collisions, ignored by the sensors)."""
    label = C.LABELS[name]
    vis = 'contype="0" conaffinity="0" group="2"'
    return (f'<geom type="cylinder" pos="{x} {y} 0.003" size="0.2 0.002" rgba="0.2 0.8 0.3 0.7" {vis}/>'
            f'<geom type="capsule" fromto="{x} {y} 0.0 {x} {y} 0.9" size="0.012" rgba="0.2 0.8 0.3 1" {vis}/>'
            f'<site name="{label}" type="sphere" pos="{x} {y} 0.95" size="0.06" rgba="0.2 0.9 0.3 1"/>')


def build_xml():
    robot, actuators = robot_xml()
    static = "".join(_wall(n, s) for n, s in C.WALLS.items())
    static += "".join(_table(n, s, C.FURNITURE_COLOR[n]) for n, s in C.FURNITURE.items())
    marks = "".join(_pin(n, x, y) for n, (x, y) in C.LOCATIONS.items())
    cx, cy, _ = C.CAM_LOOKAT
    return f"""<mujoco model="zozo_chakra">
  <compiler angle="radian" meshdir="{MESHDIR}"/>
  <asset>{robot_assets()}</asset>
  <option timestep="0.004" integrator="implicitfast"/>
  <visual><global offwidth="1280" offheight="960"/></visual>
  <statistic center="{cx} {cy} 0" extent="{C.MAP_W * 0.6}"/>
  <worldbody>
    <light pos="{cx} {cy} 7" dir="0 0 -1" diffuse="0.8 0.8 0.8"/>
    <geom name="floor" type="plane" pos="{cx} {cy} 0" size="{C.MAP_W / 2 + 2} {C.MAP_H / 2 + 2} 0.1"
          rgba="0.80 0.80 0.77 1" group="2"/>
    {static}{marks}{robot}
    <body name="blocker" mocap="true" pos="0 0 -2">
      <geom name="blocker_geom" type="box" size="0.2 0.2 0.2" rgba="0.9 0.8 0.1 1"/>
    </body>
  </worldbody>
  {actuators}
</mujoco>"""
