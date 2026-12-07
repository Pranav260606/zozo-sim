"""All editable numbers: robot size, map layout, destinations. Units: metres, radians.

The room is traced from the hand-drawn sketch of Chakra Robotics. The sketch has NO
measurements, so ROOM_WIDTH_M is an ASSUMPTION. Measure the real room width and change it:
everything else (tables, door, destinations) scales from it automatically.
"""

# ---------------- Robot: Pranav's STL servo biped (meshes in zozo/meshes) ----------------
# Servo model is ASSUMED: MG996R-class hobby servo, ~1.2 N*m usable. Change SERVO_TORQUE if yours differs.
SERVO_TORQUE = 1.2
THIGH = 0.050               # hip to knee   (measured from the STL parts: 50.0 mm hole spacing)
SHIN = 0.057                # knee to ankle (measured from the STL assembly: 57.0 mm)
HIP_Y = 0.050               # each hip is this far left/right of the centre line (STL: legs at +-50 mm)
STAND_D = 0.095             # hip-to-ankle distance when standing (legs slightly bent, max 0.107)
ANKLE_H = 0.019             # ankle joint height above the sole
HIP_HEIGHT = STAND_D + ANKLE_H

# Gait (slow, balanced walking: weight shift, lift a foot, step, repeat)
STEP_TIME = 1.0             # seconds per step
STEP_LENGTH = 0.045         # metres the body advances per step (steady walking)
SWAY = 0.040                # sideways body shift over the standing foot
LIFT = 0.016                # how high the swinging foot is lifted
SHIFT_END = 0.4             # fraction of a step spent shifting the body over the standing foot
SWING_END = 0.85            # the swinging foot is back on the floor at this fraction
TURN_MAX = 0.25             # rad turned per step at most
MAX_V = 0.10                # m/s requested by the planner (walker goes at STEP_LENGTH/STEP_TIME)
MAX_W = 0.35                # rad/s
RESOLUTION = 0.1
INFLATION = 0.20            # clearance kept between robot centre and obstacles

# ---------------- Sketch tracing ----------------
ROOM_WIDTH_M = 12.0         # ASSUMED. Measure the real room (left wall to right wall).

# Pixel positions read off the photo of the sketch (x right, y down)
SK_LEFT, SK_RIGHT, SK_TOP, SK_BOTTOM = 50, 1560, 820, 1535
SCALE = ROOM_WIDTH_M / (SK_RIGHT - SK_LEFT)          # metres per sketch pixel
MAP_W = ROOM_WIDTH_M
MAP_H = round((SK_BOTTOM - SK_TOP) * SCALE, 1)

TABLE_H = 0.75
WALL_H = 0.6


def _x(px):
    return (px - SK_LEFT) * SCALE


def _y(py):
    return (SK_BOTTOM - py) * SCALE                  # sketch y points down, map y points up


def _rect(x0, y0, x1, y1, h):
    """Sketch pixel corners -> (centre_x, centre_y, size_x, size_y, height) in metres."""
    xa, xb = sorted((_x(x0), _x(x1)))
    ya, yb = sorted((_y(y0), _y(y1)))
    return ((xa + xb) / 2, (ya + yb) / 2, xb - xa, yb - ya, h)


def _wall(xa, ya, xb, yb):
    """Wall between two map points (metres), 0.1 m thick, sitting just outside the map."""
    return ((xa + xb) / 2, (ya + yb) / 2, max(abs(xb - xa), 0.1), max(abs(yb - ya), 0.1), WALL_H)


# Entrance = the gap in the bottom wall of the sketch (pixels 265 to 450)
DOOR_X0, DOOR_X1 = _x(265), _x(450)
DOOR_CENTER_X = (DOOR_X0 + DOOR_X1) / 2

# name: (centre_x, centre_y, size_x, size_y, height)
WALLS = {
    "wall_south_left": _wall(-0.1, -0.05, DOOR_X0, -0.05),
    "wall_south_right": _wall(DOOR_X1, -0.05, MAP_W + 0.1, -0.05),
    "wall_north": _wall(-0.1, MAP_H + 0.05, MAP_W + 0.1, MAP_H + 0.05),
    "wall_west": _wall(-0.05, 0, -0.05, MAP_H),
    "wall_east": _wall(MAP_W + 0.05, 0, MAP_W + 0.05, MAP_H),
}

FURNITURE = {
    "admin_desk": _rect(258, 850, 450, 1155, TABLE_H),
    "hardware_table": _rect(1345, 925, 1455, 1095, TABLE_H),
    "software_table": _rect(585, 1390, 797, 1483, TABLE_H),
    "mechanical_table": _rect(950, 1395, 1135, 1495, TABLE_H),
    "solder_table_a": _rect(1388, 1332, 1538, 1435, TABLE_H),   # the three blocks drawn as
    "solder_table_b": _rect(1398, 1435, 1545, 1518, TABLE_H),   # an L-shaped cluster
    "solder_table_c": _rect(1252, 1420, 1398, 1505, TABLE_H),
}
FURNITURE_COLOR = {
    "admin_desk": (0.62, 0.42, 0.75),
    "hardware_table": (0.20, 0.68, 0.45),
    "software_table": (0.25, 0.47, 0.88),
    "mechanical_table": (0.88, 0.50, 0.20),
    "solder_table_a": (0.92, 0.78, 0.20),
    "solder_table_b": (0.92, 0.78, 0.20),
    "solder_table_c": (0.92, 0.78, 0.20),
}

# Destinations: name: (x, y) where Zozo stops. Chosen on the side where the sketch puts the label.
LOCATIONS = {
    "entrance": (DOOR_CENTER_X, 0.7),
    "software": (_x((585 + 797) / 2), _y(1390) + 0.55),
    "hardware": (_x(1345) - 0.8, _y((925 + 1095) / 2)),
    "mechanical": (_x((950 + 1135) / 2), _y(1395) + 0.55),
    "admin": (_x(258) - 0.7, _y((850 + 1155) / 2)),
    "workstation": (_x(910), _y(925) - 0.5),
    "soldering": (_x(1450), _y(1332) + 0.6),
}
LABELS = {
    "entrance": "Entrance", "software": "Software wing", "hardware": "Hardware wing",
    "mechanical": "Mechanical wing", "admin": "Admin desk", "workstation": "Work station",
    "soldering": "Soldering",
}

START = (DOOR_CENTER_X, 0.7, 1.5708)       # x, y, heading (facing into the room)

# Viewer cameras
CAM_LOOKAT = (MAP_W / 2, MAP_H / 2, 0.0)
CAM_DISTANCE = MAP_W * 0.95
