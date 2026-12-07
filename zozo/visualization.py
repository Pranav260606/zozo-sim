"""Draws the planned path in the viewer or renderer."""
import mujoco
import numpy as np


def draw_path(scene, pose, path, reset=True):
    if reset:
        scene.ngeom = 0
    pts = [(pose[0], pose[1])] + list(path)
    for a, b in zip(pts, pts[1:]):
        if scene.ngeom >= scene.maxgeom:
            return
        g = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                            np.eye(3).flatten(), np.array([0.1, 0.4, 1.0, 1.0], dtype=np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.025,
                             np.array([a[0], a[1], 0.02]), np.array([b[0], b[1], 0.02]))
        scene.ngeom += 1
