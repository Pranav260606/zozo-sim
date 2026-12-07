"""Saves pictures: python3 render_preview.py  ->  preview_3d.png (room), preview_robot.png (close-up faces)"""
import numpy as np
import mujoco
from PIL import Image
from zozo import config as C
from zozo.simulation import Simulation
from zozo.visualization import draw_path

# 1. the whole room
s = Simulation()
s.goto("hardware")
s.run_for(2)
opt = mujoco.MjvOption()
opt.label = mujoco.mjtLabel.mjLABEL_SITE
r = mujoco.Renderer(s.m, 800, 1280)
cam = mujoco.MjvCamera()
cam.lookat[:], cam.distance, cam.elevation, cam.azimuth = C.CAM_LOOKAT, C.CAM_DISTANCE, -50, 90
r.update_scene(s.d, cam, opt)
draw_path(r.scene, s.pose, s.path, reset=False)
Image.fromarray(r.render()).save("preview_3d.png")

# 2. close-up of Zozo's face with different expressions
s = Simulation()
s.d.qpos[0], s.d.qpos[1] = 6.0, 3.0          # open floor, away from the location pins
r = mujoco.Renderer(s.m, 360, 480)
tiles = []
for emotion in ("idle", "listening", "happy", "confused"):
    s.face.show(emotion)
    mujoco.mj_forward(s.m, s.d)
    x, y, yaw = s.pose
    cam = mujoco.MjvCamera()
    cam.lookat[:] = (x, y, 0.13)
    cam.distance, cam.elevation, cam.azimuth = 0.5, -8, 0     # looking from the front (+y heading means azimuth below)
    cam.azimuth = np.degrees(yaw) + 180 + 25
    r.update_scene(s.d, cam)
    tiles.append(r.render())
Image.fromarray(np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])])).save("preview_robot.png")
print("saved")
