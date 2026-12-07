import mujoco
import mujoco.viewer
import glfw
import time

model = mujoco.MjModel.from_xml_path("models/zozo.xml")
data = mujoco.MjData(model)

left_power = 0.0
right_power = 0.0

def key_callback(key):
    global left_power, right_power

    if key == glfw.KEY_W:
        left_power = 5.0
        right_power = 5.0
        print("Moving forward")

    elif key == glfw.KEY_S:
        left_power = -5.0
        right_power = -5.0
        print("Moving backward")

    elif key == glfw.KEY_A:
        left_power = -3.0
        right_power = 3.0
        print("Turning left")

    elif key == glfw.KEY_D:
        left_power = 3.0
        right_power = -3.0
        print("Turning right")

    elif key == glfw.KEY_SPACE:
        left_power = 0.0
        right_power = 0.0
        print("Stopped")

print("ZOZO MUJOCO SIMULATION")
print("W = Forward | S = Backward")
print("A = Left | D = Right")
print("SPACE = Stop")

with mujoco.viewer.launch_passive(
    model, data, key_callback=key_callback
) as viewer:

    while viewer.is_running():
        data.ctrl[0] = left_power
        data.ctrl[1] = right_power

        mujoco.mj_step(model, data)
        viewer.sync()

        time.sleep(model.opt.timestep)
