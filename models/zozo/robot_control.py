
import mujoco
import mujoco.viewer
import time

MODEL_PATH = "models/zozo.xml"

model = mujoco.MjModel.from_xml_path(MODEL_PATH)
data = mujoco.MjData(model)

print("Zozo simulation started!")
print("W = Forward")
print("S = Backward")
print("A = Turn left")
print("D = Turn right")
print("Space = Stop")

with mujoco.viewer.launch_passive(model, data) as viewer:

    left_power = 0.0
    right_power = 0.0

    while viewer.is_running():

        # Basic demonstration: alternate motor commands.
        # We'll add live keyboard controls in the next refinement.
        left_power = 0.0
        right_power = 0.0

        data.ctrl[0] = left_power
        data.ctrl[1] = right_power

        mujoco.mj_step(model, data)
        viewer.sync()

        time.sleep(model.opt.timestep)
