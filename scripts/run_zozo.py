
import mujoco
import mujoco.viewer
import os

model_path = os.path.expanduser(
    "~/zozo_mujoco/models/zozo/zozo.xml"
)

model = mujoco.MjModel.from_xml_path(model_path)
data = mujoco.MjData(model)

print("Zozo simulation started!")

with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running():
        mujoco.mj_step(model, data)
        viewer.sync()
