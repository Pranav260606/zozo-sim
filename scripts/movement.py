
import mujoco
import mujoco.viewer
import time
import os

MODEL = os.path.expanduser(
    "~/zozo_mujoco/models/zozo/zozo.xml"
)

model = mujoco.MjModel.from_xml_path(MODEL)
data = mujoco.MjData(model)

LEFT_MOTOR = model.actuator("left_motor").id
RIGHT_MOTOR = model.actuator("right_motor").id

def move(left, right):
    data.ctrl[LEFT_MOTOR] = left
    data.ctrl[RIGHT_MOTOR] = right

def stop():
    move(0, 0)

def execute_command(command):
    if command == "forward":
        move(5, 5)

    elif command == "backward":
        move(-5, -5)

    elif command == "left":
        move(-3, 3)

    elif command == "right":
        move(3, -3)

    elif command == "stop":
        stop()

def main():
    print("\nZOZO MOVEMENT CONTROL")
    print("forward | backward | left | right | stop | exit")

    with mujoco.viewer.launch_passive(model, data) as viewer:

        while viewer.is_running():

            command = input("\nEnter command: ").lower().strip()

            if command == "exit":
                break

            execute_command(command)

            for _ in range(500):
                if not viewer.is_running():
                    break

                mujoco.mj_step(model, data)
                viewer.sync()

            stop()

if __name__ == "__main__":
    main()
