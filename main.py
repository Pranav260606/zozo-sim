"""Interactive Zozo simulation. Type commands in the terminal while the viewer is open."""
import queue
import threading
import time
import mujoco
import mujoco.viewer
from zozo import config as C
from zozo.simulation import Simulation
from zozo.visualization import draw_path

HELP = f"""
Commands (press Enter after each):
  w / s / a / d     forward / back / left / right (1.5 s)
  x                 stop
  go <place>        drive there using A*
  person <place>    make the person walk there
  follow            follow the person (start while the person is in front of Zozo)
  block             drop a box on the current path
  unblock           remove the box
  where             show position and status
  help, quit
Places: {', '.join(C.LOCATIONS)}
"""


def handle(sim, line):
    parts = line.lower().split()
    if not parts:
        return
    cmd, arg = parts[0], parts[1] if len(parts) > 1 else None
    drives = {"w": (0.3, 0), "s": (-0.2, 0), "a": (0, 1.2), "d": (0, -1.2)}
    if cmd in drives:
        sim.drive(*drives[cmd])
    elif cmd == "x":
        sim.stop()
    elif cmd in ("go", "person") and arg in C.LOCATIONS:
        sim.goto(arg) if cmd == "go" else sim.walk_person(arg)
    elif cmd == "follow":
        sim.follow()
    elif cmd == "block":
        print("Box placed." if sim.block_path() else "No suitable path to block. Start a longer 'go' first.")
    elif cmd == "unblock":
        sim.clear_block()
    elif cmd == "where":
        x, y, _ = sim.pose
        print(f"x={x:.2f} y={y:.2f} near {sim.location_name()} | {sim.status}")
    else:
        print(HELP)


def main():
    sim = Simulation()
    commands = queue.Queue()

    def read():
        while True:
            try:
                commands.put(input("zozo> "))
            except EOFError:
                commands.put("quit")
                return

    print(HELP)
    threading.Thread(target=read, daemon=True).start()
    with mujoco.viewer.launch_passive(sim.m, sim.d) as viewer:
        viewer.cam.lookat[:] = C.CAM_LOOKAT
        viewer.cam.distance, viewer.cam.elevation, viewer.cam.azimuth = C.CAM_DISTANCE, -55, 90
        viewer.opt.label = mujoco.mjtLabel.mjLABEL_SITE     # show destination names
        last_status = sim.status
        while viewer.is_running():
            start = time.time()
            while not commands.empty():
                line = commands.get()
                if line.strip() == "quit":
                    return
                with viewer.lock():
                    handle(sim, line)
            with viewer.lock():
                for _ in range(4):          # 4 x 5 ms = 20 ms per frame
                    sim.step()
                draw_path(viewer.user_scn, sim.pose, sim.path)
            viewer.sync()
            if sim.status != last_status and sim.status.startswith(("arrived", "no route")):
                print(f"\n{sim.status}")
            last_status = sim.status
            time.sleep(max(0, 0.02 - (time.time() - start)))


if __name__ == "__main__":
    main()
