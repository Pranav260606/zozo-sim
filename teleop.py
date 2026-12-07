"""Zozo in the Chakra Robotics room. Voice: say "Hey Zozo, go to software wing".

Run:  python3 teleop.py            (microphone + typing in the terminal both work)
      python3 teleop.py --no-mic   (typing in the terminal only)
"""
import queue
import sys
import threading
import time
import glfw
import mujoco
from zozo import config as C
from zozo.simulation import Simulation
from zozo.visualization import draw_path
from zozo.voice import Interpreter, VoiceListener, apply

PLACES = list(C.LOCATIONS)
DRIVE_V, REVERSE_V, TURN_W = 0.10, -0.10, 0.35

KEYS = [("VOICE", "Hey Zozo + go to <place> / spin / stop"),
        ("HOLD Up / W", "forward"), ("HOLD Down / S", "backward"),
        ("HOLD Left / A", "turn left"), ("HOLD Right / D", "turn right"), ("Space", "stop"),
        *[(str(i + 1), f"go to {C.LABELS[p]}") for i, p in enumerate(PLACES)],
        ("B", "block path"), ("U", "remove block"),
        ("T", "spin the bot (Space stops)"), ("Y", "sim speed 1x / 5x / 20x"),
        ("Mouse drag", "orbit the camera"), ("Scroll", "zoom"), ("Q / E", "orbit left / right"),
        ("F", "front view of the bot"), ("C", "next camera view"), ("V", "reset camera angle"),
        ("H", "show / hide help"), ("R", "reset"), ("Esc", "quit")]
VIEWS = ["room (angled)", "room (top)", "behind Zozo", "Zozo front"]
HELP_LEFT = "\n".join(k for k, _ in KEYS)
HELP_RIGHT = "\n".join(v for _, v in KEYS)


class Teleop:
    def __init__(self, listener, texts):
        self.listener, self.texts = listener, texts
        self.interp = Interpreter()
        self.view, self.show_help, self.speed = 0, True, 1
        self.dragging, self.last_cursor = False, (0.0, 0.0)
        self.reset_camera()
        self.pressed = []
        self.heard = ""
        self.reset()

    def reset_camera(self):
        self.az, self.el, self.zoom = 0.0, 0.0, 1.0       # offsets from the current view

    def on_mouse_button(self, window, button, action, mods):
        if button == glfw.MOUSE_BUTTON_LEFT:
            self.dragging = action == glfw.PRESS
            self.last_cursor = glfw.get_cursor_pos(window)

    def on_cursor(self, window, x, y):
        if self.dragging:
            self.az -= (x - self.last_cursor[0]) * 0.4
            self.el -= (y - self.last_cursor[1]) * 0.3
        self.last_cursor = (x, y)

    def on_scroll(self, window, dx, dy):
        self.zoom = min(3.0, max(0.25, self.zoom * 0.9 ** dy))

    def place_camera(self, cam):
        x, y, yaw = self.sim.pose
        yaw_deg = yaw * 180 / 3.141592653589793
        if self.view == 2:                                   # behind Zozo
            look, dist, el, az = (x, y, 0.12), 0.95, -20, yaw_deg
        elif self.view == 3:                                 # in front of Zozo, looking at its face
            look, dist, el, az = (x, y, 0.13), 0.80, -8, yaw_deg + 180
        elif self.view == 1:                                 # whole room from above
            look, dist, el, az = C.CAM_LOOKAT, C.CAM_DISTANCE, -89, 90
        else:                                                # whole room, angled
            look, dist, el, az = C.CAM_LOOKAT, C.CAM_DISTANCE, -55, 90
        cam.lookat[:] = look
        cam.distance = dist * self.zoom
        cam.azimuth = az + self.az
        cam.elevation = min(-2.0, max(-89.0, el + self.el))

    def reset(self):
        self.sim = Simulation()
        self.driving = False
        self.message = ""

    def on_key(self, window, key, scancode, action, mods):
        if action == glfw.PRESS or (action == glfw.REPEAT and key in (glfw.KEY_Q, glfw.KEY_E)):
            self.pressed.append(key)

    def command(self, key, window):
        sim = self.sim
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key == glfw.KEY_SPACE:
            sim.stop()
        elif glfw.KEY_1 <= key < glfw.KEY_1 + len(PLACES):
            sim.goto(PLACES[key - glfw.KEY_1])
            self.message = ""
        elif key == glfw.KEY_B:
            ok = sim.mode == "GOTO" and sim.block_path()
            self.message = "box placed" if ok else "start a longer trip first, then press B"
        elif key == glfw.KEY_U:
            sim.clear_block()
            self.message = "box removed"
        elif key == glfw.KEY_H:
            self.show_help = not self.show_help
        elif key == glfw.KEY_C:
            self.view = (self.view + 1) % len(VIEWS)
            self.reset_camera()
        elif key == glfw.KEY_F:
            self.view = 3
            self.reset_camera()
        elif key == glfw.KEY_V:
            self.reset_camera()
        elif key == glfw.KEY_Q:
            self.az -= 15
        elif key == glfw.KEY_E:
            self.az += 15
        elif key == glfw.KEY_Y:
            self.speed = {1: 5, 5: 20, 20: 1}[self.speed]
        elif key == glfw.KEY_T:
            if sim.mode == "SPIN":
                sim.stop()
            else:
                sim.spin()
            self.message = ""
        elif key == glfw.KEY_R:
            self.reset()

    def handle_text(self, text, window):
        """Text from the microphone or the terminal."""
        if text.strip().lower() in ("quit", "exit"):
            glfw.set_window_should_close(window, True)
            return
        cmd = self.interp.interpret(text, time.time())
        self.heard = f'Heard: "{text.strip()}"'
        self.message = apply(self.sim, cmd) if cmd else 'Say "Hey Zozo" first'

    def manual(self, down):
        """down(key) -> True while held. Releasing all keys stops the robot."""
        fwd = down(glfw.KEY_UP) or down(glfw.KEY_W)
        back = down(glfw.KEY_DOWN) or down(glfw.KEY_S)
        left = down(glfw.KEY_LEFT) or down(glfw.KEY_A)
        right = down(glfw.KEY_RIGHT) or down(glfw.KEY_D)
        v = DRIVE_V if fwd and not back else REVERSE_V if back and not fwd else 0.0
        w = TURN_W * (int(left) - int(right))
        if fwd or back or left or right:
            if not self.driving or self.sim.mode != "MANUAL" or self.sim.manual != (v, w):
                self.sim.drive(v, w)
                self.sim.next_control = self.sim.d.time   # react immediately
            self.sim.manual_until = self.sim.d.time + 0.2
            self.driving = True
        elif self.driving:
            self.sim.stop()
            self.sim.next_control = self.sim.d.time
            self.driving = False


def read_terminal(texts):
    while True:
        try:
            line = input()
        except EOFError:
            return
        if line.strip():
            texts.put(line)


def main():
    texts = queue.Queue()
    listener = VoiceListener(texts)
    if "--no-mic" not in sys.argv:
        print("Starting microphone (stay quiet for 1 second)...")
        listener.start()
    mic_note = "microphone ON" if listener.on else f"microphone OFF: {listener.error}"
    print(f"Voice: {mic_note}")
    print('You can also TYPE here, e.g.:  hey zozo go to software wing')
    threading.Thread(target=read_terminal, args=(texts,), daemon=True).start()

    if not glfw.init():
        raise SystemExit("Could not start GLFW. Run this from your desktop terminal.")
    window = glfw.create_window(1280, 820, "Zozo - Chakra Robotics", None, None)
    if not window:
        glfw.terminate()
        raise SystemExit("Could not open a window (OpenGL problem).")
    glfw.make_context_current(window)
    glfw.swap_interval(0)

    app = Teleop(listener, texts)
    glfw.set_key_callback(window, app.on_key)
    glfw.set_mouse_button_callback(window, app.on_mouse_button)
    glfw.set_cursor_pos_callback(window, app.on_cursor)
    glfw.set_scroll_callback(window, app.on_scroll)
    option, cam = mujoco.MjvOption(), mujoco.MjvCamera()
    option.label = mujoco.mjtLabel.mjLABEL_SITE            # show destination names
    built_for, last = None, time.time()

    while not glfw.window_should_close(window):
        frame_start = time.time()
        glfw.poll_events()
        while app.pressed:
            app.command(app.pressed.pop(0), window)
        while not texts.empty():
            app.handle_text(texts.get(), window)
        if built_for is not app.sim:                       # first frame and after reset
            scene = mujoco.MjvScene(app.sim.m, maxgeom=2000)
            context = mujoco.MjrContext(app.sim.m, mujoco.mjtFontScale.mjFONTSCALE_100)
            built_for = app.sim
        app.manual(lambda k: glfw.get_key(window, k) == glfw.PRESS)

        sim = app.sim
        elapsed, last = min(frame_start - last, 0.05) * app.speed, frame_start
        target = sim.d.time + elapsed
        while sim.d.time < target:
            sim.step()

        app.place_camera(cam)

        mic = "microphone ON" if listener.on else f"microphone OFF ({listener.error})"
        if listener.on and listener.error:
            mic = f"microphone: {listener.error}"
        viewport = mujoco.MjrRect(0, 0, *glfw.get_framebuffer_size(window))
        mujoco.mjv_updateScene(sim.m, sim.d, option, None, cam,
                               mujoco.mjtCatBit.mjCAT_ALL, scene)
        draw_path(scene, sim.pose, sim.path, reset=False)
        mujoco.mjr_render(viewport, scene, context)
        mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT, viewport,
                           HELP_LEFT if app.show_help else "H",
                           HELP_RIGHT if app.show_help else "help", context)
        mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, viewport,
                           f"{sim.status}\n{sim.location_name()}\n{app.heard}\n{app.message}\n{mic}\ncamera: {VIEWS[app.view]}   speed: {app.speed}x",
                           "", context)
        glfw.swap_buffers(window)
        time.sleep(max(0.0, 1 / 60 - (time.time() - frame_start)))

    glfw.terminate()


if __name__ == "__main__":
    main()
