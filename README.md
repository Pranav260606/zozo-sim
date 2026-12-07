# Zozo MuJoCo simulation (standalone, no ROS 2)

## Run
    python3 -m venv .venv
    source .venv/bin/activate
    sudo apt install portaudio19-dev      # needed for PyAudio (microphone)
    pip install -r requirements.txt
    python3 test_sim.py       # headless tests, expect 49/49 (takes about a minute) (no mic needed)
    python3 teleop.py         # 3D window (C key: chase camera shows the bot from behind). Add --no-mic to skip the microphone.

## Voice
Say:  "Hey Zozo, go to software wing"
Places: entrance, software wing, hardware wing, mechanical wing, admin desk, work station, soldering.
Other commands: "Hey Zozo, spin" / "rotate" / "turn around", "Hey Zozo, stop"   "Hey Zozo, where are you".
"Hey Zozo" alone, then the command within 6 seconds, also works.
You can type the same sentence in the terminal that started teleop.py (no microphone needed).
Zozo drives the A* shortest path; the path length appears in the status text.
Speech recognition uses Google's web service, so it needs internet. Language: set ZOZO_LANG (default en-IN).
Zozo replies as text on screen only (no spoken reply).

## Keys and camera
Hold arrows/WASD to drive, Space stop, 1-7 go to a place, B/U block/unblock the route,
T spin the bot in place (Space stops), Y simulation speed 1x/5x/20x, H help, R reset, Esc quit.
Camera: drag with the left mouse button to orbit, scroll to zoom, Q/E orbit left/right,
F front view of the bot (follows it), C next view (room angled / room top / behind / front), V reset angle.
Voice also works for spinning: "Hey Zozo, spin" (then "Hey Zozo, stop").

## Files
| File | Job |
|---|---|
| zozo/config.py | room size, tables, destinations (edit here; ROOM_WIDTH_M is an assumption) |
| zozo/robot_model.py | your STL biped (meshes in zozo/meshes), face screen + eyes, 6 joints per leg |
| zozo/walker.py | walking gait and leg inverse kinematics |
| zozo/face.py | eye expressions (idle, blink, listening, happy, confused) |
| zozo/voice.py | wake word, place names, microphone |
| zozo/path_planning.py | A* shortest path |
| zozo/controller.py | path following (waypoints -> walk command) |
| zozo/obstacle_avoidance.py | slow/stop safety layer |
| zozo/mapping.py | occupancy grid |
| zozo/sensors.py | simulated depth sensor |
| zozo/environment.py | MuJoCo world |
| zozo/simulation.py | puts it together |

## Robot
Your STL servo biped (about 23 cm tall), loaded from your STL files: hip holders, thigh plates, knee holders,
foot links, bridge and electronics plate, plus a black face screen with cyan eyes on the front plate.
Thigh 50 mm, shin 57 mm, legs 100 mm apart (measured from your parts).
ASSUMPTIONS (zozo/config.py): MG996R-class servos, ~1.2 N*m (SERVO_TORQUE); the STLs show only pitch servos,
so hip yaw/roll and ankle roll are extra joints added so it can balance and turn; foot servo holders are not
placed; flat sole plates added under the foot links; right leg mirrors the left. It is a real physics
model: the joints are position-controlled and the robot can fall over (status shows if it does; R resets).
Walking (zozo/walker.py): shift weight over one foot, lift the other, step, repeat. Open-loop gait with
inverse kinematics; walks forward/backward, turns on the spot or while walking, and closes its feet to stop.
About 4.5 cm/s, one step per second. Press Y for 5x / 20x simulation speed.
Eyes blink, widen when it hears "Hey Zozo", smile on arrival and look confused when it does not understand.

## Limits
- The gait is slow, open-loop and tuned for a flat floor. Faster steps (tried up to 10 cm/s) became unreliable. No stairs, slopes or pushes.
- Trips are long at real speed (11 m takes about 3 minutes). Use the Y key.
- Position is MuJoCo ground truth. A real robot needs SLAM and odometry.
- Depth sensing is ideal, one height, front only. Dimensions are placeholders.
- Voice accuracy with real accents/noise is untested; the wake word may be misheard. Aliases are in zozo/voice.py.
- Person following was removed on request.
