# Robotikko's Ello-Controller

An autonomous navigation controller for the **eLLo** robot, written by **Team Robotikko** for the **REIDBOTS 2026 Preliminary Round (Mission K-391)**, organised by the UCSC Robotics & Automation Society.

eLLo starts in an unknown line maze in Webots. It has to find and visit four floor checkpoints in order (**GREEN → RED → BLUE → YELLOW**), then stop fully inside YELLOW. The route isn't given in advance, so the controller works it out from sensor readings while it drives.

## 1. Team and entry point

| | |
|---|---|
| Team | Robotikko |
| Controller entry point | `controllers/ello_main/ello_main.py` (Webots controller name: `ello_main`) |
| Required helper module | `controllers/ello_main/maze_map.py` (same folder, imported by `ello_main.py`) |

## 2. Language and dependencies

- **Python 3** (the Python used by Webots R2025a).
- Only the Python standard library (`math`, `sys`, `heapq`, `itertools`) and the Webots `controller` module.
- No pip packages, no internet access, no external services.

## 3. How to run in Webots R2025a

1. Install **Webots R2025a** and make sure Python is set up in Webots (Tools → Preferences → Python command).
2. Clone or extract this repository. Keep the `worlds` and `controllers` folders side by side.
3. Open `worlds/mission_k391_round01.wbt` in Webots.
4. The robot's `controller` field is already set to `ello_main`. For any other world, select the eLLo robot and set its `controller` field to `ello_main`. The world must sit in this project's `worlds/` folder so Webots can find the controller.
5. Press **Run**. The robot drives on its own and prints `MISSION COMPLETE` after it stops inside YELLOW.

No build step is needed, because Python controllers run directly.

## 4. Arguments and configuration

- No command-line arguments are needed. Leave `controllerArgs` empty.
- No per-world configuration is needed. The same code runs on every layout.
- Optional: `TIME_LIMIT` near the top of `ello_main.py` makes the robot stop by itself after that many simulated seconds (`0` = no limit).

## 5. How it works

The controller is a **state machine**. At any moment the robot is in exactly one state (follow, align, pivot, back up and so on), and each state decides when to switch to the next.

- **Line following:** the 7 downward IR sensors find where the black line sits under the robot. A PD controller steers to keep it centred.
- **Junction decisions:** the outer IR sensors detect a junction. The robot lines its wheels up on it, checks which exits exist and records the junction in a map it builds as it drives (`maze_map.py`). It works out its position from wheel encoders (odometry) and snaps its heading to the maze grid. It plans with **BFS** (fewest junctions) to the nearest unexplored exit or to a known pad.
- **Obstacle recovery:** the front distance sensor spots a rock about 13 cm before contact. The robot stops, reverses, turns around, marks that branch as **blocked** and re-plans from the last junction.
- **Checkpoint recognition:** both floor cameras compare their colour with calibrated pad colours. A pad counts only when **both cameras** agree for several frames in a row, and it can't count twice. A pad seen out of order doesn't advance the mission, but its location is remembered so the robot can drive straight back later. The RGB LED always shows the current target colour.
- **Finish:** on YELLOW the robot drives until its wheels are over the centre of the pad, stops both motors and prints `MISSION COMPLETE`.

## Repository contents

| Path | What it is |
|---|---|
| `controllers/ello_main/` | **Submitted controller** (BFS route planning) |
| `controllers/ello_bfs/`, `controllers/ello_dijkstra/` | Alternative planner versions used for comparison |
| `controllers/ello_calibrate/` | Tool that prints raw sensor and camera readings for calibration |
| `controllers/ello_starter/` | The organisers' original starter controller |
| `worlds/mission_k391_round01.wbt` | Official practice world |
| `worlds/mission_k391_test04_grand_labyrinth.wbt` | Extra test world |
| `docs/` | Organiser documentation (robot spec, rules, submission guide, troubleshooting) |
| `PROJECT_NOTES.md` | The team's development log and test results |
