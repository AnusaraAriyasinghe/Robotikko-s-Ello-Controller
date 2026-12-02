# REIDBOTS Mission K-391 — Project notes and what I learned

Personal reference notes for Round 01 (Webots simulation).
Last updated: 2 Dec 2026 (after the first test on a new world: the Grand Labyrinth).

---

## 1. Where the project stands

The robot **completes the whole mission in the practice world and in two variants** (one rock removed each), measured by a test-only "judge":

| World | `MISSION COMPLETE` | Final position | Rock contacts |
|---|---|---|---|
| Practice world (original) | **287 s** | ~5 mm from YELLOW centre, fully inside, stopped | 0 |
| Variant: rock "UpperRight" removed | 244 s | ~5 mm from centre, fully inside | 0 |
| Variant: rock "MidLeft" removed | 335 s | ~5 mm from centre, fully inside | 0 |
| **Grand Labyrinth** (`mission_k391_test04_grand_labyrinth.wbt`, new layout, 20 × 16 m, 14 blocking rocks) | **597 s** | 13 cm from centre, fully inside (only ~6 cm to spare) | 0 |

Time bonus: ≈ 3.8 / 5 at 287 s, ≈ 2.5 / 5 at 597 s (`5 × (1 − seconds/1200)`).

Still to do: see [section 9](#9-next-steps).

---

## 2. How to run it

### On this computer
1. Open `worlds/mission_k391_round01.wbt` in Webots R2025a. Use **File → Open World…** and browse to it; don't trust *Open Recent*.
2. The robot's `controller` field is already saved as `ello_main`.
3. Press **Reset**, then **Play**. Use fast-forward to speed things up.

### On another computer
1. Install **Webots R2025a** and **Python 3**. This project was developed with Python 3.12. Only the Python standard library is used, so there's nothing else to install.
2. Copy the **whole project folder** (`REIDBOTS_PRELIMINARY_ROUND/`), keeping `worlds/` and `controllers/` side by side. Webots finds a controller by looking in `controllers/<name>/<name>.py` next to the `worlds` folder.
3. Open the world, check that `controller` says `ello_main`, then Reset and Play.

> **Worlds must live in the project's `worlds/` folder.** Webots looks for controllers in the `controllers/` folder *next to* the world's folder. A world opened from anywhere else shows **"(No Project)"** in the title bar, and the console says *"The controller directory has not been found"*. The robot then runs a built-in placeholder and doesn't move, and the controller list only shows Webots' examples (`braitenberg`, `sumo_supervisor`…). Fix: copy the `.wbt` into `worlds/` and open it from there.

> If you start from a fresh copy of the *original* organiser package instead, its world says `controller "ello_starter"`. Copy in our `controllers/ello_main/` folder and set the field to `ello_main` (Robot node → `controller` → Select… → `ello_main` → Ctrl+S).

### Checking that the right code is running
The first console line names the controller:
```
INFO: ello_main: Starting controller: python.exe -u ello_main.py
```
| Console shows | Controller running |
|---|---|
| `t=... FOLLOW target=GREEN ...`, `JUNCTION stop ...` | `ello_main` ✅ |
| `STARTER SAMPLE ...` | `ello_starter` (organisers' demo) |
| `CALIB ...` | `ello_calibrate` (measuring tool) |

Webots re-reads the `.py` file every time the controller starts, so after editing code, press **Reset**.

---

## 3. Project files

| File | What it is | Needed to run the mission? |
|---|---|---|
| `controllers/ello_main/ello_main.py` | The robot's "brain": sensors, line following, junctions, rocks, checkpoints, final stop | **Yes** |
| `controllers/ello_main/maze_map.py` | The robot's **memory**: junctions, exits (with road lengths and pads), and the route search (`cheapest()`). No Webots code inside. | **Yes** (imported by `ello_main.py`) |
| `controllers/ello_bfs/` (`ello_bfs.py` + `maze_map.py`) | Same robot, route planner set to **BFS** costs (fewest junctions). Identical to `ello_main`. | Alternative to `ello_main` |
| `controllers/ello_dijkstra/` (`ello_dijkstra.py` + `maze_map.py`) | Same robot, route planner set to **distance-based Dijkstra** costs | Alternative to `ello_main` |
| `controllers/ello_calibrate/ello_calibrate.py` | Measuring tool: motors off, prints 1-second sensor averages | No, only for measuring |
| `controllers/ello_starter/ello_starter.py` | Organisers' original demo (untouched) | No |
| `worlds/mission_k391_round01.wbt` | The practice arena. **One change:** line 1368 `controller "ello_main"` | Yes |
| `PROJECT_NOTES.md` | This file | No |

The `__pycache__` folder is created automatically by Python and can be ignored or deleted.

### Choosing BFS or Dijkstra
Set the Robot's `controller` field (Select… → name → Ctrl+S) to one of these:

| Controller | Route planner | Practice world | Rock "UpperRight" removed | Rock "MidLeft" removed |
|---|---|---|---|---|
| Controller | Route planner | Practice world | Rock "UpperRight" removed | Rock "MidLeft" removed | **Grand Labyrinth** |
|---|---|---|---|---|---|
| `ello_main` / `ello_bfs` | BFS (fewest junctions) | 287 s | 244 s | 335 s | ✅ **597 s** |
| `ello_dijkstra` | Dijkstra (metres + junction + turn costs) | 256 s | 213 s | 335 s | ❌ 3/4 checkpoints, out of time |

Times are with all fixes up to step 13 (2 Dec 2026). Dijkstra is faster on the small practice variants but **failed the big new layout**, so BFS (`ello_main`) stays the default.

All three folders contain the **same robot code**. Only the 4 cost settings at the top of `maze_map.py` differ (`ROAD_WEIGHT`, `JUNCTION_COST`, `TURN_COST_90`, `TURN_COST_180`). Each folder has its **own** `maze_map.py`, so editing one doesn't change the others.

> **Keep them in sync.** A bug fix in `ello_main.py` or `maze_map.py` must be copied to the other folders too (keeping each folder's cost settings). Otherwise a comparison measures the bug, not the planner.

The first console line shows which version is running, e.g. `INFO: ello_dijkstra: Starting controller ...`.

---

## 4. Core ideas I learned

### 4.1 Webots basics
- **Webots** is a robot simulator: a "video game" that follows real physics.
- The **world file** (`.wbt`) describes the arena and the robot's body.
- A **controller** is a Python program, the robot's brain. Webots runs **one controller per robot**, the one named in the robot's `controller` field. Each controller is a complete, separate program; `ello_main` and `ello_calibrate` don't talk to each other.
- The starter didn't move because it deliberately set wheel speed to 0. It was only a sensor demo.

### 4.2 The control loop (all robot code works this way)
```
repeat forever:            # robot.step(16) = let 16 ms of simulated time pass
    1. SENSE  – read sensors
    2. THINK  – decide
    3. ACT    – set motor speeds
```

### 4.3 The robot's body (eLLo)
| Part | Job |
|---|---|
| 2 wheel motors | Same speed = straight; different = curve; opposite = spin in place |
| 2 wheel encoders | Count wheel rotation, giving distance travelled and how far it has turned |
| 7 IR sensors (front, pointing down) | See the black line |
| 2 colour cameras (beside the line) | See the coloured checkpoint squares |
| Front distance sensor | See rocks |
| RGB LED | Shows the next target colour |

Useful geometry: wheel radius 0.10 m, wheel spacing ~0.34 m, and the **IR bar and cameras sit 0.13 m in front of the wheels**.

### 4.4 How IR sensors work, and why black reads 100
- Real IR sensors shine invisible light down and measure how much bounces back. Light surfaces reflect a lot (high number); black absorbs it (low number).
- Webots simulates this from **how close** the surface is and **how red** its colour is (red is treated as IR reflectivity).
- Black reflects almost nothing, so it gives the minimum reading of **100 everywhere**, even on coloured squares.

### 4.5 Calibration: measure, don't guess
Calibration means placing the robot on known surfaces, recording the readings, then choosing thresholds from real data. Guessing caused real bugs here: the spec said ground reads ~290, but it actually reads ~200, and my guessed GREEN rule could never match.

**Measured values (from `ello_calibrate`):**

| Surface | IR reading | Camera R, G, B |
|---|---|---|
| Black line | **100** (everywhere) | 28, 27, 26 |
| Normal ground | 200 | 75, 37, 30 |
| START brown strip (raised 3 mm) | 291 | — |
| START zone (dark green) | ~100, like black | 30, 85, 30 |
| GREEN | 250 | 75, 132, 70 |
| BLUE | 250 | 75, 85, 146 |
| RED | 537 | 152, 33, 31 |
| YELLOW | 553 | 158, 127, 31 |

| Distance to rock | Front sensor |
|---|---|
| ≥ ~16 cm | 0 |
| ~13 cm | 190 |
| ~10 cm | 386 |
| ~7 cm | 582 |
| ~1 cm | 974 |

The front sensor only sees rocks about **15 cm** ahead (not 0.5 m as the spec says), because the rocks are dark.

**Thresholds chosen from these numbers:**
- `IR_DARK = 150`: halfway between the line (100) and the darkest other surface (200).
- `ROCK_STOP = 150`: stop about 13 cm from a rock, then reverse 10 cm before spinning, because the robot's corners swing out ~26 cm when it turns.
- Colours: **nearest match**. Each RGB reading is compared with the measured table, and the closest entry wins, or "unknown" if nothing is within 40.

### 4.6 Line following and KP
```
err  = where the line is under the sensors (0 = centre, + = left, − = right)
turn = KP × err  (+ KD × how fast err is changing)
left wheel = speed − turn,  right wheel = speed + turn
```
- **KP = steering strength.** Too low and it drifts off on bends; too high and it wobbles and jerks. **2.2** works well.
- **Lesson:** changing KP changed the *route*. Before junction logic existed, the route was decided by an accidental tug-of-war between the main line and side branches. A lucky route at KP = 8 wasn't a solution; it would fail on other maps.

### 4.7 State machines
The robot is always in exactly **one state**, and each state has one small job:

| State | Job |
|---|---|
| `FOLLOW` | Follow the line; watch for junctions, line loss and rocks |
| `ALIGN` | Drive 13 cm so the wheels sit on the junction |
| `PIVOT` | Spin in place until the sensors find a line |
| `LOST` | Line vanished: creep forward 6 cm to confirm a dead end |
| `BACK_UP` | Reverse away from a rock, or back onto the junction just left (after a nearby rock, dead end or wrong pad) |
| `FINISH` | Roll onto the centre of YELLOW |
| `DONE` / `STUCK` / `TIMEOUT` | Stopped (wheels at 0) |

### 4.8 The junction routine
1. **Notice:** an outer sensor (far left or far right) goes dark.
2. **Align:** drive 13 cm so the wheels are on the junction.
3. **Look:** is there still line straight ahead? List the exits.
4. **Remember + decide + turn.**

A spin stops only when **all** of these are true:
- the sensors show a **line-shaped** pattern: 1–3 dark sensors in the middle, with both ends light. That stops big dark areas, like the START zone, from fooling it;
- it has turned far enough: at least 54° for a 90° turn, and 144° for a U-turn;
- the line is on the side it's **turning towards**. Spinning left, a new line appears in the centre or on the left; a line on the right is one being *left behind*. This stopped U-turns locking onto a side road.

**If the planned line isn't there** (the exit was a "phantom"), the robot doesn't give up. It marks that exit as not there, keeps turning until it finds *any* line, and uses its heading to work out which exit it's now on. It only stops if a full circle finds nothing.

**Rock or dead end right after a junction:** reverse straight back onto the junction and decide again there. A U-turn would carry it back over the junction without noticing it.

### 4.9 Odometry (knowing where you are)
- Wheel distances become position (x, y) and heading. It's like walking with your eyes closed and counting steps.
- "East" means the direction the robot faced at the start: the robot's own compass.
- **Errors build up** with every wheel slip. Two corrections keep it accurate:
  1. On a grid maze, after 30 cm of steady following, round the heading to the nearest E/N/W/S (if within 20°).
  2. **Use what you know:** after choosing "take the north exit" and following it, the robot *must* be facing north. Reset the heading to that, which fixes even 25° errors after slippery spins.
- **Systematic vs. random error:** almost every turn needs about 8° of correction in a consistent direction. That points to a slightly wrong constant (probably `WHEEL_BASE`), not random noise.

### 4.10 Memory: the maze as a graph
- **Node** = a junction, remembered by its (x, y).
- **Exit** = a direction leaving a node, marked one of:
  - `unexplored`: not tried yet;
  - `open`: leads to node #n;
  - `blocked`: rock;
  - `dead end`;
  - `deferred`: a pad that wasn't the target is on it, so explore it later;
  - `resumed`: a deferred line now being driven for real.

  Exits also remember the **pads** seen along them.
- Reading the map print-out:
  `#3 (3.48, 2.60) [W=open->#4, N=blocked, S=open->#2 {BLUE}]` means "junction 3 is 3.48 m east and 2.60 m north of the start. West leads to junction 4, north is blocked by a rock, and south leads to junction 2 with BLUE on that road."

### 4.11 Decision-making
Decisions are just `if/else` rules applied to memory (`choose()` in `maze_map.py`), in this order:
1. **Target pad already seen?** Plan the shortest known route to it, even along a deferred, blocked or dead-end line it was seen on.
2. **Otherwise explore:** take an unexplored exit here (straight, then left, then right).
3. **Nothing unexplored here?** Travel to the nearest junction that still has one.
4. **Nothing unexplored anywhere?** Resume the nearest **deferred** line.
5. **Nothing left at all?** Stop safely.

Blocked and dead-end exits are never retried, except to reach a pad that was seen on them.

**Deferring a wrong-pad line** (your idea, step 11). The robot is exploring a line for the **first time** and confirms a pad that isn't the target. It then:
- marks the line `deferred`;
- goes back to the junction it came from: reverses onto it if the pad is within 0.5 m (pads often sit right next to junctions), otherwise U-turns;
- tries other exits first.

The line is driven later, either when that pad becomes the target or when nothing unexplored is left. A line is never deferred twice.

**Why it works:** the robot must come back to *every* pad anyway, so exploring beyond a wrong pad is cheaper when it returns for that pad. It cut mission times by 96–178 s on all 3 test worlds.

**Code:** the `DEFER` block in `FOLLOW` (`ello_main.py`), the `wrong_pad = True` flag in `check_colors()`, and the `DEFERRED` step in `choose()`.

**Breadth-first search (BFS):** look at all junctions one road away, then two roads away, and so on. The first one that matches is the nearest.

**Dijkstra's algorithm:** the standard shortest-path algorithm. Every road has a *cost* (for example its length in metres), and Dijkstra finds the cheapest total. **BFS is Dijkstra where every road costs the same.** Our search function (`cheapest()` in `maze_map.py`) is Dijkstra, and the cost constants at the top of the file choose how it behaves:

| Setting | BFS-style (used now) | Distance-based Dijkstra (tested) |
|---|---|---|
| `ROAD_WEIGHT` (per metre) | 0 | 1.0 |
| `JUNCTION_COST` | 1 | 0.25 |
| `TURN_COST_90` / `TURN_COST_180` | ~0 (tie-break only) | 0.40 / 0.90 |

Turn costs depend on which way the robot is facing, so each step of the search is a pair (junction, facing direction).

**A\*** is Dijkstra plus a hint about where the goal is. It's useless for finding pads, because we don't know where they are, and the maze is small enough that Dijkstra is already instant.

### 4.11b Robot memory safety
- **A road already driven can't have a rock on it** (rocks don't move). A rock reading there must be a rock *beside* the track, so it's ignored.
- **Rock filter:** a rock counts only if it's seen for 3 frames in a row **while the robot is lined up** on the line. A rock beside the track, seen mid-turn, doesn't count.
- **Never overwrite a known link:** if memory says "this road leads to #4", a later arrival at #6 via that road means the robot actually took a different line. Keep the old link and print `MAP WARNING`. One wrong link can cut the map in two.

### 4.12 Checkpoints
- A pad counts when **both cameras** show the same pad colour for **6 frames in a row**. The cameras are 12 cm either side of the line, so "both" means the robot is really on the pad, on a line that crosses it. If only one camera sees a pad, the line runs *beside* the pad: that's not a visit, and it isn't remembered (step 13).
- **Arming:** after START or a pad, the cameras must see plain ground for 15 frames before another pad can count. This prevents counting the START zone or counting a pad twice.
- Out-of-order pads don't score, but they **are remembered** for later. On a line explored for the first time, the line is also **deferred** (see 4.11).
- **Final stop:** drive 0.49 m from the moment the cameras touch YELLOW (0.13 m from cameras to wheels + 0.36 m to the pad centre).

### 4.13 Testing lessons
- **Test like a judge.** The robot printing `MISSION COMPLETE` proves nothing. My headless tests used a separate *judge* program (test-only, never in the project) that checked the real position and rock contacts from outside.
- **Make sure you're running what you think you're running.** Headless test copies once appeared in Webots' *Open Recent* list with identical names, and I ran old code by mistake. Open worlds by path, and check the `controller` field and the first console line.
- **Change one thing at a time** and look at the log, especially `JUNCTION stop`, `DECISION`, `CHECKPOINT` and `PAD` lines.
- **Measure before optimising.** Adding up time per state showed 75% of the run was spent searching for GREEN, and that spins + junction creeps were about 28%.
- **One test run can't fairly compare two algorithms.** The first BFS vs Dijkstra comparison was decided by a *bug*: a false rock alarm cut the BFS robot's map in two, so it explored blindly and got lucky. Fair comparison = same code except the one thing being compared, on **several** worlds.
- **"Smarter on paper" isn't always faster.** Distance-based Dijkstra was tested and wasn't faster than BFS (see 4.11), so we kept BFS. The data decides.
- **Bugs hide in rare situations.** Every new test world found a new bug (false rock alarm, U-turn onto the wrong line, offset junction). That's why testing on several layouts matters so much for the hidden worlds.
- **When an experiment fails, find out *why* before judging the idea.** "Defer the wrong-pad line" first scored 0/3, but only because of a missing "near the junction" case. Once that was fixed, it became the biggest speed gain so far.
- **Predictions can be wrong, so measure.** I predicted deferring would be slightly slower. It was 25–42% faster, because I had missed that the robot must return to every pad anyway.

### 4.14 Exploring is mostly luck, so don't tune to one map
With no clues where the pads are, no algorithm knows which way GREEN is. In the practice world GREEN is 2 m north of the first junction, but "prefer straight" sends the robot east first. Switching to "prefer left" would be faster *here* but no better on unseen maps. It's the same trap as KP = 8. Only make changes that help on **any** map.

---

## 5. What we built, step by step

| Step | What happened | Key lesson |
|---|---|---|
| 1. First movement | Wrote `ello_main` with line following | The starter was a demo with speed 0 |
| 2. KP experiment | KP changed the whole route | No decisions yet, only an accidental tug-of-war |
| 3. Calibration | Built `ello_calibrate`, measured every surface and rock distance | Spec values were wrong; measure first |
| 4. Calibrated values | Fixed threshold 150, nearest-colour matching, earlier rock stop + reverse | GREEN finally detected |
| 5. Junctions & dead ends | Notice → align → look → decide → turn | It went in circles without memory |
| 6. Memory | `maze_map.py`, odometry, rock-near-junction fix, straight-line heading snap | Drift is the enemy of maps |
| 7. Pads & finish | Pad memory, route to target, distance-based final stop, heading reset per line | Full mission completed (395 s) |
| 8. Speed analysis | Time-per-state breakdown | 75% of time = finding GREEN; spins + creeps ≈ 28% |
| 9. Dijkstra experiment | Road lengths recorded; Dijkstra search; fair test on 3 worlds | Not faster, so kept BFS costs. Found and fixed 4 robustness bugs on the way. Now 383 s, and 3/3 worlds pass |
| 10. "Backtrack on wrong pad" experiment | On an out-of-order pad: mark the road as a dead end, U-turn to the last junction (tested in a scratch copy only) | **Rejected: 0/3 worlds completed.** Pads sit on corridors that are often the only way through, so the robot walled itself in. A wrong colour gives no clue about direction, and the handbook says pads must not be treated as blocked routes. Remembering the pad and coming back later (what we already do) is better |
| 11. "Defer the wrong-pad road" experiment (your idea) | On an out-of-order pad on a road explored for the first time: mark it **deferred** (not dead), go back to the junction (reverse onto it if the pad is close, else U-turn) and try other exits first. Deferred roads are used when their pad becomes the target, or when nothing unexplored is left. Tested in a scratch copy | **Big improvement: 383→287 s, 422→244 s, 374→252 s**, 3/3 complete, 0 rock contacts. The first attempt failed only because the pad was right next to a junction; it needed the same "reverse onto the junction" handling as rocks and dead ends. Why it works: the robot **must come back to every pad later anyway**, so exploring beyond a wrong pad is cheaper when it returns for it |
| 12. Deferring added to the project | Added to all three folders (`ello_main`, `ello_bfs`, `ello_dijkstra`); all 9 combinations of controller × world tested | 9/9 complete, 0 rock contacts. BFS 287 / 244 / 252 s, Dijkstra 293 / 251 / 252 s, so BFS is still the default |
| 13. First new layout: Grand Labyrinth | New 20 × 16 m world with pads moved, 14 blocking rocks, YELLOW on a short stub next to a line. Found: YELLOW counted when one camera grazed the pad from a line running *beside* it, so the robot stopped 28 cm outside the pad (−15 points). Fix: a pad counts only if **both** cameras see it | BFS: 597 s, inside YELLOW, 0 contacts. Dijkstra: didn't find YELLOW within 20 min. A **new layout found a new, expensive bug** that the practice world could never show. Practice times shifted (noML 252 → 335 s) because one-camera "visits" no longer count; correctness over luck |

---

## 6. Bugs we hit and how they were fixed

| Bug | Cause | Fix |
|---|---|---|
| Robot drove blind off the track | Assumed ground = 290; really 200 | Calibrate; fixed threshold 150 |
| GREEN never detected | Guessed rule "green > 150"; real GREEN = 132 | Nearest-measured-colour matching |
| Stuck flickering at START | Dark-green START zone looks like black to IR | "Line-shaped" check for locking on after a spin |
| Could clip rock when turning | Stopped only ~9 cm away | Stop at ~13 cm, reverse 10 cm first |
| Same loop forever | No memory | Junction map + explore unexplored exits |
| Rock right after a junction confused the map | Robot never "arrived back" at the junction | Reverse exactly onto the junction and re-decide there |
| Duplicate junctions | Position drift (38 cm) | Heading snap during straight following |
| Heading 25° off after a spin | Wheel slip during pivots | Reset heading to the chosen line's direction |
| My test didn't show GREEN | Webots had an old test copy open (*Open Recent*) | Open by path; check controller and first console line |
| A road already driven was marked "blocked" | Front sensor saw a rock *beside* the track while still turning | Rock must be seen 3 frames in a row while lined up; never block a road already driven |
| U-turn locked onto a side road | Stopped turning at 109° on a line it was leaving | U-turn minimum 144°; only accept a line on the side being turned towards |
| Dead end right after a junction lost the junction | U-turn carried the robot back over it unnoticed | Reverse onto the junction and re-decide (same as rocks) |
| One wrong turn cut the map in two | A wrong link overwrote a correct one | Never overwrite a known link; print `MAP WARNING` |
| Stopped at an "offset junction" (two junctions 10 cm apart) | Phantom exits; the turn found no line | Turn recovery: mark the exit as not there, keep turning to any line, identify the exit by heading |
| Stopped 28 cm outside YELLOW (Grand Labyrinth) | A line running *beside* the pad let one camera see yellow; it counted as a visit | Both cameras must see the pad colour |
| First "defer" attempt: 0/3 worlds, heading 45° off | Wrong pad seen while still turning on the junction; the U-turn looked for a line that doesn't exist and slipped on the pad | Pad within 0.5 m of the junction: reverse onto the junction and re-decide (same as rocks and dead ends) |

---

## 7. Competition rules to remember (from the handbook)

- **Python only**, Webots **R2025a**, no internet or external services when judged.
- Do **not** modify the robot, sensors, physics or world geometry. All behaviour lives in our controller.
- Don't use the extra cameras in the world (`front_camera`, `down_camera`, `line_*_camera`).
- Start in START with the target and LED = GREEN. Visit **GREEN → RED → BLUE → YELLOW**. At YELLOW, have the whole footprint inside, wheels stopped, and report **MISSION COMPLETE**.
- Stay on the line (no shortcuts), stop before rocks, and **never spin forever**. Stop safely instead.
- No preloaded maps or fixed routes. It must work on **3 unseen layouts**, which may include **curves** and **lines crossing the pads in both directions**.
- **Scoring (100):** checkpoints 60 (10/15/15/20), final position 15, navigation 10, obstacle safety 10, time bonus 5 = `5 × (1 − seconds/1200)`.
- **Run limit 20 minutes** of simulation time.
- **Submit:** controller source, a README (language/version, build/run steps, dependencies, entry point), and a **screen-recorded video** of the robot in Webots.

---

## 8. Settings worth knowing (top of `ello_main.py`)

| Setting | Value | Meaning |
|---|---|---|
| `BASE_SPEED` | 4.0 | Wheel speed while following (rad/s; 4.0 ≈ 0.4 m/s) |
| `KP` / `KD` | 2.2 / 6.0 | Steering strength / damping |
| `TIME_LIMIT` | 0 | Stop after N seconds (0 = no limit). **Set to ~1150 before submitting.** |
| `IR_DARK` | 150 | Below this = on the line |
| `ROCK_STOP` | 150 | Front reading that means "rock ~13 cm ahead" |
| `COLOR_PROTOTYPES` | table | Measured colours for nearest-match recognition |
| `NODE_MERGE_DIST` (maze_map) | 0.35 m | Closer than this to a known junction = same junction |
| `ROAD_WEIGHT`, `JUNCTION_COST`, `TURN_COST_*` (maze_map) | 0, 1, ~0 | Route-search costs: BFS-style now (see 4.11) |
| `ROCK_FRAMES`, `ROCK_ALIGNED_ERR` | 3, 1.0 | Rock filter: frames in a row, and how lined up the robot must be |
| `UTURN_MIN_FRACTION` | 0.8 | A U-turn must rotate ≥ 144° before locking onto a line |

---

## 9. Next steps

0. **Final stop margin.** In the Grand Labyrinth the robot stopped 13 cm past the YELLOW centre (only ~6 cm from failing). The junction there is 3 cm from the pad's edge, so the cameras were already over the pad when the robot turned onto it, and "0.49 m from the pad edge" overshot. A more robust idea: drive until the cameras *leave* YELLOW, then reverse to the centre (works however the robot entered).
1. **Hidden-layout robustness (most important).** First new layout done (Grand Labyrinth, step 13). Still needed: curves, lines crossing pads in both directions, more pad/rock arrangements. Build test worlds with curves, crossings on pads, and **moved pads and rocks**. Check junctions, turns and the final stop all still work. Each new world so far has found a new bug. This also matters for deferring: all 3 current test worlds share the same pad positions, so its gain must be confirmed on layouts with pads elsewhere.
2. ~~Turn recovery~~: **done** (step 9).
3. **Speed / time bonus.** Dijkstra didn't help (step 9); deferring did (261 s average over the 3 worlds, down from 393 s). The remaining ideas, safest first:
   - drive straight through *known* junctions without stopping;
   - faster creep (`SLOW_SPEED`) and spin (`TURN_SPEED`) speeds, tested on every world;
   - "speed scheduling": faster on roads already driven, after measuring rock stopping distance.
4. **Calibrate `WHEEL_BASE`** to remove the consistent ~8° turn error.
5. **Safety limit:** `TIME_LIMIT ≈ 1150`.
6. **Submission:** move the code into `controllers/ello_starter/` (the judges' worlds probably use that name; confirm with organisers), write the README, and record the video.

Open questions for the organisers:
- Do hidden worlds keep `controller "ello_starter"`?
- The handbook's "Final approach" rule repeats the safety text. What is the real rule?
- Page 6 says pad recognition "must not force an unnecessary turn". Is turning back on purpose at an out-of-order pad (deferring that line to explore later) acceptable as a route decision?

---

## 10. Glossary

| Term | Meaning |
|---|---|
| Controller | The Python program that runs the robot |
| Calibration | Measuring real sensor values to choose thresholds |
| Threshold | A cut-off number, e.g. "below 150 = line" |
| KP / KD | Steering strength / damping in the line follower |
| Error (`err`) | How far the line is from the centre of the sensor bar |
| State machine | Program organised as modes, with rules for switching between them |
| Odometry | Working out position from wheel rotation |
| Drift | Slowly growing error in the odometry estimate |
| Node / exit / edge | Junction / direction leaving it / road between two junctions |
| BFS | Breadth-first search: check nearest options first |
| Dijkstra | Shortest-path search where each road has a cost; BFS is the special case "every road costs 1" |
| A\* | Dijkstra plus a hint towards a *known* goal position |
| Phantom exit | An exit the robot thinks it saw but that doesn't really exist |
| Wrong pad | A checkpoint that isn't the current target (out of order) *right now*; it becomes the right pad later |
| Deferred line | A line with a wrong pad on it, put off to explore later |
| Offset junction | Two junctions very close together (here 10 cm), joined by a tiny jog |
| False alarm | A sensor reporting something that isn't really there (e.g. a rock beside the track) |
| Headless | Running Webots without a window, for automated tests |
| Supervisor | Special Webots controller that can see everything. Used only for testing, **never** for navigation |
