# eLLo main controller — REIDBOTS Mission K-391, Round 01.
#
# VERSION: ello_dijkstra - route planner uses distance-based Dijkstra
#          (road metres + junction and turn costs, see maze_map.py).
#
# What it does:
#   * follows the black line (IR sensors + steering controller)
#   * NOTICES junctions, ALIGNS its wheels on them, LOOKS for exits,
#     REMEMBERS them, DECIDES where to go, and TURNS (with recovery if the
#     planned line is not there)
#   * handles dead ends and rocks (backs onto the junction and re-decides when
#     they are right next to one; ignores rocks beside roads already driven)
#   * recognises the coloured checkpoints in order, remembers pads seen out of
#     order, and later drives straight back to them
#   * DEFERS a line with a wrong (out-of-order) pad: goes back and explores
#     other exits first, because it must return to that pad later anyway
#   * stops with its wheels on the centre of YELLOW and prints MISSION COMPLETE
#
# MEMORY and route planning live in maze_map.py (same folder, required).
#
# The program is a "state machine": at any moment the robot is in exactly one
# state (FOLLOW, ALIGN, PIVOT ...). Each state has its own small job and
# decides when to switch to another state.

from controller import Robot, Camera
import math
import sys

from maze_map import (MazeMap, OPEN, BLOCKED, DEAD_END, UNEXPLORED, DEFERRED,
                      RESUMED, wrap, compass)

# ---------------- tunables ----------------
BASE_SPEED = 4.0          # rad/s while following (max 8)  -> 0.4 m/s
SLOW_SPEED = 2.0          # rad/s for careful moves (align, dead-end check)
TURN_SPEED = 2.5          # rad/s per wheel while spinning in place
MAX_SPEED = 7.5
KP = 2.2                  # steering strength
KD = 6.0                  # damping: reacts to how fast the error changes
LOG_PERIOD = 1.0          # seconds between status lines
TIME_LIMIT = 0         # stop after this many simulated seconds (0 = no limit)

# --- robot geometry (docs/ROBOT_SPEC.md) ---
WHEEL_RADIUS = 0.10       # m
WHEEL_BASE = 0.34         # m, distance between the two wheels
SENSOR_AHEAD = 0.13       # m, IR bar and cameras are this far in front of the wheels

# --- junction / turn behaviour ---
JUNCTION_FRAMES = 2       # outer sensor must be dark this many frames in a row
NODE_COOLDOWN = 0.20      # m to drive after a junction before detecting another
DEADEND_CHECK = 0.06      # m to creep forward after losing the line before calling it a dead end
TURN_MIN_FRACTION = 0.6   # a 90 deg turn must rotate at least 54 deg before it may lock on
UTURN_MIN_FRACTION = 0.8  # a U-turn must rotate at least 144 deg before it may lock on
TURN_EXTRA = math.radians(50)  # give up if we rotate this much past the target
HEADING_SNAP = math.radians(20)  # round the heading to the nearest 90 deg if it is
                                 # within this much (removes drift)
STRAIGHT_SNAP_DIST = 0.30        # m of steady, centred line following before snapping
PAD_SIZE = 0.72                  # m, every checkpoint square
FINAL_DIST = SENSOR_AHEAD + PAD_SIZE / 2   # 0.49 m: pad edge -> wheels on pad centre
ROCK_NEAR_NODE = 0.50           # m: a rock this close after leaving a junction is
                                 # handled by reversing onto the junction and re-deciding

# --- values from calibration (2026-11-30, ello_calibrate) ---
# IR: black line = 100 on every surface; darkest non-line surface = 200 (ground).
IR_DARK = 150.0           # reading below this = sensor is on the black line
IR_VALID_MIN = 20.0       # readings outside this range are invalid
IR_VALID_MAX = 990.0
# Front sensor vs rock: 0 beyond ~15 cm, then about 1000 - 65 x (cm to rock).
ROCK_STOP = 150.0         # ~13 cm from the rock
BACKUP_DIST = 0.10        # m to reverse before turning around
ROCK_FRAMES = 3           # rock must be seen this many frames in a row ...
ROCK_ALIGNED_ERR = 1.0    # ... while the line is this close to centre (robot lined up),
                          # so a rock BESIDE the track seen mid-turn does not count
# Camera colours (R, G, B) measured on each surface.
COLOR_PROTOTYPES = {
    "GROUND": (75, 37, 30),
    "LINE":   (28, 27, 26),
    "START":  (30, 85, 30),
    "GREEN":  (75, 132, 70),
    "RED":    (152, 33, 31),
    "BLUE":   (75, 85, 146),
    "YELLOW": (158, 127, 31),
}
COLOR_MAX_DIST = 40.0     # further than this from every prototype = unknown
COLOR_STABLE_FRAMES = 6   # same pad colour this many frames in a row = checkpoint
COLOR_CLEAR_FRAMES = 15   # plain-ground frames needed before the next checkpoint can count
PADS = ("GREEN", "RED", "BLUE", "YELLOW")

MISSION = ["GREEN", "RED", "BLUE", "YELLOW"]
LED_COLORS = {"GREEN": 0x00ff00, "RED": 0xff0000, "BLUE": 0x0000ff,
              "YELLOW": 0xffff00, "DONE": 0xffffff, "ROCK": 0xff00ff}

# IR sensor 0 is on the robot's left. Position +3 = far left ... -3 = far right.
IR_POS = [3, 2, 1, 0, -1, -2, -3]


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


# ---------------- sensor helpers (pure functions) ----------------

def avg_rgb(camera):
    """Mean (R, G, B) of the central 8x8 pixels of a 32x32 floor camera."""
    img = camera.getImage()
    if img is None:
        return None
    w, h = camera.getWidth(), camera.getHeight()
    r = g = b = n = 0
    for y in range(h // 2 - 4, h // 2 + 4):
        for x in range(w // 2 - 4, w // 2 + 4):
            r += Camera.imageGetRed(img, w, x, y)
            g += Camera.imageGetGreen(img, w, x, y)
            b += Camera.imageGetBlue(img, w, x, y)
            n += 1
    return (r / n, g / n, b / n)


def classify(rgb):
    """Name the surface a camera sees by finding the closest measured colour."""
    if rgb is None:
        return None
    best, best_dist = None, 1e9
    for name, proto in COLOR_PROTOTYPES.items():
        dist = sum((a - b) ** 2 for a, b in zip(rgb, proto)) ** 0.5
        if dist < best_dist:
            best, best_dist = name, dist
    return best if best_dist <= COLOR_MAX_DIST else None


def line_error(dark):
    """Average position of the dark sensors (+3 far left ... -3 far right), or None."""
    positions = [p for p, d in zip(IR_POS, dark) if d]
    if not positions:
        return None
    return sum(positions) / len(positions)


def looks_like_line(dark):
    """True when the sensors show a single thin line near the middle.

    1-3 dark sensors, next to each other, including one of the middle three,
    and BOTH end sensors light. A big dark area (like the START zone) has the
    end sensors dark too, so it is rejected.
    """
    idx = [i for i, d in enumerate(dark) if d]
    if not idx or len(idx) > 3:
        return False
    if dark[0] or dark[6]:
        return False
    if idx[-1] - idx[0] != len(idx) - 1:      # not next to each other
        return False
    return any(i in (2, 3, 4) for i in idx)


def bits(dark):
    """Sensor pattern as text, e.g. '..##...' (# = dark, ? = invalid)."""
    return "".join("?" if d is None else ("#" if d else ".") for d in dark)


# ---------------- the robot ----------------

class Ello:
    def __init__(self):
        self.robot = Robot()
        self.dt = int(self.robot.getBasicTimeStep())
        d = self.robot.getDevice
        self.lm, self.rm = d("left_wheel_motor"), d("right_wheel_motor")
        self.le, self.re = d("left_wheel_encoder"), d("right_wheel_encoder")
        self.front = d("front_obstacle_sensor")
        self.led = d("rgb_status_led")
        self.cam_l, self.cam_r = d("checkpoint_color_left"), d("checkpoint_color_right")
        self.ir = [d("ir_line_%d" % i) for i in range(7)]

        # Velocity control: position = infinity, then command speeds.
        for m in (self.lm, self.rm):
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
        for s in [self.le, self.re, self.front, self.cam_l, self.cam_r] + self.ir:
            s.enable(self.dt)

        # mission / checkpoints
        self.target_idx = 0
        self.color_candidate = None
        self.color_count = 0
        self.clear_count = 0            # must leave START before arming
        self.color_first_dist = 0.0     # wheel distance when the current colour first appeared
        self.edge_pads = []             # pads seen since the last junction
        self.wrong_pad = False          # an out-of-order pad was just confirmed
        self.finish_start = 0.0         # wheel distance where the cameras reached YELLOW

        # line following
        self.last_err = 0.0

        # junction handling
        self.junction_frames = 0
        self.seen_left = False
        self.seen_right = False
        self.last_node_dist = -1.0      # wheel distance at the last junction
        self.junction_count = 0

        # odometry: where the robot thinks it is (m) and which way it faces (rad)
        self.x = self.y = self.theta = 0.0
        self.prev_enc = None
        self.step_dist = 0.0            # distance moved in the last step
        self.straight_run = 0.0         # distance of steady centred following
        self.expected_heading = 0.0     # direction of the line we chose to follow
                                        # (we start facing "E" along the START line)

        # rock handling
        self.backup_goal = BACKUP_DIST
        self.rock_node = None           # junction to re-decide at after backing up
        self.rock_frames = 0            # consecutive frames a rock has been seen
        self.rock_ignored_note = False  # printed the "already driven" note on this road

        # memory
        self.map = MazeMap()
        self.came_from = None           # (node, exit) we left through, or None

        # generic "remember where this state started" values
        self.mark_dist = 0.0
        self.mark_angle = 0.0
        self.pivot_target = 0.0         # radians, + = left (counter-clockwise)
        self.pivot_reason = ""
        self.pivot_node = None          # junction we are turning on (None = mid-road U-turn)
        self.pivot_recovering = False   # planned line not found: looking for any line

        self.state = "FOLLOW"
        self.state_t0 = 0.0
        self.last_log = -1.0
        self.update_led()

    # ---------- small helpers ----------
    def drive(self, l, r):
        self.lm.setVelocity(clamp(l, -MAX_SPEED, MAX_SPEED))
        self.rm.setVelocity(clamp(r, -MAX_SPEED, MAX_SPEED))

    def stop(self):
        self.drive(0.0, 0.0)

    def update_led(self):
        key = MISSION[self.target_idx] if self.target_idx < len(MISSION) else "DONE"
        self.led.set(LED_COLORS[key])

    def set_state(self, s):
        if s != self.state:
            print("STATE %s -> %s at t=%.2f" % (self.state, s, self.robot.getTime()))
            self.state = s
            self.state_t0 = self.robot.getTime()

    def wheel_distance(self):
        """Average forward distance rolled by both wheels since start, metres."""
        return WHEEL_RADIUS * (self.le.getValue() + self.re.getValue()) / 2.0

    def heading(self):
        """How far the robot has rotated since start, radians (+ = left)."""
        return WHEEL_RADIUS * (self.re.getValue() - self.le.getValue()) / WHEEL_BASE

    def update_odometry(self):
        """Dead reckoning: turn the wheel rotations of this step into movement.

        Both wheels forward the same amount -> moved straight ahead.
        Wheels by different amounts -> also rotated.
        """
        l, r = self.le.getValue(), self.re.getValue()
        if self.prev_enc is None or l != l or r != r:
            self.prev_enc = (l, r)
            return
        dl = WHEEL_RADIUS * (l - self.prev_enc[0])
        dr = WHEEL_RADIUS * (r - self.prev_enc[1])
        self.prev_enc = (l, r)
        dist = (dl + dr) / 2.0
        self.step_dist = dist
        dtheta = (dr - dl) / WHEEL_BASE
        mid = self.theta + dtheta / 2.0
        self.x += dist * math.cos(mid)
        self.y += dist * math.sin(mid)
        self.theta += dtheta

    def snap_heading(self):
        """On a grid maze the robot faces E/N/W/S at a junction: remove drift."""
        quarter = math.pi / 2
        nearest = round(self.theta / quarter) * quarter
        if abs(self.theta - nearest) < HEADING_SNAP:
            self.theta = nearest

    def correct_heading_on_line(self):
        """Called after a stretch of steady, centred line following.

        If we know which line we chose (expected_heading), we must now be facing
        along it, even if wheel slip during a spin fooled the encoders. That fixes
        large errors once. Otherwise just round to the nearest E/N/W/S.
        """
        if self.expected_heading is not None:
            diff = wrap(self.expected_heading - self.theta)
            if abs(diff) < math.radians(45):
                if abs(diff) > math.radians(5):
                    print("HEADING corrected by %.0f deg (now on the %s line)"
                          % (math.degrees(diff), compass(self.expected_heading)))
                self.theta += diff
            self.expected_heading = None          # use it once per line
        self.snap_heading()

    def opposite_heading(self):
        """Direction we will face after a U-turn (rounded to the grid if close)."""
        quarter = math.pi / 2
        nearest = round(self.theta / quarter) * quarter
        base = nearest if abs(self.theta - nearest) < HEADING_SNAP else self.theta
        return base + math.pi

    def read_ir(self):
        """Per sensor: True = on the line, False = not, None = invalid reading."""
        dark = []
        for s in self.ir:
            v = s.getValue()
            if v != v or v < IR_VALID_MIN or v > IR_VALID_MAX:
                dark.append(None)          # invalid never counts as "line"
            else:
                dark.append(v < IR_DARK)
        return dark

    # ---------- checkpoints ----------
    def check_colors(self):
        cl = classify(avg_rgb(self.cam_l))
        cr = classify(avg_rgb(self.cam_r))
        pl = cl if cl in PADS else None
        pr = cr if cr in PADS else None
        # BOTH cameras must see the same pad colour. The cameras sit 12 cm either
        # side of the line, so this means the robot is really ON the pad, on a
        # line that crosses it. One camera alone = a line running BESIDE a pad:
        # not a visit, and not remembered either.
        seen = pl if (pl is not None and pl == pr) else None
        if seen is None:
            if cl == "GROUND" and cr == "GROUND":
                self.clear_count += 1
            self.color_candidate, self.color_count = None, 0
            return
        if seen == self.color_candidate:
            self.color_count += 1
        else:
            self.color_candidate, self.color_count = seen, 1
            self.color_first_dist = self.wheel_distance()   # cameras at the pad's edge
        if self.color_count != COLOR_STABLE_FRAMES:
            return
        t = self.robot.getTime()
        # REMEMBER every pad we drive over, target or not, on the current line.
        if seen not in self.edge_pads:
            self.edge_pads.append(seen)
        if self.clear_count < COLOR_CLEAR_FRAMES:
            print("PAD %s seen at t=%.2f but NOT counted: detector not armed" % (seen, t))
            return
        self.clear_count = 0
        target = MISSION[self.target_idx] if self.target_idx < len(MISSION) else None
        if seen == target:
            print("CHECKPOINT %s reached at t=%.2f" % (seen, t))
            if seen == "YELLOW":
                self.finish_start = self.color_first_dist
                self.set_state("FINISH")
            else:
                self.target_idx += 1
                self.update_led()
        else:
            print("PAD %s seen at t=%.2f, out of order (target %s) - remembered for later"
                  % (seen, t, target))
            self.wrong_pad = True          # FOLLOW decides whether to defer this line

    # ---------- decisions ----------
    def at_junction(self, seen_left, straight, seen_right):
        """Wheels are on a junction: remember it, decide, and start moving."""
        t = self.robot.getTime()
        self.snap_heading()
        exit_angles = []
        if seen_left:
            exit_angles.append(self.theta + math.pi / 2)
        if straight:
            exit_angles.append(self.theta)
        if seen_right:
            exit_angles.append(self.theta - math.pi / 2)

        # REMEMBER: add this junction (or recognise it) in the map
        # distance driven since we left the previous junction = this road's length
        length = self.wheel_distance() - self.last_node_dist if self.came_from else None
        node, is_new = self.map.arrive(self.x, self.y, self.theta, exit_angles,
                                       self.came_from, self.edge_pads, length)
        self.edge_pads = []
        self.junction_count += 1
        print("JUNCTION stop #%d at t=%.2f, facing %s: %s node %s"
              % (self.junction_count, t, compass(self.theta),
                 "NEW" if is_new else "KNOWN", node))
        self.decide_and_go(node)

    def decide_and_go(self, node):
        """Standing on `node`: ask the memory which exit to take, then move."""
        target = MISSION[self.target_idx] if self.target_idx < len(MISSION) else None
        chosen, reason = self.map.choose(node, self.theta, target)
        if chosen is None:
            print("DECISION: nothing left to explore (%s) - stopping safely" % reason)
            print("MAP:\n" + self.map.summary())
            self.set_state("STUCK")
            return
        self.came_from = (node, chosen)
        if chosen.status == DEFERRED:
            chosen.status = RESUMED              # drive it now; never defer it twice
        self.expected_heading = chosen.angle     # we will be on this line next
        rel = math.degrees(wrap(chosen.angle - self.theta))   # 0 straight, + left
        print("DECISION: take %s (%s)" % (compass(chosen.angle), reason))

        # ACT: drive straight on, or spin towards the chosen exit
        if abs(rel) < 45:
            self.leave_node()
        elif abs(rel) > 135:
            self.start_pivot(180, "go back " + compass(chosen.angle), node)
        else:
            self.start_pivot(90 if rel > 0 else -90, "turn to " + compass(chosen.angle), node)

    def start_pivot(self, degrees, reason, node=None):
        """Begin spinning in place by about `degrees` (+ left, - right)."""
        self.pivot_target = math.radians(degrees)
        self.pivot_reason = reason
        self.pivot_node = node
        self.pivot_recovering = False
        self.mark_angle = self.heading()
        self.set_state("PIVOT")

    def pivot_recovered(self):
        """A recovery spin found SOME line: work out which exit we are on."""
        node = self.pivot_node
        match = None
        if node is not None:
            for e in node.exits:
                if abs(wrap(e.angle - self.theta)) < math.radians(45):
                    match = e
        if match is not None:
            print("RECOVERED onto %s exit of junction #%d (%s)"
                  % (compass(match.angle), node.id, match.status))
            self.came_from = (node, match)
            self.expected_heading = match.angle
        else:
            print("RECOVERED onto a line, but not a known exit - continuing")
            self.came_from = None
            self.expected_heading = None

    def leave_node(self):
        """Back to following; ignore junctions for the next NODE_COOLDOWN metres."""
        self.last_node_dist = self.wheel_distance()
        self.junction_frames = 0
        self.last_err = 0.0
        self.straight_run = 0.0
        self.rock_frames = 0
        self.rock_ignored_note = False
        self.set_state("FOLLOW")

    # ---------- main loop ----------
    def run(self):
        while self.robot.step(self.dt) != -1:
            t = self.robot.getTime()
            self.update_odometry()
            dark = self.read_ir()
            err = line_error(dark)
            front = self.front.getValue()

            if TIME_LIMIT and t >= TIME_LIMIT and self.state not in ("DONE", "TIMEOUT"):
                print("TIME LIMIT %.0f s reached - stopping" % TIME_LIMIT)
                print("MAP:\n" + self.map.summary())
                self.set_state("TIMEOUT")
            if self.state not in ("DONE", "TIMEOUT", "STUCK"):
                self.check_colors()

            # ---------------- FOLLOW: normal line following ----------------
            if self.state == "FOLLOW":
                travelled_since_node = self.wheel_distance() - self.last_node_dist
                side_dark = bool(dark[0]) or bool(dark[6])

                # Rock filter: only count a rock seen several frames in a row
                # while the robot is lined up on the line.
                lined_up = err is not None and abs(err) <= ROCK_ALIGNED_ERR
                if front > ROCK_STOP and lined_up:
                    self.rock_frames += 1
                else:
                    self.rock_frames = 0
                rock = self.rock_frames >= ROCK_FRAMES
                # A road we have already driven end to end cannot have a rock on
                # it (rocks do not move): the reading is a rock BESIDE the track.
                if (rock and self.came_from is not None
                        and self.came_from[1].status == OPEN):
                    if not self.rock_ignored_note:
                        print("ROCK reading %.0f ignored at t=%.2f: this road was driven "
                              "before, so the rock must be beside the track" % (front, t))
                        self.rock_ignored_note = True
                    rock = False

                # DEFER: a wrong pad on a line we are exploring for the first time.
                # Go back and try other exits first; we must return to this pad
                # later anyway, and can explore beyond it then.
                if (self.wrong_pad and self.came_from is not None
                        and self.came_from[1].status == UNEXPLORED):
                    self.wrong_pad = False
                    node, line = self.came_from
                    self.map.add_pads(line, self.edge_pads)
                    self.edge_pads = []
                    line.status = DEFERRED
                    self.came_from = None
                    since = self.wheel_distance() - self.last_node_dist
                    if since < ROCK_NEAR_NODE:
                        # pad right next to the junction: reverse onto it, re-decide
                        print("DEFER line %s of junction #%d (wrong pad %.2f m away)"
                              " -> back onto the junction, try other exits first"
                              % (compass(line.angle), node.id, since))
                        self.rock_node = node
                        self.backup_goal = since
                        self.mark_dist = self.wheel_distance()
                        self.set_state("BACK_UP")
                    else:
                        print("DEFER line %s of junction #%d (wrong pad) -> turn back,"
                              " try other exits first" % (compass(line.angle), node.id))
                        self.expected_heading = self.opposite_heading()
                        self.start_pivot(180, "defer wrong-pad line")
                    continue
                self.wrong_pad = False

                if rock:
                    self.rock_frames = 0
                    self.led.set(LED_COLORS["ROCK"])
                    self.map.mark(self.came_from, BLOCKED)
                    self.mark_dist = self.wheel_distance()
                    if self.came_from is not None and travelled_since_node < ROCK_NEAR_NODE:
                        # Rock close to the junction we just left: reverse exactly
                        # back onto it and choose another exit there.
                        self.rock_node = self.came_from[0]
                        self.backup_goal = travelled_since_node
                        self.map.add_pads(self.came_from[1], self.edge_pads)
                        self.edge_pads = []
                        print("ROCK ahead (front=%.0f) at t=%.2f, %.2f m after junction #%d"
                              " -> back onto it and re-decide"
                              % (front, t, travelled_since_node, self.rock_node.id))
                    else:
                        # Rock in the middle of a line: back up a little, turn
                        # around, and we will arrive back at the junction we left.
                        self.rock_node = None
                        self.backup_goal = BACKUP_DIST
                        print("ROCK ahead (front=%.0f) at t=%.2f -> remember it, go back"
                              % (front, t))
                    self.came_from = None
                    self.set_state("BACK_UP")

                elif side_dark and travelled_since_node > NODE_COOLDOWN:
                    # 1. NOTICE: an outer sensor is dark -> a line leaves to the side
                    self.junction_frames += 1
                    if self.junction_frames >= JUNCTION_FRAMES:
                        self.seen_left = bool(dark[0])
                        self.seen_right = bool(dark[6])
                        self.mark_dist = self.wheel_distance()
                        print("JUNCTION noticed at t=%.2f pattern=%s" % (t, bits(dark)))
                        self.set_state("ALIGN")
                    else:
                        self.drive(SLOW_SPEED, SLOW_SPEED)

                elif err is None:
                    # line vanished: maybe a dead end, maybe a tiny gap
                    self.junction_frames = 0
                    self.mark_dist = self.wheel_distance()
                    self.set_state("LOST")

                else:
                    self.junction_frames = 0
                    # Steer using only the middle 5 sensors when possible, so a
                    # side branch does not drag the robot off the main line.
                    mid = [d if 1 <= i <= 5 else False for i, d in enumerate(dark)]
                    e = line_error(mid)
                    if e is None:
                        e = err
                    d_err = e - self.last_err
                    self.last_err = e
                    # Drift correction: after a stretch of steady, centred
                    # following, the robot must be facing straight along the line.
                    if abs(e) <= 0.5:
                        self.straight_run += self.step_dist
                        if self.straight_run > STRAIGHT_SNAP_DIST:
                            self.correct_heading_on_line()
                    else:
                        self.straight_run = 0.0
                    turn = KP * e + KD * d_err
                    speed = BASE_SPEED * (1.0 - 0.15 * abs(e))
                    self.drive(speed - turn, speed + turn)

            # ---------------- ALIGN: put the wheels on the junction ----------------
            elif self.state == "ALIGN":
                # 2. drive straight until the wheels are where the sensors saw
                #    the side line; keep collecting which sides have lines.
                self.seen_left = self.seen_left or bool(dark[0])
                self.seen_right = self.seen_right or bool(dark[6])
                if self.wheel_distance() - self.mark_dist < SENSOR_AHEAD:
                    self.drive(SLOW_SPEED, SLOW_SPEED)
                else:
                    self.stop()
                    # 3. LOOK: sensors are now 13 cm past the junction centre.
                    straight = any(dark[i] for i in (2, 3, 4))
                    # 4. REMEMBER + DECIDE + TURN
                    self.at_junction(self.seen_left, straight, self.seen_right)

            # ---------------- LOST: is this a dead end? ----------------
            elif self.state == "LOST":
                if err is not None:
                    self.set_state("FOLLOW")                  # just a tiny gap
                elif self.wheel_distance() - self.mark_dist >= DEADEND_CHECK:
                    self.map.mark(self.came_from, DEAD_END)
                    since = self.wheel_distance() - self.last_node_dist
                    if self.came_from is not None and since < ROCK_NEAR_NODE:
                        # Short dead end right after a junction: reverse straight
                        # back onto the junction and decide again there (a U-turn
                        # here would carry us back over the junction unnoticed).
                        print("DEAD END at t=%.2f, %.2f m after junction #%d"
                              " -> back onto it and re-decide"
                              % (t, since, self.came_from[0].id))
                        self.rock_node = self.came_from[0]
                        self.backup_goal = since
                        self.map.add_pads(self.came_from[1], self.edge_pads)
                        self.edge_pads = []
                        self.came_from = None
                        self.mark_dist = self.wheel_distance()
                        self.set_state("BACK_UP")
                    else:
                        print("DEAD END at t=%.2f -> remember it, turn around" % t)
                        self.came_from = None      # we will arrive back where we left
                        self.expected_heading = self.opposite_heading()
                        self.start_pivot(180, "dead end")
                else:
                    self.drive(SLOW_SPEED, SLOW_SPEED)        # creep forward a bit

            # ---------------- BACK_UP: reverse away from a rock ----------------
            elif self.state == "BACK_UP":
                if self.mark_dist - self.wheel_distance() >= self.backup_goal:
                    self.stop()
                    if self.rock_node is not None:
                        node, self.rock_node = self.rock_node, None
                        self.update_led()
                        print("Back on junction #%d, re-deciding: %s" % (node.id, node))
                        self.decide_and_go(node)
                    else:
                        self.expected_heading = self.opposite_heading()
                        self.start_pivot(180, "rock")
                elif t - self.state_t0 > 6.0:
                    print("Could not back up - stopping safely")
                    self.set_state("STUCK")
                else:
                    self.drive(-SLOW_SPEED, -SLOW_SPEED)

            # ---------------- PIVOT: spin in place onto a line ----------------
            elif self.state == "PIVOT":
                turned = abs(self.heading() - self.mark_angle)
                goal = abs(self.pivot_target)
                min_frac = UTURN_MIN_FRACTION if goal > math.radians(135) else TURN_MIN_FRACTION
                # Spinning left, a line we are turning TOWARDS appears in the
                # centre or on the left; a line on the right is one we are
                # leaving behind. (Mirror image when spinning right.)
                if err is None:
                    ahead = False
                elif self.pivot_target > 0:
                    ahead = err >= -0.5
                else:
                    ahead = err <= 0.5
                if self.pivot_recovering:
                    if looks_like_line(dark) and ahead:
                        print("PIVOT recovery found a line after %.0f deg %s"
                              % (math.degrees(turned), bits(dark)))
                        self.pivot_recovered()
                        self.update_led()
                        self.leave_node()
                    elif turned > goal + 2 * math.pi:
                        print("PIVOT recovery failed: no line in a full circle - stopping safely")
                        self.set_state("STUCK")
                    else:
                        s = TURN_SPEED if self.pivot_target > 0 else -TURN_SPEED
                        self.drive(-s, s)
                elif turned >= min_frac * goal and looks_like_line(dark) and ahead:
                    print("PIVOT done (%s): turned %.0f deg, line found %s"
                          % (self.pivot_reason, math.degrees(turned), bits(dark)))
                    self.update_led()
                    self.leave_node()
                elif turned > goal + TURN_EXTRA:
                    # The planned line is not there. Do not give up: remember the
                    # exit does not exist and keep turning until we find ANY line.
                    print("PIVOT missed (%s): turned %.0f deg, no line -> exit marked as"
                          " not there, recovering" % (self.pivot_reason, math.degrees(turned)))
                    if self.pivot_node is not None and self.came_from is not None:
                        self.map.mark(self.came_from, DEAD_END)
                    self.pivot_recovering = True
                else:
                    s = TURN_SPEED if self.pivot_target > 0 else -TURN_SPEED
                    self.drive(-s, s)

            # ---------------- FINISH: roll fully onto YELLOW ----------------
            elif self.state == "FINISH":
                # The cameras touched the pad edge at `finish_start`. They are
                # SENSOR_AHEAD in front of the wheels, and the pad centre is half
                # a pad further on, so drive that far in total to centre the robot.
                if self.wheel_distance() - self.finish_start < FINAL_DIST:
                    mid = [d if 1 <= i <= 5 else False for i, d in enumerate(dark)]
                    turn = KP * (line_error(mid) or 0.0)    # keep straight on the line
                    self.drive(SLOW_SPEED - turn, SLOW_SPEED + turn)
                else:
                    self.stop()
                    self.target_idx = len(MISSION)
                    self.update_led()
                    print("MISSION COMPLETE at t=%.2f" % t)
                    self.set_state("DONE")

            # ---------------- stopped states ----------------
            if self.state in ("DONE", "STUCK", "TIMEOUT"):
                self.stop()

            if t - self.last_log >= LOG_PERIOD:
                self.last_log = t
                print("t=%.0f %-7s target=%-6s ir=%s front=%.0f pos=(%.2f, %.2f) facing=%s" % (
                    t, self.state,
                    MISSION[self.target_idx] if self.target_idx < len(MISSION) else "-",
                    bits(dark), front, self.x, self.y, compass(self.theta)))
                sys.stdout.flush()

        self.stop()


if __name__ == "__main__":
    Ello().run()
