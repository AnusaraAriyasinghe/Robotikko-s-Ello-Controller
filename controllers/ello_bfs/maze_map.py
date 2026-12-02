# maze_map.py — eLLo's memory of the maze.
#
# Pure Python, no Webots code, so it can be tested on its own.
#
# The map is a "graph":
#   * a NODE is a junction (or corner) the robot has stopped at,
#     remembered by its position (x, y in metres from the start).
#   * each node has EXITS, the directions a line leaves it.
#     An exit's status is one of:
#        unexplored  - not tried yet
#        open        - leads to another known node (stored in exit.to)
#        blocked     - a rock is on that line
#        dead end    - the line stops (or it is the line back to START)
#        deferred    - a pad that was NOT the target is on this line: explore
#                      it later (we must come back for that pad anyway)
#
# Angles are in radians in the robot's own compass: 0 = the direction the
# robot faced at the start ("E"), +90 deg = "N" (to its left), and so on.

import heapq
import itertools
import math

UNEXPLORED = "unexplored"
OPEN = "open"
BLOCKED = "blocked"
DEAD_END = "dead end"
DEFERRED = "deferred"         # wrong pad seen here: explore this line last
RESUMED = "resumed"           # a deferred line we are now driving for real

NODE_MERGE_DIST = 0.35        # m: closer than this to a known node = same node
ANGLE_MATCH = math.radians(35)  # exits closer than this in angle = same exit

# Route costs used by the search in cheapest().
#
# VERSION: ello_bfs. With the values below the search behaves like BFS: "fewest junctions" wins,
# road length is ignored, and the tiny turn costs only break ties
# (straight before left before right).
#
# A distance-based Dijkstra was tested on 30 Nov 2026 on 3 worlds:
#     ROAD_WEIGHT = 1.0, JUNCTION_COST = 0.25, TURN_COST_90 = 0.40, TURN_COST_180 = 0.90
#     (costs in "metres of driving": 0.4 m/s cruise -> 1 s = 0.4 m)
# Mission times, BFS vs Dijkstra:  383/383 s,  422/429 s,  374/403 s
# -> Dijkstra was not faster, so BFS-style costs are used. Change them back to try again.
ROAD_WEIGHT = 0.0             # cost per metre of road
JUNCTION_COST = 1.0           # cost per junction passed
TURN_COST_90 = 0.001          # cost of a 90 deg spin
TURN_COST_180 = 0.002         # cost of a U-turn


def turn_cost(rel):
    """Cost of turning by `rel` radians on the spot (0 = straight on)."""
    a = abs(math.degrees(wrap(rel)))
    if a < 45:
        return 0.0
    return TURN_COST_90 if a <= 135 else TURN_COST_180


def wrap(angle):
    """Bring an angle into the range -pi .. +pi."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def compass(angle):
    """Name an angle: E/N/W/S if it is close to one, otherwise degrees."""
    deg = math.degrees(angle) % 360
    for name, d in (("E", 0), ("N", 90), ("W", 180), ("S", 270), ("E", 360)):
        if abs(deg - d) < 20:
            return name
    return "%.0fdeg" % deg


class Exit:
    def __init__(self, angle):
        self.angle = wrap(angle)
        self.status = UNEXPLORED
        self.to = None                # id of the node at the other end (if open)
        self.length = None            # measured length of the line, metres (if open)
        self.pads = set()             # coloured checkpoints seen along this line

    def __repr__(self):
        txt = "%s=%s" % (compass(self.angle), self.status)
        if self.to is not None:
            txt += "->#%d" % self.to
            if self.length is not None:
                txt += "(%.1fm)" % self.length
        if self.pads:
            txt += " {%s}" % ",".join(sorted(self.pads))
        return txt


class Node:
    def __init__(self, node_id, x, y):
        self.id = node_id
        self.x, self.y = x, y
        self.exits = []

    def find_exit(self, angle):
        for e in self.exits:
            if abs(wrap(e.angle - angle)) < ANGLE_MATCH:
                return e
        return None

    def add_exit(self, angle):
        """Return the exit in that direction, creating it if it is new."""
        e = self.find_exit(angle)
        if e is None:
            e = Exit(angle)
            self.exits.append(e)
        return e

    def __repr__(self):
        return "#%d (%.2f, %.2f) [%s]" % (
            self.id, self.x, self.y, ", ".join(repr(e) for e in self.exits))


class MazeMap:
    def __init__(self):
        self.nodes = []

    def find_node(self, x, y):
        best, best_d = None, NODE_MERGE_DIST
        for n in self.nodes:
            d = math.hypot(n.x - x, n.y - y)
            if d < best_d:
                best, best_d = n, d
        return best

    def arrive(self, x, y, heading, exit_angles, came_from, pads=(), length=None):
        """The robot has stopped on a junction. Update the memory.

        x, y, heading  - where the robot is and which way it faces
        exit_angles    - directions of the lines it can see leaving (not "back")
        came_from      - (node, exit) it left through to get here, or None
        pads           - checkpoint colours seen on the line it just drove
        length         - how far it drove from the previous junction, metres
        Returns (node, is_new).
        """
        node = self.find_node(x, y)
        is_new = node is None
        if is_new:
            node = Node(len(self.nodes), x, y)
            self.nodes.append(node)
        for a in exit_angles:
            node.add_exit(a)
        back = node.add_exit(heading + math.pi)    # the line we arrived on

        if came_from is not None:
            prev_node, prev_exit = came_from
            conflict = ((prev_exit.to is not None and prev_exit.to != node.id) or
                        (back.to is not None and back.to != prev_node.id))
            if conflict:
                # Memory says this road leads somewhere else: the robot probably
                # turned onto a different line than planned. Keep the old,
                # trusted link instead of corrupting the map.
                print("MAP WARNING: road #%d %s already leads to #%s; not relinking to #%d"
                      % (prev_node.id, compass(prev_exit.angle), prev_exit.to, node.id))
            else:
                prev_exit.status, prev_exit.to = OPEN, node.id
                back.status, back.to = OPEN, prev_node.id
                if length is not None:
                    prev_exit.length = back.length = length
        elif back.status == UNEXPLORED:
            # Arrived without a known previous node: this is the line from START,
            # which only leads back to the START box.
            back.status = DEAD_END

        # The pads we just drove over lie on this line, seen from both ends.
        back.pads.update(pads)
        if came_from is not None:
            came_from[1].pads.update(pads)
        return node, is_new

    def mark(self, came_from, status):
        """The line we left on turned out blocked / a dead end."""
        if came_from is not None:
            came_from[1].status = status

    def road_length(self, n, e):
        """Length of the open line `e` leaving node `n` (measured, else straight-line)."""
        if e.length is not None:
            return e.length
        m = self.nodes[e.to]
        return math.hypot(m.x - n.x, m.y - n.y)

    def cheapest(self, node, heading, is_goal):
        """Dijkstra's algorithm: the cheapest way to take any exit where is_goal(exit).

        Cost = ROAD_WEIGHT x road length + JUNCTION_COST per junction passed
        + a turn cost for every spin (see the constants at the top). With the
        current constants this is the same as BFS (fewest junctions). Because
        turning costs depend on which way the robot faces, each search step is
        a pair (junction, heading on arrival).

        Returns (first_exit_to_take_here, goal_node, cost) or (None, None, None).
        """
        tie = itertools.count()      # breaks ties in the heap: earlier-pushed first
        # heap entries: (cost, tie, kind, node_id, heading, first_exit, goal_node)
        heap = [(0.0, next(tie), "at", node.id, heading, None, None)]
        done = set()
        while heap:
            cost, _, kind, nid, h, first, goal = heapq.heappop(heap)
            if kind == "goal":
                return first, goal, cost        # the cheapest goal comes out first
            key = (nid, round(math.degrees(wrap(h)) / 30))
            if key in done:
                continue
            done.add(key)
            n = self.nodes[nid]
            for e in n.exits:
                rel = wrap(e.angle - h)
                tc = turn_cost(rel) + (0.001 if rel < -0.1 else 0.0)  # left before right on ties
                if is_goal(e):
                    heapq.heappush(heap, (cost + tc, next(tie), "goal", nid, h, first or e, n))
                if e.status == OPEN and e.to is not None:
                    m = self.nodes[e.to]
                    # heading on arrival at m = opposite of m's exit back to n
                    back = next((x for x in m.exits if x.to == n.id), None)
                    h2 = back.angle + math.pi if back is not None else e.angle
                    step = tc + ROAD_WEIGHT * self.road_length(n, e) + JUNCTION_COST
                    heapq.heappush(heap, (cost + step, next(tie), "at", m.id, h2, first or e, None))
        return None, None, None

    def choose(self, node, heading, target=None):
        """THE DECISION: which exit to take from `node`.

        1. If the target checkpoint has been seen before, take the cheapest route
           to it. Any exit the pad was seen on may be used for the last step,
           even a blocked one or a dead end: the robot drove over the pad there.
        2. Otherwise take the cheapest route to any unexplored exit (exits right
           here are cheapest: straight costs nothing, a turn costs a little).
        3. Nothing unexplored left: resume the cheapest DEFERRED line.
        4. Nothing left at all: return None.
        """
        if target is not None:
            e, goal, cost = self.cheapest(node, heading, lambda x: target in x.pads)
            if e is not None:
                if goal is node:
                    return e, "%s is on this exit" % target
                return e, "cheapest route to %s via #%d (cost %.1f)" % (target, goal.id, cost)

        e, goal, cost = self.cheapest(node, heading, lambda x: x.status == UNEXPLORED)
        if e is not None:
            if goal is node:
                return e, "unexplored exit here"
            return e, "cheapest route to unexplored exit at #%d (cost %.1f)" % (goal.id, cost)

        e, goal, cost = self.cheapest(node, heading, lambda x: x.status == DEFERRED)
        if e is not None:
            return e, "nothing unexplored left: resume deferred line at #%d" % goal.id

        return None, "every reachable exit has been explored"

    def add_pads(self, exit_, pads):
        """Pads seen on a line we did not finish driving (e.g. a rock after them)."""
        exit_.pads.update(pads)

    def summary(self):
        return "\n".join("  " + repr(n) for n in self.nodes)
