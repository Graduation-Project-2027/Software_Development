"""Several robots driving under the real fleet traffic control, without ROS.

Real code: fleet_server.py (_traffic_tick, message handling), the lane routing and curves of
mission_manager_node.py, and lane_path.py for what each robot puts on /plan. Simulated: the
robots' motion and the delays between them and the laptop.

On a lane, a robot stops when another one is right in front of it, as Nav2 does from its costmap.
World.saved lists every time that stop was needed for a robot that was itself driving or held:
there traffic control alone did not keep the two apart. As on the real robot, the straight moves
between a lane and a site see nothing and are never interrupted.
"""
import json
import math
import os
import sys
import types
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import fleet_server as fs  # noqa: E402
import ros_stub  # noqa: E402
from amr_mission_control.lane_path import progress_index, resume  # noqa: E402

mm = ros_stub.mission_manager_module()

DT = 0.05
DELAY = 0.15            # s from the laptop's send to the robot acting on it
ACCEL, DECEL = 1.0, 1.5
V_STRAIGHT, V_REVERSE = 0.25, 0.3
TURN = 1.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Link:
    connected, stopped, error = True, False, None

    def __init__(self, robot):
        self.robot = robot

    def is_alive(self):
        return True

    def publish(self, topic, msg):
        return self.connected

    def command(self, cmd):
        if self.connected:
            self.robot.inbox.append((self.robot.world.t + DELAY, json.loads(json.dumps(cmd))))
        return self.connected


class Robot:
    def __init__(self, world, key, x, y, yaw=0.0, speed=0.4, priority=0, carrying=False):
        self.world, self.key = world, key
        self.x, self.y, self.yaw, self.v, self.speed = x, y, yaw, 0.0, speed
        self.carrying = carrying
        self.legs, self.leg, self.step = deque(), None, ""
        self.inbox, self.beat, self.hold, self.retreat = deque(), -math.inf, False, None
        self.retreat_id, self.backing, self.was_held = None, None, False
        self.plan, self.plan_at = None, -math.inf
        self.alive, self.driven, self.done = True, 0.0, 0
        self.task = None
        r = self.fleet = fs._robots[key] = fs.Robot(key)
        r.adopted, r.host, r.link = True, "10.0.0.1", Link(self)
        r.info = fs._clean_info({"id": key, "priority": priority,
                                 "stack": {"running": True, "mode": "navigation", "map": "m"}})
        r.maps = [{"name": "m", "fingerprint": "f"}]
        r.seen = world.t
        self.rx = fs.RosLink(r)
        n = self.node = mm.MissionManagerNode.__new__(mm.MissionManagerNode)
        n._cancel_requested = n._paused = False
        n._log = lambda text: world.log.append((world.t, key, text))
        n._update_robot_pose = lambda: setattr(n, "_robot_pose", self.plan_pose)
        n._drive_to_map_point = lambda x, y, yaw, label="", **kw: self._record(("straight", x, y, yaw), x, y, yaw)
        n._turn_in_place = lambda yaw, **kw: self._record(("turn", yaw), None, None, yaw)
        n._follow_lane_route = self._record_route

    # -- routing, by the real mission manager code: it "drives" a recorder --
    def _record(self, leg, x, y, yaw):
        self.legs.append(leg)
        p = self.plan_pose
        self.plan_pose = {"x": p["x"] if x is None else x, "y": p["y"] if y is None else y, "yaw": yaw}
        return True

    def _record_route(self, waypoints, final_yaw):
        pts = self.node.smooth_polyline(waypoints, 0.6, 0.05) if len(waypoints) > 1 else []
        if len(pts) > 1:
            a, b = pts[0], pts[1]
            start = math.atan2(b[1] - a[1], b[0] - a[0])
            self.legs.append(("turn", start))
            self.legs.append(("lane", pts))
        x, y = waypoints[-1]
        return self._record(("turn", final_yaw), x, y, final_yaw)

    def go_to(self, site):
        """Queue the drive to a site: back out, along the lanes, square up, straight in."""
        self.plan_pose = getattr(self, "plan_pose", None) if self.legs or self.leg else None
        self.plan_pose = self.plan_pose or {"x": self.x, "y": self.y, "yaw": self.yaw}
        self.node._locations = {"lanes": fs._layout["lanes"]}
        assert self.node._go_to_site(site["x"], site["y"], site["yaw"]), self.world.log[-3:]

    def follow(self, pts):
        self.legs.append(("lane", self.node.smooth_polyline(pts, 0.6, 0.05)))

    def wait(self, seconds, step, then=None):
        self.legs.append(("wait", seconds, step, then))

    # -- what mission_manager does with a heartbeat --
    def _receive(self):
        while self.inbox and self.inbox[0][0] <= self.world.t:
            cmd = self.inbox.popleft()[1]
            if cmd["action"] != "fleet_heartbeat":
                continue
            self.beat, self.hold = self.world.t, cmd["hold"]
            if cmd["hold"] and cmd.get("retreat") and cmd["retreat_id"] != self.retreat_id:
                self.retreat_id = cmd["retreat_id"]
                self.retreat = [tuple(p) for p in cmd["retreat"]], cmd.get("retreat_into")

    def held(self):
        return self.hold or self.world.t - self.beat > fs.HEARTBEAT_TTL

    # -- motion --
    def _along(self, pts, i, v_max, reverse=False):
        """One step along pts from index i; returns the new index (len(pts): arrived)."""
        self.v = min(v_max, self.v + ACCEL * DT)
        left = self.v * DT
        while left > 0 and i < len(pts):
            dx, dy = pts[i][0] - self.x, pts[i][1] - self.y
            d = math.hypot(dx, dy)
            if d > 1e-6:
                self.yaw = wrap(math.atan2(dy, dx) + (math.pi if reverse else 0.0))
            if d > left:
                self._move(self.x + dx / d * left, self.y + dy / d * left)
                return i
            self._move(*pts[i])
            left -= d
            i += 1
        return i

    def _move(self, x, y):
        self.driven += math.hypot(x - self.x, y - self.y)
        self.x, self.y = x, y

    def _brake(self, pts=None, i=0):
        """Comes to a stop along the path, not at once."""
        v = max(0.0, self.v - DECEL * DT)
        if pts and v > 0:
            self.v = v - ACCEL * DT
            i = self._along(pts, i, v)
        self.v = v
        return i

    def _publish(self, pts, k):
        self.plan, self.plan_at = pts[k:], self.world.t
        self.rx._on({"op": "publish", "topic": "/plan", "msg": {"poses": [
            {"pose": {"position": {"x": round(x, 3), "y": round(y, 3)}}} for x, y in self.plan]}})

    def _straight(self, x, y, v):
        dx, dy = x - self.x, y - self.y
        d = math.hypot(dx, dy)
        if d < 0.01:
            return True
        s = min(d, v * DT)
        self._move(self.x + dx / d * s, self.y + dy / d * s)
        return False

    def _turn(self, yaw):
        err = wrap(yaw - self.yaw)
        self.yaw = wrap(self.yaw + math.copysign(min(abs(err), TURN * DT), err))
        return abs(err) < 0.02

    def tick(self):
        if not self.alive:
            return
        self._receive()
        if self.leg is None:
            if not self.legs:
                return
            leg = self.legs.popleft()
            self.leg = types.SimpleNamespace(kind=leg[0], args=leg[1:], i=0, k=0, t=0.0)
        leg = self.leg
        if leg.kind == "wait":
            self.step = leg.args[1]
            leg.t += DT
            if leg.t >= leg.args[0]:
                self.leg = None
                self.step = "navigating"
                if leg.args[2]:
                    leg.args[2]()
            return
        self.step = "navigating"
        if leg.kind == "turn":
            finished = self._turn(leg.args[0])
        elif leg.kind == "straight":
            finished = self._straight(leg.args[0], leg.args[1], V_STRAIGHT)
        else:
            finished = self._lane(leg)
        if finished:
            self.leg, self.v = None, 0.0
            if not self.legs:
                self.done += 1

    def _lane(self, leg):
        pts = leg.args[0]
        if self.held():
            if self.v > 0 and not self.backing:
                leg.i = self._brake(pts, leg.i)
                return False
            if self.retreat:
                self.backing, self.retreat = [*self.retreat, 0, 0], None
            if self.backing:
                self._back_off()
            self.was_held = True
            return False
        if self.backing:            # as on the robot: a back-off is finished before it goes on
            self._back_off()
            return False
        if self.was_held:
            self.was_held = False
            pts, leg.k = resume(pts, self.x, self.y, leg.k)
            leg.args, leg.i = (pts,), leg.k
            self.plan_at = -math.inf
        if self.world.blocked(self, pts, leg.i):
            self.v = 0.0
        else:
            leg.i = self._along(pts, leg.i, self.speed)
        if self.world.t - self.plan_at >= 1.0:
            leg.k = progress_index(pts, self.x, self.y, leg.k)
            self._publish(pts, leg.k)
        if leg.i >= len(pts):
            self._publish(pts, len(pts))
            return True
        return False

    def _back_off(self):
        pts, into, i, stage = self.backing
        if stage == 0:
            if self.world.t - self.plan_at >= 1.0 or not i:
                self._publish(pts, min(i, len(pts) - 1))
            if self.world.blocked(self, pts, i):
                self.v = 0.0
                return
            i = self.backing[2] = self._along(pts, i, V_REVERSE, reverse=True) or 1
            if i >= len(pts):
                self.v = 0.0
                self._publish(pts, len(pts))
                self.backing[3] = 1 if into else 3
        elif stage == 1:
            self.backing[3] += self._turn(into["yaw"])
        elif stage == 2:
            self.backing[3] += self._straight(into["x"], into["y"], V_STRAIGHT)
        if self.backing[3] == 3:
            self.backing = None

    def report(self):
        driving = self.leg is not None
        self.rx._on({"op": "publish", "topic": "/mission_control/state", "msg": {"data": json.dumps({
            "state": "NAVIGATING" if driving else "IDLE", "current_step": self.step if driving else "",
            "robot_pose": {"x": round(self.x, 4), "y": round(self.y, 4), "yaw": self.yaw}, "speed": self.speed,
            "carrying": self.carrying, "current_task": self.task})}})

    def corners(self):
        hx, hy = (0.525, 0.525) if self.carrying else (0.35, 0.32)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [(self.x + c * a - s * b, self.y + s * a + c * b) for a, b in
                ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]


def body_gap(a, b):
    """Metres between two robots' real footprints (racks included); 0 or less: they touch."""
    A, B = a.corners(), b.corners()
    axes = []
    for P in (A, B):
        for i in range(2):
            ex, ey = P[i + 1][0] - P[i][0], P[i + 1][1] - P[i][1]
            n = math.hypot(ex, ey)
            axes.append((-ey / n, ex / n))
    sep = -math.inf
    for ux, uy in axes:
        pa, pb = [x * ux + y * uy for x, y in A], [x * ux + y * uy for x, y in B]
        sep = max(sep, min(pb) - max(pa), min(pa) - max(pb))
    if sep <= 0:
        return sep
    return min(fs._proj(px, py, *Q[i], *Q[(i + 1) % 4])[2]
               for P, Q in ((A, B), (B, A)) for px, py in P for i in range(4))


class World:
    def __init__(self, lanes=(), racks=(), zones=()):
        for store in (fs._robots, fs._events, fs._flipped, fs._retreats, fs._breakers, fs._breaker_failed,
                      fs._no_retreat):
            store.clear()
        fs._ring.update(since={}, reported=set(), go=None, ended=-math.inf)
        self.t, self.log, self.robots = 1000.0, [], []
        self.events, self.saved, self.deadlocks = [], [], 0
        self.min_gap, self.min_centre, self.min_at = math.inf, math.inf, None
        fs.time = types.SimpleNamespace(monotonic=lambda: self.t, time=lambda: 1.7e9 + self.t, sleep=lambda s: None)
        fs.event = lambda text, robot=None, tone="info": self.events.append((self.t, tone, text))
        fs._peers_msg = lambda r, peers: {}      # the costmap cloud: nothing here reads it
        fs._save_registry = lambda closing=False: None
        fs._layout.update(rev=1, sync=False, **fs._clean_layout(
            {"lanes": list(lanes), "racks": list(racks), "drop_zones": list(zones)}))
        self.n = 0
        self.on_tick = None
        self.stall, self._moved, self._last = 0.0, self.t, 0.0     # longest unreported standstill of all
        self.trace = None

    def add(self, *args, **kw):
        r = Robot(self, *args, **kw)
        self.robots.append(r)
        return r

    def blocked(self, r, pts, i):
        """Nav2's costmap: another robot 0.35 m ahead would touch (0.12 m margin)."""
        ax, ay = next((p for p in pts[i:] if math.hypot(p[0] - r.x, p[1] - r.y) >= 0.35), pts[-1])
        half = lambda o: 0.53 if o.carrying else 0.36
        for o in self.robots:
            d = math.hypot(o.x - ax, o.y - ay)
            if o is not r and d < half(o) + half(r) + 0.12 and d < math.hypot(o.x - r.x, o.y - r.y):
                if o.alive and o.leg is not None:
                    self.saved.append((round(self.t - 1000, 1), r.key, o.key))
                return True
        return False

    def run(self, seconds, until=None):
        end = self.t + seconds
        while self.t < end:
            for r in self.robots:
                r.tick()
            for i, r in enumerate(self.robots):
                if r.alive and (self.n == 0 or self.n % 4 == i % 4):
                    r.report()
            if self.n % 4 == 0:
                stale = [r.fleet for r in self.robots if not r.fleet.hold and self.t - getattr(r.fleet, "plan_at", 0) >= 2.0
                         and r.fleet.plan]
                fs._traffic_tick()
                kinds = {c["kind"] for c in fs._traffic["conflicts"]}
                self.deadlocks += "deadlock" in kinds
                driven = sum(r.driven for r in self.robots)
                if driven - self._last > 0.05 or kinds & {"deadlock", "blocked"} or not any(r.leg for r in self.robots):
                    self._last, self._moved = driven, self.t
                self.stall = max(self.stall, self.t - self._moved)
                if self.trace is not None:
                    self._record_tick(stale)
                if self.on_tick:
                    self.on_tick()
            self.measure()
            self.n += 1
            self.t = 1000.0 + self.n * DT
            if until and until():
                return True
        return until is None

    def measure(self):
        for i, a in enumerate(self.robots):
            for b in self.robots[i + 1:]:
                d = math.hypot(a.x - b.x, a.y - b.y)
                if d > 2.2:
                    continue
                g = body_gap(a, b)
                self.min_centre = min(self.min_centre, d)
                if g < self.min_gap:
                    self.min_gap, self.min_at = g, (round(self.t - 1000, 1), a.key, b.key)

    def _record_tick(self, stale):
        """One traffic tick, as gui/test/traffic.mjs replays it against traffic.js."""
        assert not stale, "traffic.js knows no plan age"
        plans, ticks = self.trace["plans"], self.trace["ticks"]
        row = []
        for r in self.robots:
            f = r.fleet
            plan = [[p["x"], p["y"]] for p in f.plan]
            n = len(plan)
            # Nearly always the rest of a route seen before: [route, points left].
            base = next((i for i, q in enumerate(plans) if len(q) >= n and q[len(q) - n:] == plan), None)
            if base is None:
                base = len(plans)
                plans.append(plan)
            h = f.hold
            row.append([f.mission["robot_pose"]["x"], f.mission["robot_pose"]["y"], f.mission["state"],
                        f.mission["current_step"], base, n, h and h["by"], h and h["reason"]])
        ticks.append([self.t, row, sorted(c["kind"] for c in fs._traffic["conflicts"])])

    def said(self, text):
        return [e for e in self.events if text in e[2]]


def lane(*points, oneway=False):
    return {"id": f"l{points}", "name": "", "oneway": oneway, "points": [{"x": x, "y": y} for x, y in points]}


def loop_point(corners, s):
    """The spot s metres along a closed polyline, and the corners after it for one lap."""
    n = len(corners)
    s %= sum(math.dist(corners[i], corners[(i + 1) % n]) for i in range(n))
    for i in range(n):
        a, b = corners[i], corners[(i + 1) % n]
        d = math.dist(a, b)
        if s < d:
            return (a[0] + (b[0] - a[0]) * s / d, a[1] + (b[1] - a[1]) * s / d), \
                [corners[(i + 1 + j) % n] for j in range(n)]
        s -= d


def ring_world(width, height, count, laps=2, speed=0.4, carrying=False):
    """count robots evenly spaced on a one-way rectangular loop, each driving `laps` laps."""
    corners = [(0, 0), (width, 0), (width, height), (0, height)]
    w = World([lane(*corners, corners[0], oneway=True)])
    for k in range(count):
        p, rest = loop_point(corners, 0.3 + 2 * (width + height) * k / count)
        r = w.add("ABCDEF"[k], *p, yaw=math.atan2(rest[0][1] - p[1], rest[0][0] - p[0]), speed=speed,
                  carrying=carrying)
        r.follow([p] + rest * laps + [p])
    return w


# A two-way warehouse grid (3 x 3 junctions), and a one-way loop.
GRID = {(i, j): [(i + a, j + b) for a, b in ((1, 0), (-1, 0), (0, 1), (0, -1)) if 0 <= i + a <= 2 and 0 <= j + b <= 2]
        for i in range(3) for j in range(3)}
CELL = 5.0
LOOP = [(-1.2, 2.3), (6.8, 2.3), (6.8, 6.6), (-1.2, 6.6)]


def random_world(rng, two_way, robots=4):
    """Robots that keep driving random routes on the lanes, with stops of a few seconds."""
    if two_way:
        lines = [lane(*[(i * CELL, j * CELL) for i in range(3)]) for j in range(3)]
        lines += [lane(*[(i * CELL, j * CELL) for j in range(3)]) for i in range(3)]
        w = World(lines)
        starts = [(0, 0), (2, 0), (0, 2), (2, 2), (1, 1), (1, 0)]
        for k in range(robots):
            r = w.add("ABCDEF"[k], starts[k][0] * CELL, starts[k][1] * CELL, priority=rng.randint(0, 1),
                      speed=rng.choice((0.3, 0.4, 0.6)))
            r.at, r.came = starts[k], None
    else:
        w = World([lane(*LOOP, LOOP[0], oneway=True)])
        for k in range(robots):
            r = w.add("ABCDEF"[k], *loop_point(LOOP, 0.5 + 24.6 * k / robots)[0], priority=rng.randint(0, 1),
                      speed=rng.choice((0.3, 0.4, 0.6)))
            r.at = 0.5 + 24.6 * k / robots

    def more():
        for r in w.robots:
            if r.leg is not None or r.legs:
                continue
            if rng.random() < 0.5:
                r.wait(rng.uniform(1, 4), "lifting")
            if two_way:
                route = [r.at]
                for _ in range(rng.randint(2, 5)):
                    r.came, r.at = r.at, rng.choice([n for n in GRID[r.at] if n != r.came])
                    route.append(r.at)
                pts = [(i * CELL, j * CELL) for i, j in route]
            else:
                go = rng.uniform(4, 24)
                p, rest = loop_point(LOOP, r.at)
                pts, left = [p], go
                for q in rest * 2:
                    d = math.dist(pts[-1], q)
                    if d >= left:
                        a = pts[-1]
                        pts.append((a[0] + (q[0] - a[0]) * left / d, a[1] + (q[1] - a[1]) * left / d))
                        break
                    if d > 0:
                        pts.append(q)
                    left -= d
                r.at += go
            r.follow(pts)
    more()
    w.on_tick = more
    return w
