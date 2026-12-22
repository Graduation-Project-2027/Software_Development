"""Robots driving under the real traffic control (fleet_sim.py): they never touch or come closer
than their turning circles, and they get there or a deadlock is reported.

w.min_centre is the closest two robot centres ever came, w.min_gap the free space between the
real footprints, w.saved the times only the robot's own costmap kept two driving robots apart."""
import json
import math
import os
import random

import pytest

import fleet_sim as sim
import fleet_server as fs

SAFE = 2 * fs.ROBOT_R               # turning circles of two empty robots just touch
SAFE_CARRY = 2 * fs.CARRY_R
CONFLICT = SAFE + fs.CLEARANCE      # where traffic control sees a conflict
TRACES = os.path.join(os.path.dirname(__file__), "..", "gui", "test", "traffic_traces.json")


@pytest.fixture(autouse=True)
def restore():
    names = ("time", "event", "_peers_msg", "_save_registry")
    before, layout = {n: getattr(fs, n) for n in names}, dict(fs._layout)
    yield
    for n, v in before.items():
        setattr(fs, n, v)
    fs._layout.clear()
    fs._layout.update(layout)
    fs._robots.clear()
    fs._traffic["conflicts"] = []


def arrived(w):
    return lambda: all(r.leg is None and not r.legs for r in w.robots)


def two(lanes, a, b, racks=(), **kw):
    w = sim.World(lanes, racks)
    for key, (route, opts) in zip("AB", (a, b)):
        (x0, y0), (x1, y1) = route[:2]
        w.add(key, x0, y0, yaw=math.atan2(y1 - y0, x1 - x0), **opts).follow(route)
    return w


# ── rings ──
@pytest.mark.parametrize("width,height,count,carrying", [
    (2.3, 2.3, 3, False), (3.0, 2.0, 3, False), (3.0, 3.0, 4, False), (3.0, 2.0, 4, False), (4.0, 4.0, 4, True)])
def test_ring_that_used_to_hold_forever_drains(width, height, count, carrying):
    w = sim.ring_world(width, height, count, carrying=carrying)
    moving_up = []
    w.on_tick = lambda: moving_up.append(fs._ring["go"] and fs._ring["go"]["key"])
    assert w.run(500, arrived(w)), [r.driven for r in w.robots]
    assert w.min_centre > (SAFE_CARRY if carrying else SAFE) and not w.saved
    assert any(moving_up) or carrying


@pytest.mark.parametrize("width,height,count", [(1.5, 1.5, 3), (2.0, 2.0, 4), (2.6, 2.0, 4)])
def test_ring_without_room_is_reported_and_nobody_is_let_loose(width, height, count):
    w = sim.ring_world(width, height, count)
    w.run(120)
    at = [r.driven for r in w.robots]
    w.run(60)
    assert [r.driven for r in w.robots] == at
    assert w.said("block each other in a ring") and any(c["kind"] == "deadlock" for c in fs._traffic["conflicts"])
    assert w.min_centre > SAFE and not w.saved


def test_only_one_robot_of_a_ring_moves_up_at_a_time():
    w = sim.ring_world(3.0, 2.0, 4)
    others = []

    def look():
        go = fs._ring["go"]
        if go:
            loose = [r.key for r in w.robots if r.key != go["key"] and not r.fleet.hold]
            others.append(loose)
    w.on_tick = look
    w.run(60)
    # Someone else drives only when normal traffic rules let it: its way is clear of everybody.
    assert others and sum(1 for o in others if not o) > len(others) / 2
    assert w.min_centre > SAFE


# ── pairs ──
def test_head_on_with_a_side_lane():
    w = two([sim.lane((0, 0), (6, 0), (12, 0)), sim.lane((6, 0), (6, 6))],
            ([(0.5, 0), (11.5, 0)], {}), ([(11.5, 0), (0.5, 0)], {}))
    assert w.run(120, arrived(w))
    assert w.said("backs off") and w.min_centre > SAFE and not w.saved


def test_head_on_with_a_refuge_under_a_rack():
    rack = {"id": "r1", "name": "R1", "x": 6, "y": -2, "yaw": -math.pi / 2, "state": "occupied"}
    w = two([sim.lane((0, 0), (12, 0))], ([(3, 0), (11.5, 0)], {}), ([(9, 0), (0.5, 0)], {}), racks=[rack])
    assert w.run(120, arrived(w))
    assert w.said("into R1 (under the rack)") and w.min_centre > SAFE and not w.saved


def test_head_on_with_no_way_out_is_reported():
    w = two([sim.lane((0, 0), (12, 0))], ([(3, 0), (11.5, 0)], {}), ([(9, 0), (0.5, 0)], {}))
    w.run(120)
    # Here the robots' own costmaps stop them: right of way keeps alternating between the two.
    assert w.said("block each other") and w.deadlocks and w.min_gap > 0.1


def test_crossing():
    lanes = [sim.lane((-6, 0), (0, 0), (6, 0)), sim.lane((0, -6), (0, 0), (0, 6))]
    w = two(lanes, ([(-5, 0), (5, 0)], {}), ([(0, -5), (0, 5)], {}))
    assert w.run(60, arrived(w)) and w.min_centre > CONFLICT and not w.saved


def test_priority_goes_first_at_a_crossing():
    lanes = [sim.lane((-6, 0), (0, 0), (6, 0)), sim.lane((0, -6), (0, 0), (0, 6))]
    for first in "AB":
        w = two(lanes, ([(-5, 0), (5, 0)], {"priority": first == "A"}), ([(0, -5), (0, 5)], {"priority": first == "B"}))
        w.run(60, lambda: any(r.done for r in w.robots))
        assert [r.key for r in w.robots if r.done] == [first] and w.min_centre > CONFLICT


def test_fast_robot_follows_a_slow_one_on_a_one_way_lane():
    w = two([sim.lane((0, 0), (20, 0), oneway=True)],
            ([(3, 0), (20, 0)], {"speed": 0.2}), ([(0, 0), (17.5, 0)], {"speed": 0.8, "priority": 5}))
    assert w.run(150, arrived(w)) and w.min_centre > CONFLICT and not w.saved


def test_parked_robot_in_the_way_is_reported():
    w = sim.World([sim.lane((0, 0), (12, 0))])
    w.add("A", 1, 0).follow([(1, 0), (11, 0)])
    w.add("B", 7, 0)
    w.run(60)
    assert [c["kind"] for c in fs._traffic["conflicts"]] == ["blocked"]
    assert any("stuck behind parked B" in t["text"] for t in fs._warnings()) and w.min_gap > 0.1


def test_robot_dropping_off_mid_lane_stays_in_the_way_until_it_is_back():
    w = two([sim.lane((0, 0), (12, 0))], ([(1, 0), (10, 0)], {}), ([(5, 0), (11.9, 0)], {"speed": 0.3}))
    a, b = w.robots
    w.run(6)
    b.fleet.link.connected = False
    w.run(1.5)
    b.alive = False                 # stands still from here on
    w.run(60)
    assert b.fleet.lost and a.x < b.x - 0.8 and w.min_gap > 0.1
    assert [c["kind"] for c in fs._traffic["conflicts"]] == ["blocked"]
    b.alive = b.fleet.link.connected = True
    assert w.run(90, arrived(w)) and not b.fleet.lost and w.min_gap > 0.1


# ── rack bays ──
SLOT = [{"id": f"s{i}", "name": f"S{i}", "x": x, "y": 2.0, "yaw": math.pi / 2, "state": "free"}
        for i, x in enumerate((0.0, 1.16))]

BAY_LANE = [sim.lane((-8, 0), (-2, 0), (3, 0), (8, 0), oneway=True)]


def test_neighbouring_rack_bays_do_not_hold_each_other():
    w = sim.World(BAY_LANE, SLOT)
    a, b = w.add("A", -3, 0), w.add("B", -5.5, 0)
    a.go_to(SLOT[1])
    b.go_to(SLOT[0])
    assert w.run(120, arrived(w))
    assert math.dist((a.x, a.y), (1.16, 2)) < 0.05 and math.dist((b.x, b.y), (0, 2)) < 0.05
    assert w.min_gap > 0.2 and not w.saved


def leave_in_front_of_a_passer(start):
    w = sim.World(BAY_LANE, SLOT)
    a, b = w.add("A", 0, 2.0, yaw=math.pi / 2), w.add("B", start, 0)
    a.go_to({"x": 6.0, "y": 1.5, "yaw": math.pi / 2})
    b.follow([(start, 0), (3.5, 0)])
    w.run(60)
    return w


def test_robot_leaving_a_bay_far_ahead_of_another_one():
    assert leave_in_front_of_a_passer(-5.0).min_centre > SAFE


@pytest.mark.xfail(strict=True, reason="known: a robot backs out of a slot without claiming its way or waiting "
                                       "(mission_manager_node.py _leave_to_lane), see round2/fleet.md")
def test_robot_leaving_a_bay_right_in_front_of_another_one():
    assert leave_in_front_of_a_passer(-2.0).min_gap > 0


# ── random traffic, fixed seeds ──
@pytest.mark.parametrize("seed", range(3))
def test_random_one_way_loop(seed):
    w = sim.random_world(random.Random(seed), two_way=False)
    w.run(400)
    assert w.min_centre > SAFE and w.stall < 30
    assert min(r.driven for r in w.robots) > 60         # everyone keeps getting along


@pytest.mark.parametrize("seed", range(3))
def test_random_two_way_grid(seed):
    w = sim.random_world(random.Random(seed), two_way=True)
    w.run(200)
    assert w.min_centre > SAFE and w.min_gap > 0.1
    assert w.stall < 30, "everyone stood still and nobody was told"


# ── the same rules in the browser ──
def traces():
    out = {}
    for name, seconds, world in (
            ("ring of 3", 60, lambda: sim.ring_world(2.3, 2.3, 3)),
            ("ring of 4", 60, lambda: sim.ring_world(3.0, 2.0, 4)),
            ("ring without room", 20, lambda: sim.ring_world(2.6, 2.0, 4)),
            ("random two-way", 100, lambda: sim.random_world(random.Random(0), two_way=True))):
        w = world()
        w.trace = {"lanes": fs._layout["lanes"], "plans": [], "ticks": [],
                   "robots": [[r.key, r.fleet.info["priority"], r.speed] for r in w.robots]}
        w.run(seconds)
        out[name] = w.trace
    return out


@pytest.mark.parametrize("name", ["ring of 3", "ring of 4", "ring without room", "random two-way"])
def test_recorded_ticks_give_the_recorded_holds(name):
    """gui/test replays the same ticks against traffic.js, so the two copies of the rules stay
    the same. After a change in both: python test/fleet_soak.py --write-traces"""
    with open(TRACES, encoding="utf-8") as f:
        trace = json.load(f)[name]
    w = sim.World(trace["lanes"])
    for key, priority, speed in trace["robots"]:
        w.add(key, 0, 0, priority=priority, speed=speed)
    for t, row, kinds in trace["ticks"]:
        w.t = t
        for r, (x, y, state, step, route, left, by, reason) in zip(w.robots, row):
            r.rx._on({"op": "publish", "topic": "/mission_control/state", "msg": {"data": json.dumps({
                "state": state, "current_step": step, "speed": r.speed,
                "robot_pose": {"x": x, "y": y, "yaw": 0.0}})}})
            pts = trace["plans"][route]
            r.fleet.plan, r.fleet.plan_at = [{"x": a, "y": b} for a, b in pts[len(pts) - left:]], t
        fs._traffic_tick()
        for r, (x, y, state, step, route, left, by, reason) in zip(w.robots, row):
            hold = r.fleet.hold or {}
            assert (hold.get("by"), hold.get("reason")) == (by, reason), f"{r.key} at {t}"
        assert sorted(c["kind"] for c in fs._traffic["conflicts"]) == kinds
