"""Fleet manager (fleet_server.py): links, traffic control, layout sync, dispatch. Runs without ROS."""
import base64
import io
import json
import math
import os
import socket
import struct
import sys
import threading
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import fleet_server as fs  # noqa: E402


class FakeLink:
    connected, error, stopped = True, None, False

    def __init__(self, ok=True):
        self.ok, self.sent = ok, []

    def publish(self, topic, msg):
        if self.ok:
            self.sent.append((topic, msg))
        return self.ok

    def command(self, cmd):
        return self.publish("/mission_control/command", {"data": json.dumps(cmd)})

    def commands(self, action):
        cmds = [json.loads(m["data"]) for t, m in self.sent if t == "/mission_control/command"]
        return [c for c in cmds if c["action"] == action]


@pytest.fixture(autouse=True)
def clean(tmp_path, monkeypatch):
    for name in ("REGISTRY_FILE", "LAYOUT_FILE"):
        monkeypatch.setattr(fs, name, str(tmp_path / f"{name}.json"))
    layout = json.loads(json.dumps(fs._layout))
    stores = (fs._robots, fs._manual_hosts, fs._events, fs._flipped, fs._retreats, fs._breakers,
              fs._breaker_failed, fs._no_retreat, fs._sent_tasks, fs._ssh_users)
    for s in stores:
        s.clear()
    fs._ring.update(since={}, reported=set(), go=None, ended=-math.inf)
    yield
    for s in stores:
        s.clear()
    fs._layout.clear()
    fs._layout.update(layout)
    fs._traffic["conflicts"] = []


def feed(r, state):
    """A /mission_control/state message as rosbridge delivers it."""
    link = fs.RosLink(r)
    link._on({"op": "publish", "topic": "/mission_control/state", "msg": {"data": json.dumps(state)}})


def robot(key, x=0.0, y=0.0, plan=(), fp="f1", state="NAVIGATING", step="navigating", **mission):
    r = fs._robots[key] = fs.Robot(key)
    r.adopted, r.link, r.host = True, FakeLink(), "10.0.0.1"
    r.info = fs._clean_info({"id": key, "stack": {"running": True, "mode": "navigation", "map": "m"}})
    r.maps = [{"name": "m", "fingerprint": fp}]
    r.seen = time.monotonic()
    feed(r, {"state": state, "current_step": step, "robot_pose": {"x": x, "y": y, "yaw": 0.0}, "speed": 0.4,
             **mission})
    r.plan, r.plan_at = [{"x": a, "y": b} for a, b in plan], time.monotonic()
    return r


def crossing(**kw):
    """Two robots whose paths cross at the origin."""
    a = robot("A", -1.5, 0, [(-1.5 + 0.1 * i, 0) for i in range(31)], **kw)
    b = robot("B", 0, -1.5, [(0, -1.5 + 0.1 * i) for i in range(31)])
    return a, b


def held(*robots):
    return [r for r in robots if r.hold]


# ── traffic ──
def test_crossing_holds_exactly_one_and_tells_it():
    a, b = crossing()
    fs._traffic_tick()
    assert len(held(a, b)) == 1
    beats = {r.machine: r.link.commands("fleet_heartbeat")[-1]["hold"] for r in (a, b)}
    assert sorted(beats.values()) == [False, True]


def test_hold_survives_the_held_robots_plan_going_stale():
    a, b = crossing()
    fs._traffic_tick()
    lo, = held(a, b)
    lo.plan_at -= 60            # its goal is cancelled: no new /plan comes
    lo.clear_since = None
    fs._traffic_tick()
    assert lo.hold and lo.clear_since is None


def test_priority_decides_a_crossing():
    a, b = crossing()
    b.info["priority"] = 5
    fs._traffic_tick()
    assert held(a, b) == [a]


def test_leader_goes_before_a_follower_with_higher_priority():
    leader = robot("A", 0, 0, [(0.1 * i, 0) for i in range(31)])
    follower = robot("B", -1.2, 0, [(-1.2 + 0.1 * i, 0) for i in range(31)])
    follower.info["priority"] = 5
    fs._traffic_tick()
    assert held(leader, follower) == [follower]


def test_parked_robot_is_passed_not_waited_for():
    a = robot("A", 0, 0, [(0.1 * i, 0) for i in range(31)])
    b = robot("B", 1.5, 0, state="IDLE", step="")
    fs._traffic_tick()
    assert not held(a, b) and [c["kind"] for c in fs._traffic["conflicts"]] == ["pass"]


def test_hold_lifts_after_the_way_stayed_clear():
    a, b = crossing()
    fs._traffic_tick()
    lo, = held(a, b)
    (b if lo is a else a).mission["robot_pose"].update(x=30.0, y=30.0)
    fs._traffic_tick()
    assert lo.hold
    lo.clear_since -= fs.RELEASE_AFTER
    fs._traffic_tick()
    assert not lo.hold


def test_head_on_backs_one_robot_off_along_the_lane():
    fs._set_layout({"racks": [], "drop_zones": [], "lanes": [
        {"id": "l1", "points": [{"x": -10, "y": 0}, {"x": 0, "y": 0}, {"x": 2, "y": 0}]},
        {"id": "l2", "points": [{"x": -4, "y": 5}, {"x": -4, "y": 0}, {"x": -10, "y": 0}]}]})
    a = robot("A", -1, 0, [(-1 + 0.1 * i, 0) for i in range(25)])
    b = robot("B", 1, 0, [(1 - 0.1 * i, 0) for i in range(25)])
    fs._traffic_tick()
    lo, = [r for r in (a, b) if r.hold and r.hold["retreat"]]
    beat = lo.link.commands("fleet_heartbeat")[-1]
    assert beat["hold"] and beat["retreat_id"] and len(beat["retreat"]) > 1
    hi = b if lo is a else a
    assert hi.hold["by"] == lo.machine, "it must not drive on before the other one is out of its way"
    end, start = beat["retreat"][-1], beat["retreat"][0]
    assert math.dist(end, fs._pose(hi)[:2]) > math.dist(start, fs._pose(hi)[:2])


def line(x0, y0, x1, y1, n=30):
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]


def test_hold_loop_lets_the_unblocked_robot_go():
    """B stands in A's way, A stands in C's way, and C outranks B where their paths meet."""
    a = robot("A", 1.9, 0, line(1.9, 0, 1, 2.9))
    b = robot("B", 1, 2.9, line(1, 2.9, 1, 0.9))
    c = robot("C", 0, 0, line(0, 0, 3, 0))
    c.info["priority"] = 5
    fs._traffic_tick()
    assert held(a, b, c) == [a, c]
    assert any("Hold loop" in e["text"] for e in fs._events)


def test_robot_with_right_of_way_that_stands_still_passes_it_on():
    a, b = crossing()
    fs._traffic_tick()
    lo, = held(a, b)
    hi = b if lo is a else a
    hi.last_move_at = hi.moving_since = time.monotonic() - fs.STUCK_AFTER - 1
    fs._traffic_tick()
    assert held(a, b) == [hi]


def test_unread_fingerprint_still_counts_as_the_same_map():
    a, b = crossing(fp=None)
    fs._traffic_tick()
    assert len(held(a, b)) == 1
    a.hold = b.hold = None
    a.maps = [{"name": "m", "fingerprint": "other"}]
    fs._traffic_tick()
    assert not held(a, b)


def test_returning_robot_is_traffic():
    # mission_manager leaves current_step at the finished task's last step
    a, b = crossing(state="RETURNING", step="dropping")
    fs._traffic_tick()
    assert len(held(a, b)) == 1


def test_dropped_robot_keeps_its_claim_until_its_lease_ran_out():
    a, b = crossing()
    fs._traffic_tick()
    lo, = held(a, b)
    hi = b if lo is a else a
    hi.link.connected = False
    lo.clear_since = time.monotonic() - 60
    fs._traffic_tick()
    assert lo.hold, "released while the dropped robot may still be driving"
    hi.beat_at -= fs.HEARTBEAT_TTL + 1.0
    lo.clear_since = time.monotonic() - 60
    fs._traffic_tick()
    assert not lo.hold


def test_forgotten_winner_does_not_stop_the_heartbeats():
    a, b = crossing()
    fs._traffic_tick()
    lo, = held(a, b)
    del fs._robots[(b if lo is a else a).machine]
    fs._warnings()
    n = len(lo.link.commands("fleet_heartbeat"))
    fs._traffic_tick()
    assert len(lo.link.commands("fleet_heartbeat")) == n + 1


@pytest.mark.parametrize("bad", [
    {"robot_pose": {"x": None, "y": 0}}, {"robot_pose": [1, 2]}, {"robot_pose": {"x": float("nan"), "y": 0, "yaw": 0}},
    {"speed": "fast"}, {"queue": 3}, {"locations": []}, {"locations": {"racks": [1]}}, {"current_task": "x"},
    {"current_task": {"from": 1, "to": None}}, {"state": ["NAVIGATING"]},
])
def test_one_odd_state_does_not_stop_the_others(bad):
    a, b = crossing()
    c = robot("C", 20, 20)
    feed(c, {"state": "NAVIGATING", "robot_pose": {"x": 20, "y": 20, "yaw": 0}, **bad})
    fs._set_layout({"racks": [], "drop_zones": [], "lanes": []})
    fs._traffic_tick()
    fs._layout_tick()
    json.loads(json.dumps(fs._state(), allow_nan=False))
    assert len(held(a, b)) == 1


def test_odd_beacons_do_not_break_the_state():
    fs._seen({"machine": "m1", "id": 5, "priority": "x", "stack": "on", "launcher": "a", "domain_id": []}, "10.0.0.9")
    r = fs._robots["m1"]
    assert r.info["id"] is None and r.info["priority"] == 0 and r.info["launcher"] == 8088
    json.dumps(fs._state(), allow_nan=False)


# ── speed cap and robots that drop off ──
def test_speed_cap_is_sent_on_every_new_link():
    r = robot("A")
    r.info["max_speed"] = 0.3
    fs._speed_tick()
    fs._speed_tick()
    assert [c["speed"] for c in r.link.commands("set_speed")] == [0.3]
    r.link.connected = False
    fs._speed_tick()
    r.link.connected = True
    fs._speed_tick()
    assert len(r.link.commands("set_speed")) == 2
    r.info["max_speed"] = 0.5
    r.link.ok = False
    fs._speed_tick()            # lost on the way: sent again
    r.link.ok = True
    fs._speed_tick()
    assert r.link.commands("set_speed")[-1]["speed"] == 0.5


def drop(r):
    r.link.connected = False
    r.beat_at = -math.inf
    fs._traffic_tick()


def peers_near(r, x, y):
    """Points of the last /fleet/peers cloud of r (at the origin, yaw 0) around (x, y)."""
    data = base64.b64decode([m for t, m in r.link.sent if t == "/fleet/peers"][-1]["data"])
    return [p for p in struct.iter_unpack("<fff", data) if math.dist(p[:2], (x, y)) < 0.7]


def test_dropped_robot_stays_an_obstacle_until_it_is_back():
    a = robot("A", 0, 0, [(0.1 * i, 0) for i in range(31)])
    b = robot("B", 1.5, 0, carrying=True)
    drop(b)
    b.info["stack"] = None                  # its launcher stops answering or its stack is gone
    b.maps = []
    fs._traffic_tick()
    assert b.lost and b.lost["carrying"] and peers_near(a, 1.5, 0)
    assert not a.hold and [c["kind"] for c in fs._traffic["conflicts"]] == ["pass"]
    assert any("dropped off" in w["text"] for w in fs._warnings())
    b.link.connected = True
    b.info["stack"] = {"running": True, "mode": "navigation", "map": "m"}
    feed(b, {"state": "IDLE", "robot_pose": {"x": 0.0, "y": 0.0, "yaw": 0.0}})
    fs._traffic_tick()
    assert b.lost, "rebooted and not localized: the origin is not where it is"
    feed(b, {"state": "IDLE", "robot_pose": {"x": 8.0, "y": 0.0, "yaw": 0.1}})
    fs._traffic_tick()
    assert not b.lost and not peers_near(a, 1.5, 0) and peers_near(a, 8, 0)


def test_dropped_robot_survives_a_server_restart():
    b = robot("B", 1.5, 0)
    drop(b)
    c = robot("C", 5, 5)
    fs._save_registry(closing=True)         # C was still linked when the server stopped
    fs._robots.clear()
    fs._load_registry()
    assert (fs._robots["B"].lost["x"], fs._robots["C"].lost["x"]) == (1.5, c.mission["robot_pose"]["x"])
    a = robot("A", 0, 0, [(0.1 * i, 0) for i in range(31)])
    fs._traffic_tick()
    assert peers_near(a, 1.5, 0)
    json.dumps(fs._state(), allow_nan=False)


class Request(fs.Handler):
    def __init__(self):     # no socket: just the routing
        self.answer = None

    def _json(self, code, payload):
        self.answer = code, payload


def test_operator_clears_a_dropped_robot():
    a, b = robot("A", 0, 0), robot("B", 1.5, 0)
    req = Request()
    with pytest.raises(fs.ApiError):        # still linked: not an obstacle to clear
        req._api("POST", ["robots", "B", "clear_obstacle"], {})
    drop(b)
    req._api("POST", ["robots", "B", "clear_obstacle"], {})
    assert req.answer[0] == 200
    for _ in range(3):
        fs._traffic_tick()
    assert not b.lost and not peers_near(a, 1.5, 0)
    fs._robots.clear()
    fs._load_registry()
    assert not fs._robots["B"].lost


# ── addresses ──
def test_second_address_does_not_drop_a_working_link():
    r = robot("A")
    link = r.link
    link.stop = lambda: pytest.fail("the working link was dropped")
    fs._seen({"machine": "A", "id": "A"}, "192.168.1.7")
    assert r.link is link and r.host == "10.0.0.1"


def test_new_address_is_taken_once_the_old_one_is_silent():
    r = robot("A")
    r.link.connected, stopped = False, []
    r.link.stop = lambda: stopped.append(1)
    fs._seen({"machine": "A", "id": "A"}, "192.168.1.7")
    assert r.host == "192.168.1.7" and r.link is None and stopped


# ── layout and occupancy ──
LAYOUT = {"lanes": [], "racks": [{"id": "r1", "name": "R1", "x": 1, "y": 1}, {"id": "r2", "name": "R2", "x": 9, "y": 1}],
          "drop_zones": [{"id": "z1", "name": "Z1", "x": 5, "y": 5}, {"id": "z2", "name": "Z2", "x": 7, "y": 5}]}


def locations(**states):
    loc = json.loads(json.dumps({k: fs._layout[k] for k in ("lanes", "racks", "drop_zones")}))
    for it in loc["racks"] + loc["drop_zones"]:
        it["state"] = states.get(it["id"], it["state"])
    return loc


def fleet_state(sid):
    return next(s["state"] for s in fs._layout["racks"] + fs._layout["drop_zones"] if s["id"] == sid)


def test_moved_rack_reaches_the_others_and_the_gui():
    fs._set_layout(LAYOUT)
    a, b = robot("A", locations=locations()), robot("B", 9, 9, locations=locations())
    fs._layout_tick()
    rev = fs._layout["rev"]
    feed(a, {"state": "IDLE", "robot_pose": {"x": 0, "y": 0, "yaw": 0}, "locations": locations(r1="free")})
    fs._layout_tick()
    assert fleet_state("r1") == "free"
    assert {"action": "set_location_state", "id": "r1", "state": "free"} in b.link.commands("set_location_state")
    assert fs._layout["rev"] > rev, "the GUI only reloads the layout on a new rev"


def test_rack_moved_while_the_manager_was_down_is_not_undone():
    fs._set_layout(LAYOUT)
    robot("A", locations=locations())
    fs._layout_tick()
    fs._save_registry()
    fs._robots.clear()
    fs._load_registry()
    r = fs._robots["A"]
    r.link = FakeLink()
    feed(r, {"state": "IDLE", "robot_pose": {"x": 0, "y": 0, "yaw": 0}, "locations": locations(z1="occupied")})
    fs._layout_tick()
    assert fleet_state("z1") == "occupied"
    assert not r.link.commands("set_location_state")


def test_layout_is_sent_again_when_the_send_failed():
    fs._set_layout(LAYOUT)
    r = robot("A")
    r.link.ok = False
    fs._layout_tick()
    r.link.ok = True
    fs._layout_tick()
    assert r.link.commands("update_locations") and r.link.commands("update_lanes")


@pytest.mark.parametrize("bad", [{"lane_corner_radius": None}, {"racks": [{"id": "r", "x": float("nan"), "y": 0}]},
                                 {"lanes": [3]}, {"lanes": None}])
def test_bad_layout_changes_nothing(bad):
    fs._set_layout(LAYOUT)
    before = json.dumps(fs._layout)
    with pytest.raises(fs.ApiError) as e:
        fs._set_layout({**LAYOUT, "racks": [], **bad})
    assert e.value.code == 400 and json.dumps(fs._layout) == before


@pytest.mark.parametrize("missing", ["lanes", "racks", "drop_zones"])
def test_incomplete_layout_is_refused(missing):
    fs._set_layout(LAYOUT)
    before = json.dumps(fs._layout)
    with pytest.raises(fs.ApiError):
        fs._set_layout({k: v for k, v in LAYOUT.items() if k != missing})
    assert json.dumps(fs._layout) == before


def test_save_from_a_stale_gui_keeps_the_occupancy():
    fs._set_layout(LAYOUT)
    stale = json.loads(json.dumps(fs._layout))
    next(s for s in fs._layout["racks"] if s["id"] == "r1")["state"] = "free"
    fs._set_layout({**stale, "racks": stale["racks"] + [{"id": "r3", "x": 3, "y": 3}]})
    assert fleet_state("r1") == "free" and fleet_state("r3") == "occupied"
    fs._set_layout(stale, source="AMR-01")      # an import takes the robot's occupancy
    assert fleet_state("r1") == "occupied"


# ── dispatch ──
def test_a_free_slot_is_given_to_one_robot_only():
    fs._set_layout(LAYOUT)
    a = robot("A", state="IDLE", step="")
    robot("B", 9, 9, state="IDLE", step="")
    fs._dispatch({"type": "transport", "from_id": "r1", "to_id": "z1", "robot": "A"})
    with pytest.raises(fs.ApiError) as e:      # at once, before A's queue shows the task
        fs._dispatch({"type": "transport", "from_id": "r2", "to_id": "z1", "robot": "B"})
    assert e.value.code == 409
    fs._sent_tasks.clear()
    task = {"type": "transport", "from": {"id": "r1"}, "to": {"id": "z1"}, "status": "running"}
    idle = {"state": "NAVIGATING", "robot_pose": {"x": 0, "y": 0, "yaw": 0}}
    feed(a, {**idle, "current_task": task})
    with pytest.raises(fs.ApiError):
        fs._dispatch({"type": "transport", "from_id": "r2", "to_id": "z1", "robot": "B"})
    fs._dispatch({"type": "transport", "from_id": "r2", "to_id": "z2", "robot": "B"})
    fs._sent_tasks.clear()
    feed(a, {**idle, "state": "ERROR", "current_task": {**task, "status": "failed"}})
    fs._dispatch({"type": "transport", "from_id": "r1", "to_id": "z1", "robot": "B"})


def test_dispatch_reports_a_task_that_was_not_sent():
    fs._set_layout(LAYOUT)
    robot("A", state="IDLE", step="").link.ok = False
    with pytest.raises(fs.ApiError):
        fs._dispatch({"type": "transport", "from_id": "r1", "to_id": "z1", "robot": "auto"})


def test_events_print_on_a_cp1252_pipe(monkeypatch):
    out = io.TextIOWrapper(io.BytesIO(), encoding="cp1252")
    monkeypatch.setattr(sys, "stdout", out)
    fs.event("Task R1 \u2192 Z1")
    out.flush()
    assert b"Task R1 ? Z1" in out.buffer.getvalue()
    assert fs._events[-1]["text"] == "Task R1 \u2192 Z1"


# ── the rosbridge link ──
class Rosbridge:
    """Accepts one WebSocket client. With read=False it stops reading, like a robot off the Wi-Fi."""

    def __init__(self, read):
        self.srv = socket.create_server(("127.0.0.1", 0))
        self.srv.settimeout(5)
        self.port, self.read, self.data = self.srv.getsockname()[1], read, b""
        self.done = threading.Event()
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        self.conn, _ = self.srv.accept()
        self.conn.recv(4096)
        self.conn.sendall(b"HTTP/1.1 101 Switching Protocols\r\n\r\n")
        while self.read:
            try:
                chunk = self.conn.recv(65536)
            except OSError:
                break
            if not chunk:
                break
            self.data += chunk
        self.done.set()

    def texts(self):
        out, d = [], self.data
        while len(d) >= 6:
            n, i = d[1] & 0x7F, 2
            if n == 126:
                n, i = struct.unpack(">H", d[2:4])[0], 4
            mask, body = d[i:i + 4], d[i + 4:i + 4 + n]
            out.append((d[0] & 0x0F, bytes(c ^ mask[j % 4] for j, c in enumerate(body))))
            d = d[i + 4 + n:]
        return [json.loads(t) for op, t in out if op == 1]


def open_link(bridge):
    r = robot("A")
    r.host, r.info["rosbridge"] = "127.0.0.1", bridge.port
    link = r.link = fs.RosLink(r)
    link.start()
    t0 = time.monotonic()
    while not link.connected and time.monotonic() - t0 < 5:
        time.sleep(0.01)
    assert link.connected
    return link


def test_robot_that_stops_reading_cannot_block_the_sender(monkeypatch):
    monkeypatch.setattr(fs, "SEND_TIMEOUT", 0.2)
    bridge = Rosbridge(read=False)
    link = open_link(bridge)
    longest, t_end = 0.0, time.monotonic() + 20
    while time.monotonic() < t_end:
        t0 = time.monotonic()
        ok = link.publish("/fleet/peers", {"data": base64.b64encode(bytes(200000)).decode()})
        longest = max(longest, time.monotonic() - t0)
        if not ok:
            break
    assert not ok and not link.connected and bridge.port
    assert longest < fs.HEARTBEAT_TTL
    link.stop()


def test_silent_link_is_given_up(monkeypatch):
    monkeypatch.setattr(fs, "SEND_TIMEOUT", 0.05)
    monkeypatch.setattr(fs, "LINK_SILENCE", 0.4)
    bridge = Rosbridge(read=False)     # kept: a collected socket would close the connection
    link = open_link(bridge)
    t0 = time.monotonic()
    while link.connected and time.monotonic() - t0 < 5:
        time.sleep(0.02)
    assert not link.connected and bridge.port
    assert any("no data from the robot" in e["text"] for e in fs._events)
    link.stop()


def test_detach_is_the_last_message_and_ends_the_thread():
    bridge = Rosbridge(read=True)
    link = open_link(bridge)
    assert link.command({"action": "fleet_heartbeat"})
    assert link.detach()
    assert not link.command({"action": "fleet_heartbeat"})
    link.join(3)
    assert not link.is_alive()
    assert bridge.done.wait(3)
    last = json.loads(bridge.texts()[-1]["msg"]["data"])
    assert last == {"action": "fleet_detach"}
