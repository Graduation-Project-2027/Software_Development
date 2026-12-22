"""What a robot on a lane curve publishes on /plan (lane_path.py and mission_manager_node.py,
imported with stand-ins for ROS)."""
import math
import threading

import pytest

import ros_stub

mm = ros_stub.mission_manager_module()

from amr_mission_control.lane_path import progress_index, resume  # noqa: E402

LINE = [(0.1 * i, 0.0) for i in range(101)]


def test_progress_follows_the_robot_and_never_goes_back():
    assert progress_index(LINE, 3.02, 0.05) == 20      # at most 2 m per look
    assert progress_index(LINE, 3.02, 0.05, 20) == 30
    assert progress_index(LINE, 1.0, 0.0, 30) == 30


def test_progress_does_not_jump_to_the_end_of_a_loop():
    loop = [(2 * math.cos(a / 20), 2 * math.sin(a / 20)) for a in range(126)]     # ends where it starts
    assert progress_index(loop, *loop[-1]) < 3


def test_resume_after_a_back_off_drives_the_stretch_in_between():
    pts, k = resume(LINE, 2.0, 0.0, 60)
    assert pts is LINE and k == 20
    assert resume(LINE, 6.05, 0.0, 60)[1] in (60, 61)


def test_resume_of_a_second_lap_stays_in_the_second_lap():
    lap = [(2 * math.cos(math.pi * a / 60), 2 * math.sin(math.pi * a / 60)) for a in range(120)]
    assert resume(lap * 2, *lap[30], 150)[1] == 150


def test_resume_off_the_route_leads_back_to_it_without_a_gap():
    pts, k = resume(LINE, 0.0, 2.0, 0)
    assert math.dist(pts[k], (0, 2)) < 0.11
    assert max(math.dist(a, b) for a, b in zip(pts[k:], pts[k + 1:])) < 0.11
    assert pts[-1] == LINE[-1]


class Future:
    """A goal that ends after n looks at it."""
    accepted, status = True, 4

    def __init__(self, value=None, looks=0, on_look=None):
        self.value, self.looks, self.on_look = value, looks, on_look

    def done(self):
        self.looks -= 1
        if self.on_look:
            self.on_look()
        return self.looks < 0

    def result(self):
        return self.value

    def cancel_goal_async(self):
        pass


@pytest.fixture
def node(monkeypatch):
    n = mm.MissionManagerNode.__new__(mm.MissionManagerNode)
    n.plans = []
    n._plan_pub = ros_stub.Msg(publish=lambda m: n.plans.append(m))
    n._cmd_vel_pub = ros_stub.Msg(publish=lambda m: None)
    n.get_clock = lambda: ros_stub.Msg(now=lambda: ros_stub.Msg(to_msg=lambda: "now"))
    n._log = lambda text: None
    n._lane_path, n._lane_k, n._plan_left, n._lane_path_lock = None, 0, False, threading.Lock()
    n._cancel_requested = n._paused = n._estop_latched = False
    n._nav_goal_handle = None
    n._robot_pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    n.p_nav_timeout, n.p_nav_poll, n.p_lane_timeout, n.p_lane_radius, n.p_lane_step = 5, 0.001, 60, 0.6, 0.05
    n._fleet = {"managed": True, "hold": False, "beat": math.inf, "ttl": 2.0}
    n._state = mm.MissionState.NAVIGATING
    monkeypatch.setattr(mm.time, "sleep", lambda s: None)
    return n


def drive(n, on_look, looks=5):
    handle = Future()
    handle.get_result_async = lambda: Future(Future(), looks, on_look)
    n._follow_client = ros_stub.Msg(send_goal_async=lambda goal: Future(handle), wait_for_server=lambda **k: True)


def xs(msg):
    return [p.pose.position.x for p in msg.poses]


def test_the_rest_of_the_curve_is_published_and_cleared_at_the_end(node):
    def look():
        node._robot_pose["x"] += 1.0
        node._publish_lane_path()      # the 1 Hz timer
    drive(node, look)
    assert node._send_follow(LINE) is True
    starts = [xs(m)[0] for m in node.plans[:-1]]
    assert starts[0] == 0.0 and starts == sorted(starts) and starts[-1] >= 4.9
    assert all(xs(m)[-1] == LINE[-1][0] for m in node.plans[:-1])
    assert all((m.header.frame_id, m.header.stamp) == ("map", "now") for m in node.plans)
    assert xs(node.plans[-1]) == []
    n = len(node.plans)
    node._publish_lane_path()           # the timer after the end: Nav2's own /plan is left alone
    node._end_lane_path()
    assert len(node.plans) == n


@pytest.mark.parametrize("stop", ["_handle_stop", "_handle_pause", "estop"])
def test_stop_pause_and_estop_clear_it_at_once(node, stop):
    seen = []

    def look():
        if seen:
            return
        getattr(node, stop)() if stop != "estop" else node._latch_estop("test")
        seen.append(list(node.plans))
    drive(node, look)
    assert node._send_follow(LINE) is False
    assert xs(seen[0][-1]) == [], "cleared by the command itself, not when the mission thread notices"
    node._publish_lane_path()
    assert xs(node.plans[-1]) == [] and len(node.plans) == len(seen[0])


def test_a_hold_leaves_it_standing_until_the_mission_is_stopped(node):
    drive(node, lambda: node._fleet.update(hold=True))
    assert node._send_follow(LINE) == "held"
    assert xs(node.plans[-1])
    node._handle_stop()
    assert xs(node.plans[-1]) == []


def test_a_reversed_back_off_is_published_too(node):
    node._robot_pose["x"] = 3.0
    drive(node, None)
    assert node._follow_reverse([(3.0, 0.0), (1.5, 0.0), (1.5, -2.0)]) is True
    first = node.plans[0].poses
    assert (first[0].pose.position.x, first[-1].pose.position.y) == (3.0, -2.0)
    assert xs(node.plans[-1]) == []


def test_a_straight_back_off_is_published_too(node):
    node._robot_pose["x"] = 3.0
    node._update_robot_pose = lambda: None
    node._drive_to_map_point = lambda *a, **k: bool(xs(node.plans[-1]))
    assert node._drive_back_off([(3.0, 0.0), (2.0, 0.0), (1.0, 0.0)]) is True
    assert xs(node.plans[0]) == [3.0, 2.0, 1.0] and xs(node.plans[-1]) == []
