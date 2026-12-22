"""Command handling of the mission manager after an e-stop or a failed task. Runs without ROS."""
import os
import sys
import threading
import types

import pytest

sys.path.insert(0, os.path.dirname(__file__))
import ros_stub  # noqa: E402

mm = ros_stub.mission_manager_module()
Node = mm.MissionManagerNode


def node(state):
    n = types.SimpleNamespace(
        _state=state, _task_queue=[], _lock=threading.RLock(), logs=[], started=[],
        _locations={"dock": {"x": 1.0, "y": 2.0, "yaw": 0.0}})
    n._log = n.logs.append
    n._handle_start = lambda: n.started.append(True)
    n._refuse_in_error = lambda what: Node._refuse_in_error(n, what)
    return n


DRIVES = [lambda n: Node._handle_return_to_dock(n),
          lambda n: Node._handle_navigate_to(n, {"x": 1.0, "y": 1.0})]


@pytest.mark.parametrize("drive", DRIVES)
def test_a_drive_sent_during_an_error_is_refused_not_queued(drive):
    n = node(mm.MissionState.ERROR)
    drive(n)
    assert not n._task_queue and not n.started and "refused" in n.logs[-1]


@pytest.mark.parametrize("drive", DRIVES)
def test_a_drive_starts_from_idle(drive):
    n = node(mm.MissionState.IDLE)
    drive(n)
    assert len(n._task_queue) == 1 and n.started
