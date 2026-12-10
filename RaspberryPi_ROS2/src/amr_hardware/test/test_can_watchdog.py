"""Decision logic of scripts/can-watchdog (pure Python, no CAN interface needed).

    cd RaspberryPi_ROS2/src/amr_hardware && python3 -m pytest test
"""

import importlib.machinery
import importlib.util
import os

import pytest

SCRIPT = os.path.join(os.path.dirname(__file__), *[".."] * 3, "scripts", "can-watchdog")


@pytest.fixture(scope="module")
def wd():
    if not os.path.exists(SCRIPT):
        pytest.skip("scripts/can-watchdog not found (package installed outside the repository)")
    loader = importlib.machinery.SourceFileLoader("can_watchdog", SCRIPT)
    spec = importlib.util.spec_from_loader("can_watchdog", loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


def test_stalled_transmit_restarts_after_the_stall_time(wd):
    d = wd.StallDetector(2.0)
    assert not d.update(0.0, 500, 10, "ERROR-ACTIVE", True)    # first look: no history
    assert not d.update(1.0, 500, 10, "ERROR-ACTIVE", True)    # stuck for 0 s
    assert not d.update(2.0, 500, 10, "ERROR-ACTIVE", True)    # 1 s
    assert d.update(3.0, 500, 10, "ERROR-ACTIVE", True)        # 2 s: restart
    assert not d.update(4.0, 500, 10, "ERROR-ACTIVE", True)    # starts counting again


def test_moving_counter_or_empty_queue_is_healthy(wd):
    d = wd.StallDetector(1.0)
    for t in range(10):
        assert not d.update(float(t), 100 + t * 50, 3, "ERROR-ACTIVE", True)   # busy but sending
    d = wd.StallDetector(1.0)
    for t in range(10):
        assert not d.update(float(t), 100, 0, "ERROR-ACTIVE", True)            # idle: nothing queued


def test_no_restart_when_nobody_acknowledges_or_bus_off(wd):
    for state in ("ERROR-PASSIVE", "BUS-OFF", "STOPPED", None):
        d = wd.StallDetector(1.0)
        for t in range(10):
            assert not d.update(float(t), 100, 10, state, True)


def test_interface_down_is_left_alone(wd):
    d = wd.StallDetector(1.0)
    for t in range(10):
        assert not d.update(float(t), 100, 10, "ERROR-ACTIVE", False)


def test_restarts_are_spaced(wd):
    d = wd.StallDetector(0.0)
    assert not d.update(0.0, 1, 5, "ERROR-ACTIVE", True)
    assert d.update(1.0, 1, 5, "ERROR-ACTIVE", True)
    restarts = sum(d.update(1.0 + t * 0.5, 1, 5, "ERROR-ACTIVE", True) for t in range(1, 9))
    assert restarts == 0                       # within MIN_RESTART_GAP of the first
    assert d.update(1.0 + wd.MIN_RESTART_GAP, 1, 5, "ERROR-ACTIVE", True)
