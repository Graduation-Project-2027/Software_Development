"""Number checks for GUI commands (amr_mission_control/command_values.py). Runs without ROS."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "amr_mission_control"))

from command_values import BadCommand, number  # noqa: E402


def test_plain_numbers_and_clamping():
    assert number({"lx": 0.5}, "lx") == 0.5
    assert number({"lx": "0.25"}, "lx") == 0.25
    assert number({"lx": 7}, "lx", lo=-1.0, hi=1.0) == 1.0
    assert number({}, "lx", 0.0) == 0.0


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf"), None, "fast", [1], True])
def test_rejects_what_min_max_would_let_through(bad):
    with pytest.raises(BadCommand):
        number({"height": bad}, "height", 0.0, lo=0.0, hi=0.05)


def test_missing_without_default():
    with pytest.raises(BadCommand):
        number({}, "x")


def test_site_copies_and_checks():
    from command_values import site
    src = {"id": "r1", "x": "1.5", "y": 2, "name": "R1"}
    out = site(src, "rack")
    assert out == {"id": "r1", "x": 1.5, "y": 2.0, "yaw": 0.0, "name": "R1"}
    assert src["x"] == "1.5"                       # input left alone
    assert site({"x": 0, "y": 0, "yaw": None}, "dock")["yaw"] == 0.0
    for bad in ({"x": float("nan"), "y": 0}, {"y": 0}, {"x": 0, "y": 0, "yaw": "inf"}, [1, 2], None):
        with pytest.raises(BadCommand):
            site(bad, "rack")
