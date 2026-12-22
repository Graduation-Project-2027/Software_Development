"""CAN LED logic of can-watchdog, with fake files and a fake clock (runs on any computer).

    cd RaspberryPi_ROS2 && python3 -m pytest scripts/test
"""

import importlib.machinery
import importlib.util
import os

import pytest

SCRIPT = os.path.join(os.path.dirname(__file__), "..", "can-watchdog")


class Stop(Exception):
    pass


@pytest.fixture
def run_led(monkeypatch, tmp_path):
    """run_led(counts, start) -> LED value after each 0.1 s pass; counts are rx_packets readings."""
    loader = importlib.machinery.SourceFileLoader("can_watchdog_led", SCRIPT)
    module = importlib.util.module_from_spec(importlib.util.spec_from_loader("can_watchdog_led", loader))
    loader.exec_module(module)

    def run(counts, start):
        led = tmp_path / "brightness"
        led.write_text(start)
        seen = []

        def sleep(_):
            seen.append(led.read_text())
            if len(seen) == len(counts):
                raise Stop

        monkeypatch.setattr(module, "read_int", lambda path: counts[len(seen)])
        monkeypatch.setattr(module.time, "monotonic", lambda: 100.0 + 0.1 * len(seen))
        monkeypatch.setattr(module.time, "sleep", sleep)
        with pytest.raises(Stop):
            module.blink_led("can0", str(led))
        return "".join(seen)

    return run


def test_blinks_while_frames_arrive(run_led):
    assert run_led([1, 2, 3, 4, 5, 6], "0") == "010101"


def test_goes_dark_when_the_bus_goes_quiet(run_led):
    assert run_led([1, 2] + [2] * 10, "0").endswith("00000")


def test_led_left_on_by_a_killed_watchdog_is_switched_off(run_led):
    assert run_led([7] * 5, "1") == "00000"


def test_missing_interface_and_its_return_do_not_count_as_traffic(run_led):
    assert run_led([5, None, None, 0, 0], "0") == "00000"
