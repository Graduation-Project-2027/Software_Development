"""Mission state -> lights request (amr_mission_control/indication.py). Runs without ROS:
python -m pytest RaspberryPi_ROS2/src/amr_mission_control/test
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "amr_mission_control"))

import indication as ind  # noqa: E402


def test_mission_states():
    assert ind.indication("IDLE")[2] == ind.PHASE_IDLE
    assert ind.indication("RUNNING")[:3] == (ind.LIGHT_MOVING, ind.BUZZER_OFF, ind.PHASE_DRIVING)
    assert ind.indication("NAVIGATING", "navigating_to_rack")[2] == ind.PHASE_DRIVING
    assert ind.indication("RETURNING")[2] == ind.PHASE_DRIVING
    assert ind.indication("LIFTING")[:3] == (ind.LIGHT_MOVING, ind.BUZZER_FAST, ind.PHASE_LIFTING)
    assert ind.indication("DROPPING")[2] == ind.PHASE_LOWERING
    assert ind.indication("PAUSED")[:3] == (ind.LIGHT_PAUSED, ind.BUZZER_OFF, ind.PHASE_PAUSED)
    assert ind.indication("ERROR")[:3] == (ind.LIGHT_FAULT, ind.BUZZER_OFF, ind.PHASE_ERROR)


def test_docking_steps():
    assert ind.indication("NAVIGATING", "centering")[2] == ind.PHASE_DOCKING
    assert ind.indication("NAVIGATING", "inserting")[2] == ind.PHASE_DOCKING


def test_fleet_hold_pauses_and_flags():
    light, _, phase, flags = ind.indication("NAVIGATING", fleet_held=True, carrying=True)
    assert (light, phase) == (ind.LIGHT_PAUSED, ind.PHASE_PAUSED)
    assert flags == ind.FLAG_FLEET_HOLD | ind.FLAG_CARRYING


def test_error_beats_hold():
    assert ind.indication("ERROR", fleet_held=True)[2] == ind.PHASE_ERROR


def test_done_then_idle():
    assert ind.indication("IDLE", since_done=1.0)[2] == ind.PHASE_DONE
    assert ind.indication("IDLE", since_done=ind.DONE_SHOW_S + 0.1)[2] == ind.PHASE_IDLE
    assert ind.indication("COMPLETED")[2] == ind.PHASE_DONE


def test_manual_only_when_idle():
    assert ind.indication("IDLE", since_teleop=0.2)[2] == ind.PHASE_MANUAL
    assert ind.indication("IDLE", since_teleop=5.0)[2] == ind.PHASE_IDLE
    assert ind.indication("PAUSED", since_teleop=0.2)[2] == ind.PHASE_PAUSED


def test_health():
    everything = ind.HEALTH_LIDARS | ind.HEALTH_LOCALISED | ind.HEALTH_ODOM
    assert ind.health([0.1, 0.2], 0.05, 0.5) == everything
    assert ind.health([0.1, None], 0.05, 0.5) == ind.HEALTH_LOCALISED | ind.HEALTH_ODOM
    assert ind.health([0.1, 3.0], 0.05, 0.5) == ind.HEALTH_LOCALISED | ind.HEALTH_ODOM
    assert ind.health([], None, None) == 0      # no lidars configured: not "all fine"
    assert ind.health([0.1], 2.0, 5.0) == ind.HEALTH_LIDARS
