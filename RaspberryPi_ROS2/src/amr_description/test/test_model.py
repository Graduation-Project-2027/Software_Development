"""Whole robot model and worlds: one link tree, files that exist with the exact case
(the robot runs Linux), geometry that matches the CAN bridge, and usable worlds.
No ROS or Gazebo needed, same as test_lift.py.
"""
import math
import os
import re
import xml.etree.ElementTree as ET

import pytest

from test_lift import PKG, expand

SRC = os.path.dirname(PKG)
WORLDS = ["warehouse_v2.sdf", "boxed_nav_test.sdf"]


def read(*parts):
    with open(os.path.join(SRC, *parts), encoding="utf-8") as f:
        return f.read()


def exists_exact(path):
    """True if path (relative to the package) exists with this exact case."""
    folder = PKG
    for part in path.split("/"):
        if part not in os.listdir(folder):
            return False
        folder = os.path.join(folder, part)
    return True


@pytest.mark.parametrize("use_gazebo", [False, True])
def test_single_tree_and_valid_references(use_gazebo):
    root = expand(use_gazebo)
    links = [e.get("name") for e in root.findall("link")]
    joints = [e.get("name") for e in root.findall("joint")]
    children = [e.find("child").get("link") for e in root.findall("joint")]
    parents = [e.find("parent").get("link") for e in root.findall("joint")]
    assert len(set(links)) == len(links) and len(set(joints)) == len(joints)
    assert len(set(children)) == len(children)
    assert set(children) | set(parents) <= set(links)
    assert set(links) - set(children) == {"base_footprint"}
    for g in root.findall("gazebo"):
        assert g.get("reference") in (None, *links, *joints)
    for tag in ("joint_name", "left_joint", "right_joint"):
        assert all(e.text in joints for e in root.iter(tag))


def test_meshes_exist():
    for mesh in expand(False).iter("mesh"):
        name = mesh.get("filename").replace("package://amr_description/", "")
        name = name.replace("file://", "").replace(PKG, "").lstrip("/\\")
        assert exists_exact(name), name


def test_wheels_match_the_can_bridge():
    root = expand(True)
    config = read("amr_hardware", "config", "hardware.yaml")
    for key in ("wheel_radius", "wheel_separation"):
        real = float(re.search(rf"^\s*{key}:\s*([\d.]+)", config, re.M).group(1))
        assert float(next(root.iter(key)).text) == pytest.approx(real), key


@pytest.mark.parametrize("name", WORLDS)
def test_world_systems_and_models(name):
    world = ET.parse(os.path.join(PKG, "worlds", name)).getroot().find("world")
    systems = {p.get("name").split("::")[-1] for p in world.findall("plugin")}
    assert {"Physics", "Sensors", "Imu", "UserCommands", "SceneBroadcaster"} <= systems
    for uri in world.iter("uri"):
        assert exists_exact(uri.text.replace("model://", "models/") + "/model.sdf"), uri.text


def test_robot_can_turn_in_place_where_it_spawns_in_the_boxed_world():
    launch = read("amr_bringup", "launch", "bringup.launch.py")
    x, y = (float(re.search(rf'"-{a}", "([-\d.]+)"', launch).group(1)) for a in "xy")
    world = ET.parse(os.path.join(PKG, "worlds", "boxed_nav_test.sdf")).getroot().find("world")
    for model in world.findall("model"):
        size = model.find("link/collision/geometry/box/size")
        if size is None:
            continue
        cx, cy = [float(v) for v in model.find("pose").text.split()][:2]
        sx, sy = [float(v) for v in size.text.split()][:2]
        gap = math.hypot(max(0.0, abs(x - cx) - sx / 2), max(0.0, abs(y - cy) - sy / 2))
        assert gap > math.hypot(0.35, 0.32) + 0.03, model.get("name")   # Nav2 footprint corner + padding
