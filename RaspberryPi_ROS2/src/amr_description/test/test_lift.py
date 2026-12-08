"""Scissor lift: the URDF tree plus lift_joint_states.py must behave like the real
closed loop over the whole stroke.  No ROS needed: pip install pytest numpy xacro.

    cd RaspberryPi_ROS2/src/amr_description && python -m pytest test -q

The tree does not contain the two rails (the loop closures), so they are checked
here by forward kinematics:
  * pin F on the upper arm stays on the platform pivot      (platform <-> arms)
  * the carriage stays level on the base rail and moves only along y
  * the slider blocks stay level on the platform rail and move with the carriage
  * screw angle x lead = carriage travel                    (nut stays on the thread)
"""
import importlib.util
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro
import xacro.substitution_args

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF = os.path.join(PKG, "urdf", "urdf", "robot.urdf.xacro")

spec = importlib.util.spec_from_file_location(
    "lift_joint_states", os.path.join(PKG, "scripts", "lift_joint_states.py"))
K = importlib.util.module_from_spec(spec)
spec.loader.exec_module(K)

# platform pivot pin F in lift_base_link at the lowered pose (y, z), straight above
# the base pivot B (from the mechanical team's validated scissor_lift.urdf)
PIN_F = np.array([-0.028, 0.0672622543])


def expand(use_gazebo):
    xacro.substitution_args._eval_find = lambda pkg: PKG   # resolve to the source tree
    doc = xacro.process_file(URDF, mappings={"use_gazebo": str(use_gazebo).lower()})
    return ET.fromstring(doc.toxml())


def rpy_R(r, p, y):
    cr, sr, cp, sp = math.cos(r), math.sin(r), math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
            @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def fk(root, q):
    """World pose of every link for joint values q (unlisted joints at 0)."""
    joints = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        T = np.eye(4)
        if o is not None:
            T[:3, :3] = rpy_R(*[float(v) for v in o.get("rpy", "0 0 0").split()])
            T[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
        a = j.find("axis")
        axis = np.array([float(v) for v in (a.get("xyz") if a is not None else "1 0 0").split()])
        joints[j.find("child").get("link")] = (j.find("parent").get("link"), j, T, axis)
    W = {}

    def pose(link):
        if link in W:
            return W[link]
        if link not in joints:
            W[link] = np.eye(4)
            return W[link]
        parent, j, T, axis = joints[link]
        v = q.get(j.get("name"), 0.0)
        M = np.eye(4)
        if j.get("type") in ("revolute", "continuous"):
            k = axis / np.linalg.norm(axis)
            Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
            M[:3, :3] = np.eye(3) + math.sin(v) * Kx + (1 - math.cos(v)) * Kx @ Kx
        elif j.get("type") == "prismatic":
            M[:3, 3] = axis * v
        W[link] = pose(parent) @ T @ M
        return W[link]

    for link in joints:
        pose(link)
    return W


@pytest.fixture(scope="module")
def robot():
    return expand(False)


def rel(W, link):
    """Pose of link in lift_base_link."""
    return np.linalg.inv(W["lift_base_link"]) @ W[link]


def test_gazebo_variant_expands_and_drives_every_lift_joint():
    root = expand(True)
    text = ET.tostring(root, encoding="unicode")
    for name in K.JOINTS:
        assert f"lift_sim/{name}/cmd_pos" in text, name
    assert "<topic>lift_joint/cmd_pos</topic>" in text


def test_no_mimic_and_only_lift_joint_is_prismatic(robot):
    # sdformat converts URDF <mimic> into physics constraints that would fight
    # the per-joint controllers in Gazebo, so the lift must not use it.
    assert robot.find(".//mimic") is None
    movable = {j.get("name"): j.get("type") for j in robot.findall("joint")
               if j.get("name").startswith("lift") and j.get("type") != "fixed"}
    assert set(movable) == set(K.JOINTS) | {"lift_joint"}
    assert movable["lift_joint"] == "prismatic"


def test_joint_limits_cover_the_stroke(robot):
    lim = {j.get("name"): j.find("limit") for j in robot.findall("joint")
           if j.find("limit") is not None}
    assert float(lim["lift_joint"].get("upper")) <= K.LIFT_MAX
    top = K.joints_from_height(float(lim["lift_joint"].get("upper")))
    for name, v in top.items():
        lo, hi = float(lim[name].get("lower")), float(lim[name].get("upper"))
        assert lo - 1e-6 <= v <= hi + 1e-6, (name, v, lo, hi)


@pytest.mark.parametrize("h", np.linspace(0.0, 0.0828, 23))
def test_linkage_stays_closed(robot, h):
    q = K.joints_from_height(h)
    q["lift_joint"] = h
    W0, W = fk(robot, {}), fk(robot, q)

    plat0, plat = rel(W0, "lift_link"), rel(W, "lift_link")
    # platform moves straight up by h and stays level
    assert np.allclose(plat[:3, :3], plat0[:3, :3], atol=1e-9)
    assert np.allclose(plat[:3, 3] - plat0[:3, 3], [0, 0, h], atol=1e-9)

    # pin F of the upper arm stays on the platform pivot
    armf0, armf = rel(W0, "lift_arm_f"), rel(W, "lift_arm_f")
    F0 = np.array([0.0, *PIN_F, 1.0])
    for x in (-0.2, 0.2):
        F0[0] = x
        f_arm = np.linalg.inv(armf0) @ F0              # the pin as a point of the arm
        f_plat = np.linalg.inv(plat0) @ F0             # ... and of the platform
        assert np.allclose(armf @ f_arm, plat @ f_plat, atol=1e-7)

    # carriage rides the base rail: level, moves only along -y by the travel d
    d = K.D0 - 2 * K.A * math.cos(math.asin(h / (2 * K.A) + math.sin(K.THETA0)))
    car0, car = rel(W0, "lift_carriage"), rel(W, "lift_carriage")
    assert np.allclose(car[:3, :3], car0[:3, :3], atol=1e-8)
    assert np.allclose(car[:3, 3] - car0[:3, 3], [0, -d, 0], atol=1e-8)

    # slider blocks ride the platform rail and move with the carriage
    for s in ("lift_slider_l", "lift_slider_r"):
        s0, s1 = rel(W0, s), rel(W, s)
        assert np.allclose(s1[:3, :3], s0[:3, :3], atol=1e-8)
        assert np.allclose(s1[:3, 3] - s0[:3, 3], [0, -d, h], atol=1e-8)

    # the nut stays on the thread
    assert q["lift_screw_joint"] * K.RATIO == pytest.approx(d, abs=1e-12)
    assert K.height_from_screw(q["lift_screw_joint"]) == pytest.approx(h, abs=1e-9)


def test_stroke_numbers():
    assert K.LIFT_MAX == pytest.approx(0.08283, abs=1e-5)
    assert K.joints_from_height(-1.0) == K.joints_from_height(0.0)
    assert K.joints_from_height(1.0) == K.joints_from_height(K.LIFT_MAX)
    assert K.joints_from_height(0.0)["lift_screw_joint"] == pytest.approx(0.0, abs=1e-12)
