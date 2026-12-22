"""Launch file checks that run without ROS: the launch modules are replaced by stand-ins."""

import importlib.util
import pathlib
import sys
from unittest import mock

import pytest

SRC = pathlib.Path(__file__).resolve().parents[2]
STUBS = [
    "ament_index_python", "ament_index_python.packages", "launch", "launch.actions", "launch.conditions",
    "launch.events", "launch.launch_description_sources", "launch.substitutions", "launch_ros",
    "launch_ros.actions", "launch_ros.event_handlers", "launch_ros.events", "launch_ros.events.lifecycle",
    "launch_ros.substitutions", "lifecycle_msgs", "lifecycle_msgs.msg", "nav2_common", "nav2_common.launch",
]


class Recorder:
    """Stands in for a launch class and keeps what it was built with."""

    def __init__(self, *args, **kwargs):
        self.args, self.kwargs = args, kwargs


def load(relative):
    stubs = {name: mock.MagicMock() for name in STUBS}
    stubs["launch"].LaunchDescription = Recorder
    stubs["launch.actions"].IncludeLaunchDescription = type("Include", (Recorder,), {})
    stubs["launch_ros.actions"].Node = type("Node", (Recorder,), {})
    stubs["ament_index_python.packages"].get_package_share_directory = lambda name: str(SRC / name)
    with mock.patch.dict(sys.modules, stubs):
        spec = importlib.util.spec_from_file_location("launch_under_test", SRC / relative)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("path", [
    "amr_navigation/launch/navigation.launch.py", "amr_mapping/launch/mapping.launch.py"])
def test_rviz_is_decided_before_the_bringup_overwrites_the_argument(path):
    entities = load(path).generate_launch_description().args[0]
    kinds = [type(e).__name__ for e in entities]
    assert kinds.index("Node") < kinds.index("Include")


@pytest.fixture
def maps(tmp_path):
    """A package share with a bundled Hang1, a copy of it, and a map of another site."""
    folder = tmp_path / "maps"
    folder.mkdir()
    for name, content in (("Hang1", b"warehouse"), ("Copy", b"warehouse"), ("Site1", b"real site")):
        (folder / f"{name}.posegraph").write_bytes(content)
    return tmp_path


def test_start_pose_per_map(maps):
    nav = load("amr_navigation/launch/navigation.launch.py")

    def start(name, pose=""):
        return nav._start_params(str(maps / "maps" / name), pose, str(maps))

    assert start("Hang1") == {"map_start_pose": nav.HANG1_START_POSE}
    assert start("Copy") == {"map_start_pose": nav.HANG1_START_POSE}
    # map_start_pose would win over the dock, so it must not be there at all.
    assert start("Site1") == {"map_start_at_dock": True}
    assert start("Site1", "1, 2.5,-0.3") == {"map_start_pose": [1.0, 2.5, -0.3]}
    for bad in ("1,2", "a,b,c", "nan,0,0", "1,2,3,4"):
        with pytest.raises(RuntimeError):
            start("Site1", bad)
    with pytest.raises(RuntimeError):
        start("Missing")


def test_params_file_does_not_set_the_start_pose():
    text = (SRC / "amr_navigation/config/slam_toolbox_localization.yaml").read_text(encoding="utf-8")
    keys = [line.split(":")[0].strip() for line in text.splitlines()]
    assert "map_start_pose" not in keys and "map_start_at_dock" not in keys


def test_hang1_start_matches_the_gazebo_spawn():
    nav = load("amr_navigation/launch/navigation.launch.py")
    text = (SRC / "amr_bringup/launch/bringup.launch.py").read_text(encoding="utf-8")
    x, y, yaw = nav.HANG1_START_POSE
    assert f'"-x", "{x}", "-y", "{y}"' in text and f'"-Y", "{yaw}"' in text
