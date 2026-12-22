"""Just enough stand-ins for the ROS packages to import mission_manager_node.py without ROS, so
its routing and lane-curve code can be tested and simulated. Nothing here talks to anything."""
import importlib
import os
import sys
import types
from unittest import mock

ROS = ("rclpy", "std_msgs", "std_srvs", "amr_interfaces", "geometry_msgs", "nav_msgs", "sensor_msgs", "nav2_msgs",
       "rcl_interfaces", "tf2_ros")


class Msg(types.SimpleNamespace):
    """A message: fields appear on first use (msg.pose.position.x = 1.0)."""

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        value = [] if name == "poses" else Msg()
        setattr(self, name, value)
        return value


class Node:
    pass


class _Module(types.ModuleType):
    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return Node if name == "Node" else type(name, (Msg,), {"Goal": Msg})


def mission_manager_module():
    """The real module. The stand-ins leave sys.modules again, so no other test sees them."""
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
    if "amr_mission_control.mission_manager_node" in sys.modules:
        return sys.modules["amr_mission_control.mission_manager_node"]
    names = [*ROS, "rclpy.node", "rclpy.action", "rclpy.executors", "rclpy.callback_groups", "rclpy.qos", "rclpy.time",
             "std_msgs.msg", "std_srvs.srv", "amr_interfaces.msg", "geometry_msgs.msg", "nav_msgs.msg",
             "sensor_msgs.msg", "nav2_msgs.action", "rcl_interfaces.srv", "rcl_interfaces.msg"]
    with mock.patch.dict(sys.modules, {n: _Module(n) for n in names}):
        module = importlib.import_module("amr_mission_control.mission_manager_node")
    sys.modules["amr_mission_control.mission_manager_node"] = module
    return module
