"""Real-robot drivers on the Raspberry Pi 5.

2x RPLidar A1M8 (/scan, /scan_rear) and the CAN bridge: hoverboard drive board,
STM32F411 body controller (e-stop, lights, lift) and the IMU, whose orientation filter runs
on a microcontroller and arrives on CAN (/imu/data). Included by
amr_bringup/bringup.launch.py when sim:=false; parameters in config/hardware.yaml.
"""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare("amr_hardware"), "config", "hardware.yaml"])

    return LaunchDescription([
        Node(
            package="rplidar_ros",
            executable="rplidar_composition",   # the only driver node the Jazzy package ships
            respawn=True,           # an A1M8 sometimes times out on start-up: try again
            respawn_delay=3.0,
            name="rplidar",
            namespace="front_lidar",
            parameters=[config],
            remappings=[("scan", "/scan")],
            output="screen",
        ),
        Node(
            package="rplidar_ros",
            executable="rplidar_composition",   # the only driver node the Jazzy package ships
            respawn=True,           # an A1M8 sometimes times out on start-up: try again
            respawn_delay=3.0,
            name="rplidar",
            namespace="rear_lidar",
            parameters=[config],
            remappings=[("scan", "/scan_rear")],
            output="screen",
        ),
        Node(
            package="amr_hardware",
            executable="can_bridge",
            name="can_bridge",
            parameters=[config],
            output="screen",
        ),
    ])
