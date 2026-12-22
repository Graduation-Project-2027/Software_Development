"""Autonomous navigation: SLAM Toolbox localization on a saved map + Nav2 (MPPI).

    ros2 launch amr_navigation navigation.launch.py              # real robot
    ros2 launch amr_navigation navigation.launch.py sim:=true    # Gazebo + RViz

Includes the robot bringup and the dual-lidar scan pipeline, so this is the
only launch needed (besides mission control) to run the AMR.
"""

import filecmp
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition
from nav2_common.launch import RewrittenYaml


# Where the simulated robot spawns on the bundled Hang1 map (amr_bringup/bringup.launch.py), [x, y, yaw].
HANG1_START_POSE = [-1.54532, 1.62148, 0.0144602]


def _start_params(map_file, start_pose, pkg_nav):
    """slam_toolbox parameters for where on the map the robot starts.

    slam_toolbox ignores map_start_at_dock whenever map_start_pose is set, so the pose is only
    passed when it is known: given on the command line, or for the bundled Hang1 pose graph (also
    a copy of it under another name). Any other map starts at its first pose, the dock.
    """
    graph = map_file + ".posegraph"
    if not os.path.isfile(graph):
        # slam_toolbox only logs this and then starts an empty map with the robot at the origin.
        raise RuntimeError(f"No pose graph {graph}: give map_file without extension")
    if start_pose:
        try:
            pose = [float(v) for v in start_pose.strip("[] ").split(",")]
        except ValueError:
            pose = []
        if len(pose) != 3 or not all(math.isfinite(v) for v in pose):
            raise RuntimeError(f"map_start_pose must be x,y,yaw (metres, radians), got '{start_pose}'")
        return {"map_start_pose": pose}
    bundled = os.path.join(pkg_nav, "maps", "Hang1.posegraph")
    if os.path.isfile(bundled) and filecmp.cmp(graph, bundled, shallow=False):
        return {"map_start_pose": HANG1_START_POSE}
    return {"map_start_at_dock": True}


def _slam(context, pkg_nav):
    """slam_toolbox on the saved map; it runs without a lifecycle manager, so activate it here."""
    map_file = LaunchConfiguration("map_file").perform(context)
    start = _start_params(map_file, LaunchConfiguration("map_start_pose").perform(context), pkg_nav)
    slam = LifecycleNode(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        namespace="",
        output="screen",
        parameters=[
            os.path.join(pkg_nav, "config", "slam_toolbox_localization.yaml"),
            {
                "use_sim_time": LaunchConfiguration("sim"),
                "use_lifecycle_manager": False,
                "map_file_name": map_file,
                **start,
            },
        ],
    )
    activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                LogInfo(msg="[Lifecycle] SLAM Toolbox activating."),
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(slam),
                    transition_id=Transition.TRANSITION_ACTIVATE,
                )),
            ],
        )
    )
    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam),
        transition_id=Transition.TRANSITION_CONFIGURE,
    ))
    return [LogInfo(msg=f"[Map] Starting on {map_file} with {start}."), activate, slam, configure]


def _nav2_with_map(context, pkg_nav):
    """Nav2, plus a map_server for the saved map image when there is one.

    Localization stays on the slam_toolbox pose graph (/map); the global
    costmap's static layer reads /map_static instead, so walls and no-go areas
    painted in the GUI map editor are respected by the planner.
    """
    use_sim_time = LaunchConfiguration("sim").perform(context) == "true"
    map_yaml = LaunchConfiguration("map_file").perform(context) + ".yaml"
    params = os.path.join(pkg_nav, "config", "navigation.yaml")
    actions = []
    if LaunchConfiguration("use_edited_map").perform(context) == "true" and os.path.exists(map_yaml):
        params = RewrittenYaml(
            source_file=params, param_rewrites={"map_topic": "/map_static"}, convert_types=True,
        ).perform(context)
        actions += [
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server_static",
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim_time,
                    "yaml_filename": map_yaml,
                    "topic_name": "map_static",
                    "frame_id": "map",
                }],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_map_static",
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim_time,
                    "autostart": True,
                    "node_names": ["map_server_static"],
                }],
            ),
            LogInfo(msg=f"[Map] Global planning on the saved image {map_yaml} (/map_static)."),
        ]
    else:
        actions.append(LogInfo(msg="[Map] Global planning on the live SLAM map (/map)."))

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"])),
        launch_arguments={"use_sim_time": "true" if use_sim_time else "false", "params_file": params}.items(),
    ))
    return actions


def generate_launch_description():
    pkg_nav = get_package_share_directory("amr_navigation")
    sim = LaunchConfiguration("sim")

    args = [
        DeclareLaunchArgument(
            "sim", default_value="false", choices=["true", "false"],
            description="true: Gazebo simulation + RViz instead of the real robot"),
        DeclareLaunchArgument(
            "rviz", default_value=sim,
            description="Open RViz (defaults to the value of sim)"),
        DeclareLaunchArgument(
            "world", default_value="worlds/warehouse_v2.sdf",
            description="Gazebo world, relative to amr_description (sim only)"),
        DeclareLaunchArgument(
            "map_file", default_value=os.path.join(pkg_nav, "maps", "Hang1"),
            description="slam_toolbox serialized map (.posegraph/.data) without extension"),
        DeclareLaunchArgument(
            "map_start_pose", default_value="",
            description="Where the robot starts on the map, x,y,yaw (use map_start_pose:=x,y,yaw). "
                        "Empty: the first pose of the map (the dock), or the spawn pose on Hang1"),
        DeclareLaunchArgument(
            "start_delay", default_value=PythonExpression(["'10.0' if '", sim, "' == 'true' else '0.0'"]),
            description="Seconds to wait for the base (Gazebo) before starting SLAM and Nav2"),
        DeclareLaunchArgument(
            "use_edited_map", default_value="true", choices=["true", "false"],
            description="Plan on the saved map image (<map_file>.yaml, editable in the GUI) "
                        "instead of the live SLAM map"),
    ]

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("amr_bringup"), "launch", "bringup.launch.py"])),
        launch_arguments={"sim": sim, "rviz": "false", "world": LaunchConfiguration("world")}.items(),
    )

    scan_pipeline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("amr_mapping"), "launch", "scan_pipeline.launch.py"])),
        launch_arguments={"use_sim_time": sim}.items(),
    )

    slam = OpaqueFunction(function=_slam, args=[pkg_nav])
    nav2_and_map = OpaqueFunction(function=_nav2_with_map, args=[pkg_nav])

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", os.path.join(pkg_nav, "rviz", "navigation.rviz")],
        parameters=[{"use_sim_time": sim}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    # rviz goes before bringup: an include sets its launch arguments in this file's scope too, so
    # after it "rviz" is the "false" passed to the bringup and RViz would never open.
    return LaunchDescription(args + [
        rviz,
        bringup,
        TimerAction(
            period=LaunchConfiguration("start_delay"),
            actions=[scan_pipeline, slam, nav2_and_map],
        ),
    ])
