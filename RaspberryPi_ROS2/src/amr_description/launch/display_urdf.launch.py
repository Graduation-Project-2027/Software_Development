"""Show the robot model in RViz with joint sliders.

    ros2 launch amr_description display_urdf.launch.py

The scissor lift is a closed loop: move the `lift_joint` slider and the arms,
carriage, sliders and screw follow (lift_joint_states, passthrough mode). The
GUI also shows sliders for those passive joints; they are overridden, ignore them.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('amr_description')
    gui = LaunchConfiguration('gui')

    args = [
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='Use joint_state_publisher_gui (sliders)'),
        DeclareLaunchArgument('rvizconfig',
                              default_value=PathJoinSubstitution([pkg, 'rviz', 'urdf_config.rviz']),
                              description='Absolute path to rviz config file'),
        DeclareLaunchArgument('model', default_value='robot.urdf.xacro',
                              description='Name of the URDF description to load'),
    ]

    robot_description = ParameterValue(
        # quoted: the workspace path may contain spaces
        Command(["xacro '", PathJoinSubstitution([pkg, 'urdf', 'urdf', LaunchConfiguration('model')]), "'"]),
        value_type=str)

    # The slider GUI publishes on joint_states_gui; lift_joint_states adds the
    # exact linkage angles and republishes everything on joint_states.
    jsp_remap = [('joint_states', 'joint_states_gui')]
    jsp_params = [{'robot_description': robot_description}]

    return LaunchDescription(args + [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             remappings=jsp_remap, parameters=jsp_params, condition=IfCondition(gui)),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             remappings=jsp_remap, parameters=jsp_params, condition=UnlessCondition(gui)),
        Node(package='amr_description', executable='lift_joint_states',
             parameters=[{'input_topic': 'joint_states_gui', 'passthrough': True}]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', LaunchConfiguration('rvizconfig')]),
    ])
