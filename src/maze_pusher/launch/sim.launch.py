"""Simulated robot (sim_node + camera TF) so the mission can run without a TurtleBot.

    ros2 launch maze_pusher sim.launch.py layout:=L1
    ros2 run maze_pusher mission --ros-args -p layout:=L1

Or add mission:=true to start the mission from here. sim_node publishes
map -> odom itself, so any localization setting works.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from maze_pusher.launch_parts import camera_transform_node


def generate_launch_description():
    layout = LaunchConfiguration("layout")
    return LaunchDescription([
        DeclareLaunchArgument("layout", default_value="L1", description="L1, L3, L4, L5, or empty"),
        DeclareLaunchArgument("seed", default_value="0", description="change for different noise"),
        DeclareLaunchArgument("mission", default_value="false", description="also start the mission node"),
        DeclareLaunchArgument("clock_offset", default_value="0.0", description="seconds the robot's clock is off from ours"),
        DeclareLaunchArgument("localization", default_value="amcl", description="the mission's localization: amcl, slam, or cartographer"),
        Node(package="maze_pusher", executable="sim", output="screen",
             parameters=[{"layout": layout,
                          "seed": ParameterValue(LaunchConfiguration("seed"), value_type=int),
                          "clock_offset": ParameterValue(LaunchConfiguration("clock_offset"), value_type=float)}]),
        camera_transform_node(),
        Node(package="maze_pusher", executable="mission", output="screen",
             parameters=[{"layout": layout, "localization": LaunchConfiguration("localization")}],
             condition=IfCondition(LaunchConfiguration("mission"))),
    ])
