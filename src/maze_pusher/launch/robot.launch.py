"""Everything the mission needs on the real TurtleBot, except the mission itself.

Start the robot as in Lab 4 first. Then:
    ros2 launch maze_pusher robot.launch.py robot:=apple
    ros2 run maze_pusher mission --ros-args -p layout:=L2     # in a second terminal

This starts the camera transform (numbers from settings.py), the staff tag
detector, and AMCL with the saved maze map (Nav2's localization launch, no
Nav2 driving). Cartographer must NOT be running: both publish map -> odom.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from maze_pusher import settings
from maze_pusher.launch_parts import camera_transform_node


def turtlebot_params():
    """The TurtleBot3 Burger Nav2 parameter file (it moved between versions)."""
    share = get_package_share_directory("turtlebot3_navigation2")
    for path in ("param/humble/burger.yaml", "param/burger.yaml"):
        if os.path.exists(os.path.join(share, path)):
            return os.path.join(share, path)
    return os.path.join(share, "param/burger.yaml")


def generate_launch_description():
    robot = LaunchConfiguration("robot")
    default_map = os.path.join(get_package_share_directory("maze_pusher"), "maps", "maze.yaml")
    aruco_params = os.path.join(get_package_share_directory("ros2_aruco"), "config", "aruco_parameters.yaml")
    localization = os.path.join(get_package_share_directory("nav2_bringup"), "launch", "localization_launch.py")

    return LaunchDescription([
        DeclareLaunchArgument("robot", description="your TurtleBot's name, e.g. apple (camera topics live under it)"),
        DeclareLaunchArgument("map", default_value=default_map, description="the maze map from Session 1"),
        DeclareLaunchArgument("params_file", default_value=turtlebot_params(), description="AMCL settings"),
        DeclareLaunchArgument("localization", default_value="true", description="start map server + AMCL"),
        camera_transform_node(),
        Node(package="ros2_aruco", executable="aruco_node", name="aruco_node", output="screen",
             parameters=[aruco_params, {
                 "image_topic": ["/", robot, "/image_raw"],
                 "camera_info_topic": ["/", robot, "/camera_info"],
                 "marker_size": settings.MARKER_SIZE,
                 "camera_frame": "camera",
             }]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(localization),
            launch_arguments={"map": LaunchConfiguration("map"),
                              "params_file": LaunchConfiguration("params_file"),
                              "use_sim_time": "false", "autostart": "true"}.items(),
            condition=IfCondition(LaunchConfiguration("localization"))),
    ])
