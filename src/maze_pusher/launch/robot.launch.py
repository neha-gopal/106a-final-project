"""Robot-side launch: camera TF, the ros2_aruco node, and localization.

Bring up the robot as in Lab 4, put it on the (2,0) cross facing east, then
    ros2 launch maze_pusher robot.launch.py robot:=apple
    ros2 run maze_pusher mission --ros-args -p layout:=L1

Only pass robot:= if the camera publishes on /<name>/image_raw.
localization:= amcl (default, Nav2 localization only), slam, cartographer, or false.
With slam or cartographer, give the mission the same value and restart this launch
before each run, since the map starts wherever the robot is.
map:= maze (12/5 scan) or maze_drawn (made from maze.py, only good if the panels are
right on the tape lines).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from maze_pusher import settings
from maze_pusher.launch_parts import camera_transform_node


def turtlebot_params():
    """Path to TurtleBot3's burger.yaml (location differs between versions)."""
    share = get_package_share_directory("turtlebot3_navigation2")
    for path in ("param/humble/burger.yaml", "param/burger.yaml"):
        if os.path.exists(os.path.join(share, path)):
            return os.path.join(share, path)
    return os.path.join(share, "param/burger.yaml")


def tag_detector(context):
    """ros2_aruco on /<robot>/image_raw, or /image_raw if robot is empty."""
    robot = LaunchConfiguration("robot").perform(context)
    prefix = f"/{robot}" if robot else ""
    aruco_params = os.path.join(get_package_share_directory("ros2_aruco"), "config", "aruco_parameters.yaml")
    return [Node(package="ros2_aruco", executable="aruco_node", name="aruco_node", output="screen",
                 parameters=[aruco_params, {
                     "image_topic": f"{prefix}/image_raw",
                     "camera_info_topic": f"{prefix}/camera_info",
                     "marker_size": settings.MARKER_SIZE,
                     "camera_frame": "camera",
                 }])]


def localization(context):
    mode = LaunchConfiguration("localization").perform(context)
    if mode == "slam":
        # slam_toolbox's online_sync defaults, but add a scan every SLAM_TRAVEL instead of 0.5 m
        defaults = os.path.join(get_package_share_directory("slam_toolbox"), "config", "mapper_params_online_sync.yaml")
        return [Node(package="slam_toolbox", executable="sync_slam_toolbox_node", name="slam_toolbox", output="screen",
                     parameters=[defaults, {
                         "use_sim_time": False,
                         "minimum_travel_distance": settings.SLAM_TRAVEL,
                         "map_update_interval": 1.0,  # redraw /map in RViz every 1 s
                     }])]
    if mode == "cartographer":
        lab4 = os.path.join(get_package_share_directory("turtlebot_controller"), "launch", "slam_launch.py")
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(lab4), launch_arguments={"rviz": "false"}.items())]
    if mode in ("amcl", "true"):  # older commands used localization:=true
        nav2 = os.path.join(get_package_share_directory("nav2_bringup"), "launch", "localization_launch.py")
        params = LaunchConfiguration("params_file").perform(context)
        if params == "stock":
            params = turtlebot_params()
        map_yaml = LaunchConfiguration("map").perform(context)
        if "/" not in map_yaml:  # bare name, look in our maps/ folder
            map_yaml = os.path.join(get_package_share_directory("maze_pusher"), "maps",
                                    map_yaml.removesuffix(".yaml") + ".yaml")
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2),
            launch_arguments={"map": map_yaml, "params_file": params,
                              "use_sim_time": "false", "autostart": "true"}.items())]
    if mode == "false":
        return []
    raise ValueError(f"localization:={mode}? Use amcl, slam, cartographer, or false")


def generate_launch_description():
    our_amcl = os.path.join(get_package_share_directory("maze_pusher"), "config", "amcl.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="",
                              description="your TurtleBot's name if its camera is on /<name>/image_raw; leave out for /image_raw"),
        DeclareLaunchArgument("localization", default_value="amcl", description="amcl, slam, cartographer, or false"),
        DeclareLaunchArgument("map", default_value="maze",
                              description="AMCL's map: maze (the 12/5 scan), maze_drawn, or a full path"),
        DeclareLaunchArgument("params_file", default_value=our_amcl,
                              description="AMCL settings: ours by default, stock for TurtleBot3's"),
        camera_transform_node(),
        OpaqueFunction(function=tag_detector),
        OpaqueFunction(function=localization),
    ])
