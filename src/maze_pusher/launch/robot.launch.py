"""Everything the mission needs on the real TurtleBot, except the mission itself.

Start the robot as in Lab 4 first. Put it on the (2,0) cross facing east. Then:
    ros2 launch maze_pusher robot.launch.py robot:=apple
    ros2 run maze_pusher mission --ros-args -p layout:=L1     # in a second terminal

Check `ros2 topic list` first. If the camera is on /apple/image_raw, pass
robot:=apple as above. If it is just /image_raw, leave robot:= out. (Lab 4:
some robots put their camera topics under their name, some don't.)

This starts the camera transform (numbers from settings.py), the staff tag
detector, and localization, picked with localization:=
    amcl          (default) AMCL on the map saved in Session 1 (Nav2's
                  localization launch, no Nav2 driving). It matches the LiDAR
                  against the map, which corrects the wheel odometry's drift.
    slam          slam_toolbox, the SLAM that Nav2 uses, builds the map while
                  the robot drives instead.
    cartographer  Lab 4's Cartographer (slam_launch.py) does the same.
    false         none, for checking the camera.
With either SLAM, run the mission with the same -p localization:=..., and
restart this launch before every run: the map starts where the robot stands.
Only one of them may run at a time: they all publish map -> odom.

AMCL uses our settings in config/amcl.yaml; params_file:=stock uses
TurtleBot3's own instead. map:= picks AMCL's map: maze (the default, the 12/5
scan), maze_drawn (drawn from maze.py; only if every panel sits on its tape
line), or the full path to another map's .yaml.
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
    """The TurtleBot3 Burger Nav2 parameter file (it moved between versions)."""
    share = get_package_share_directory("turtlebot3_navigation2")
    for path in ("param/humble/burger.yaml", "param/burger.yaml"):
        if os.path.exists(os.path.join(share, path)):
            return os.path.join(share, path)
    return os.path.join(share, "param/burger.yaml")


def tag_detector(context):
    """The staff tag detector, reading /<robot>/image_raw, or /image_raw if no robot name is given."""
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
    """AMCL on the saved map, SLAM while driving, or nothing (see the top of this file)."""
    mode = LaunchConfiguration("localization").perform(context)
    if mode == "slam":
        # slam_toolbox's own settings file, as its online_sync launch uses, with
        # a scan added every SLAM_TRAVEL of driving instead of every 50 cm.
        defaults = os.path.join(get_package_share_directory("slam_toolbox"), "config", "mapper_params_online_sync.yaml")
        return [Node(package="slam_toolbox", executable="sync_slam_toolbox_node", name="slam_toolbox", output="screen",
                     parameters=[defaults, {
                         "use_sim_time": False,
                         "minimum_travel_distance": settings.SLAM_TRAVEL,
                         "map_update_interval": 1.0,  # redraw /map in RViz every second
                     }])]
    if mode == "cartographer":
        lab4 = os.path.join(get_package_share_directory("turtlebot_controller"), "launch", "slam_launch.py")
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(lab4), launch_arguments={"rviz": "false"}.items())]
    if mode in ("amcl", "true"):  # "true" was this argument's old default
        nav2 = os.path.join(get_package_share_directory("nav2_bringup"), "launch", "localization_launch.py")
        params = LaunchConfiguration("params_file").perform(context)
        if params == "stock":
            params = turtlebot_params()
        map_yaml = LaunchConfiguration("map").perform(context)
        if "/" not in map_yaml:  # just a name, like maze_drawn: a map in our maps/ folder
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
