"""Go-to-room navigation: bridge + LiDAR + AMCL on a saved map + Nav2 + web page with commands.

    ros2 launch rover_bridge navigation.launch.py                       # newest map in ~/maps
    ros2 launch rover_bridge navigation.launch.py map:=$HOME/maps/floor_20261209_0436.yaml
    ros2 launch rover_bridge navigation.launch.py sim:=true map:=<fake room map>   # no hardware

Then open http://<jetson-ip>:8080 : "Set position" if the robot is not where mapping started,
"Add here" to name rooms, "Go" to drive there, STOP to cancel.
Rooms are kept next to the map, in <map>.rooms.yaml.
"""
import glob
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def newest_map():
    maps = [m for m in glob.glob(os.path.expanduser("~/maps/*.yaml")) if not m.endswith(".rooms.yaml")]
    return max(maps, key=os.path.getmtime) if maps else ""


def setup(context):
    map_yaml = os.path.expanduser(LaunchConfiguration("map").perform(context)) or newest_map()
    if not map_yaml or not os.path.exists(map_yaml):
        raise RuntimeError(f"map file not found: '{map_yaml}' (save a map first, or give map:=...)")
    rooms = map_yaml[:-len(".yaml")] + ".rooms.yaml"
    share = FindPackageShare("rover_bridge")
    params = PathJoinSubstitution([share, "config", "nav2.yaml"])
    nav2 = FindPackageShare("nav2_bringup")
    print(f"[navigation.launch] map {map_yaml}\n[navigation.launch] rooms {rooms}")
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "bridge.launch.py"])),
            launch_arguments={
                "sim": LaunchConfiguration("sim"),
                "lidar_yaw_deg": LaunchConfiguration("lidar_yaw_deg"),
                "max_pct": LaunchConfiguration("max_pct"),
                # closer than for keyboard driving, so Nav2 can pass doors and reach goals near
                # furniture; Nav2's own costmaps and collision monitor keep the robot off obstacles
                "stop_cm": "25.0", "slow_cm": "50.0", "side_cm": "12.0",
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav2, "launch", "localization_launch.py"])),
            launch_arguments={"map": map_yaml, "params_file": params, "use_sim_time": "false",
                              "autostart": "true"}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav2, "launch", "navigation_launch.py"])),
            launch_arguments={"params_file": params, "use_sim_time": "false", "autostart": "true"}.items()),
        Node(package="rover_bridge", executable="web_monitor", name="web_monitor", output="screen",
             parameters=[{"port": LaunchConfiguration("web_port"), "allow_commands": True,
                          "rooms_file": rooms}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),   # see bridge.launch.py
        DeclareLaunchArgument("map", default_value="", description="map .yaml (default: newest in ~/maps)"),
        DeclareLaunchArgument("sim", default_value="false", description="fake robot, room and LiDAR"),
        DeclareLaunchArgument("lidar_yaw_deg", default_value="180.0"),
        DeclareLaunchArgument("max_pct", default_value="50.0", description="speed limit for the bridge, %"),
        DeclareLaunchArgument("web_port", default_value="8080"),
        OpaqueFunction(function=setup),
    ])
