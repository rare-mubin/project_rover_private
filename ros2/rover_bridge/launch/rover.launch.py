"""The whole rover with one command: bridge + sensor frames + LCD face + web control panel.

    ros2 launch rover_bridge rover.launch.py              # then open http://<jetson>:8080
    ros2 launch rover_bridge rover.launch.py sim:=true    # no hardware: fake robot, room, camera

The control panel then starts the modes itself (mapping / navigation / idle) and the camera.
At start it opens navigation on the last used map, or stays idle (and offers mapping) when
there is no map yet; start:=idle|mapping|navigation overrides that.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = LaunchConfiguration("sim")
    return LaunchDescription([
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),   # see bridge.launch.py
        DeclareLaunchArgument("sim", default_value="false", description="fake robot, room and camera"),
        DeclareLaunchArgument("port", default_value="8080", description="web control panel port"),
        DeclareLaunchArgument("start", default_value="auto",
                              description="auto (last map, else idle) | idle | mapping | navigation"),
        DeclareLaunchArgument("face", default_value="true", description="robot face on the LCD"),
        DeclareLaunchArgument("map_dir", default_value="~/maps", description="saved maps (tests use another)"),
        DeclareLaunchArgument("log_dir", default_value="~/rover_logs", description="CSV and process logs"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("rover_bridge"), "launch", "bridge.launch.py"])),
            launch_arguments={"sim": sim, "lidar": "false"}.items()),     # the modes start the LiDAR
        Node(package="rover_bridge", executable="web_monitor", name="web_monitor", output="screen",
             parameters=[{"sim": sim, "port": LaunchConfiguration("port"),
                          "start": LaunchConfiguration("start"),
                          "map_dir": LaunchConfiguration("map_dir"), "log_dir": LaunchConfiguration("log_dir")}],
             sigterm_timeout="15"),       # time to stop the mode and the camera it started
        Node(package="rover_bridge", executable="face", name="face", output="screen",
             parameters=[{"sim": sim}], condition=IfCondition(LaunchConfiguration("face"))),
    ])
