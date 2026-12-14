"""Mapping mode: LiDAR + slam_toolbox. Started by the control panel (rover.launch.py), which
also runs the bridge; save the map with the page's "Save map" button."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("rover_bridge")
    return LaunchDescription([
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),   # see bridge.launch.py
        DeclareLaunchArgument("sim", default_value="false", description="the bridge fakes the LiDAR"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "lidar.launch.py"])),
            condition=UnlessCondition(LaunchConfiguration("sim"))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("slam_toolbox"), "launch", "online_async_launch.py"])),
            launch_arguments={"slam_params_file": PathJoinSubstitution([share, "config", "slam.yaml"]),
                              "use_sim_time": "false"}.items()),
    ])
