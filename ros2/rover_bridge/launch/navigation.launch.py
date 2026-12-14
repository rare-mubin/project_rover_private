"""Navigation mode: LiDAR + AMCL on a saved map + Nav2. Started by the control panel
(rover.launch.py) with map:=<file>.yaml; the panel also runs the bridge and sends the goals."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share, nav2 = FindPackageShare("rover_bridge"), FindPackageShare("nav2_bringup")
    params = PathJoinSubstitution([share, "config", "nav2.yaml"])
    return LaunchDescription([
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),   # see bridge.launch.py
        DeclareLaunchArgument("map", description="saved map .yaml"),
        DeclareLaunchArgument("sim", default_value="false", description="the bridge fakes the LiDAR"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "lidar.launch.py"])),
            condition=UnlessCondition(LaunchConfiguration("sim"))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav2, "launch", "localization_launch.py"])),
            launch_arguments={"map": LaunchConfiguration("map"), "params_file": params,
                              "use_sim_time": "false", "autostart": "true"}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav2, "launch", "navigation_launch.py"])),
            launch_arguments={"params_file": params, "use_sim_time": "false", "autostart": "true"}.items()),
    ])
