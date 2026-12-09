"""Build a map: bridge + LiDAR + slam_toolbox + web monitor (view on the laptop).

    ros2 launch rover_bridge mapping.launch.py sim:=true    # fake robot and room, no hardware

    ros2 launch rover_bridge mapping.launch.py
    # drive slowly with `ros2 run rover_bridge teleop`, watch the map in a browser
    # at http://<jetson-ip>:8080 (or Foxglove with foxglove:=true), then save it:
    ros2 run nav2_map_server map_saver_cli -f ~/maps/floor
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    share = FindPackageShare("rover_bridge")
    return LaunchDescription([
        # Fast DDS shared memory hung new nodes after ROS programs were killed or paused
        # (9 Dec): talk over UDP only. Other ROS programs still reach these nodes.
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),
        DeclareLaunchArgument("lidar_yaw_deg", default_value="180.0"),  # see bridge.launch.py
        DeclareLaunchArgument("max_pct", default_value="40.0", description="keep mapping slow"),
        DeclareLaunchArgument("foxglove", default_value="false", description="Foxglove bridge on port 8765"),
        DeclareLaunchArgument("web", default_value="true", description="web monitor on port 8080"),
        DeclareLaunchArgument("web_port", default_value="8080"),
        DeclareLaunchArgument("sim", default_value="false", description="fake robot, room and LiDAR"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "bridge.launch.py"])),
            launch_arguments={"lidar_yaw_deg": LaunchConfiguration("lidar_yaw_deg"),
                              "sim": LaunchConfiguration("sim"),
                              "max_pct": LaunchConfiguration("max_pct")}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("slam_toolbox"), "launch", "online_async_launch.py"])),
            launch_arguments={"slam_params_file": PathJoinSubstitution([share, "config", "slam.yaml"]),
                              "use_sim_time": "false"}.items()),
        Node(package="rover_bridge", executable="web_monitor", name="web_monitor", output="screen",
             parameters=[{"port": LaunchConfiguration("web_port")}],
             condition=IfCondition(LaunchConfiguration("web"))),
        Node(package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge",
             parameters=[{"port": 8765}], output="log",
             condition=IfCondition(LaunchConfiguration("foxglove"))),
    ])
