"""The RPLIDAR A1 driver on /dev/ttyUSB0 (frame "laser"; its position is in bridge.launch.py).
Included by mapping.launch.py and navigation.launch.py; not used in simulation."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("sllidar_ros2"), "launch", "sllidar_a1_launch.py"])),
        launch_arguments={"serial_port": "/dev/ttyUSB0", "frame_id": "laser"}.items())])
