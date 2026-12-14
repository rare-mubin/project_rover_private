"""The rover bridge, the sensor positions (static TF) and optionally the LiDAR driver.
rover.launch.py includes this (without the LiDAR). Alone it is for tests and troubleshooting:

    ros2 launch rover_bridge bridge.launch.py                 # real robot
    ros2 launch rover_bridge bridge.launch.py sim:=true       # fake boards, no LiDAR
    ros2 launch rover_bridge bridge.launch.py lidar:=false    # without the LiDAR

Sensor positions: LiDAR measured at the robot centre; robot outline 26.5 x 22 cm, so the
ultrasonics are placed at the bumpers (their heights are guesses). The LiDAR's mounting
angle is the launch argument lidar_yaw_deg (which robot direction its 0 deg points to).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# frame: (x, y, z, yaw) in m / rad from base_link (robot centre at floor level)
SENSOR_FRAMES = {
    "imu_link": (0.0, 0.045, 0.05, 0.0),      # measured: 4.5 cm left of centre (height a guess)
    "us_front": (0.1325, 0.0, 0.07, 0.0),     # bumpers of the 26.5 x 22 cm outline
    "us_right": (0.0, -0.11, 0.07, -1.5708),
    "us_back": (-0.1325, 0.0, 0.07, 3.1416),
    "us_left": (0.0, 0.11, 0.07, 1.5708),
}
LIDAR_XYZ = (0.0, 0.0, 0.18)                  # measured: centre; scan plane ~18 cm
# LiDAR angle: its own 0 deg marking points to the robot's front (90 deg = right), and
# sllidar_ros2 publishes ROS angle = 180 deg - LiDAR angle, so the laser frame's x axis
# points backwards: lidar_yaw_deg = 180.


def static_tf(child, x, y, z, yaw):
    return Node(
        package="tf2_ros", executable="static_transform_publisher", name=f"tf_{child}",
        arguments=["--x", str(x), "--y", str(y), "--z", str(z),
                   "--yaw", yaw if not isinstance(yaw, (int, float)) else str(yaw),
                   "--frame-id", "base_link", "--child-frame-id", child],
        output="log")


def generate_launch_description():
    sim = LaunchConfiguration("sim")
    lidar = LaunchConfiguration("lidar")
    return LaunchDescription([
        # Fast DDS shared memory hung new nodes after ROS programs were killed or paused
        # (9 Dec): talk over UDP only. Other ROS programs still reach these nodes.
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),
        DeclareLaunchArgument("sim", default_value="false", description="fake boards, no hardware"),
        DeclareLaunchArgument("lidar", default_value="true", description="start the RPLIDAR driver"),
        DeclareLaunchArgument("use_sensors", default_value="true",
                              description="ultrasonic obstacle stop (only turn off for tests)"),
        DeclareLaunchArgument("max_pct", default_value="60.0", description="speed limit, % of top speed"),
        DeclareLaunchArgument("stop_cm", default_value="40.0", description="ultrasonic stop distance"),
        DeclareLaunchArgument("slow_cm", default_value="80.0", description="ultrasonic slow-down distance"),
        DeclareLaunchArgument("side_cm", default_value="25.0", description="side clearance for forward/back"),
        DeclareLaunchArgument("lidar_yaw_deg", default_value="180.0",
                              description="robot direction (deg, CCW from the front) that the LiDAR's 0 deg points to"),
        DeclareLaunchArgument("use_imu_yaw", default_value="true",
                              description="heading from the BNO055 (false = from the wheels, e.g. on a stand)"),
        Node(
            package="rover_bridge", executable="bridge", name="rover_bridge", output="screen",
            parameters=[{
                "sim": sim,
                "use_sensors": LaunchConfiguration("use_sensors"),
                "max_pct": LaunchConfiguration("max_pct"),
                "use_imu_yaw": LaunchConfiguration("use_imu_yaw"),
                "stop_cm": LaunchConfiguration("stop_cm"),
                "slow_cm": LaunchConfiguration("slow_cm"),
                "side_cm": LaunchConfiguration("side_cm"),
            }]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("rover_bridge"), "launch", "lidar.launch.py"])),
            condition=IfCondition(PythonExpression(["'", lidar, "' == 'true' and '", sim, "' != 'true'"]))),
        *[static_tf(name, *pose) for name, pose in SENSOR_FRAMES.items()],
        static_tf("laser", *LIDAR_XYZ, PythonExpression(
            ["str(float('", LaunchConfiguration("lidar_yaw_deg"), "') * 3.141592653589793 / 180.0)"])),
    ])
