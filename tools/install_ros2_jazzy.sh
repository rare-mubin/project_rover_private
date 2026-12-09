#!/usr/bin/env bash
# Install ROS 2 Jazzy (the ROS version for Ubuntu 24.04) and the packages the rover needs,
# then build the RPLIDAR driver (sllidar_ros2) in ~/ros2_ws.
# Run on the Jetson:   bash tools/install_ros2_jazzy.sh      (asks for your sudo password)
# Takes about 10-20 minutes. Safe to run again if it stops halfway.
set -euo pipefail

. /etc/os-release
if [ "$VERSION_CODENAME" != "noble" ]; then
  echo "This script is for Ubuntu 24.04 (noble); this system is $VERSION_CODENAME." >&2
  exit 1
fi

echo "== 1/4 ROS 2 apt repository"
sudo apt update
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update

echo "== 2/4 ROS 2 Jazzy packages"
sudo apt install -y \
  ros-jazzy-ros-base ros-dev-tools \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-robot-localization ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-foxglove-bridge ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-tf2-tools python3-serial

echo "== 3/4 rosdep"
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi
rosdep update

echo "== 4/4 RPLIDAR driver in ~/ros2_ws"
mkdir -p ~/ros2_ws/src
if [ ! -d ~/ros2_ws/src/sllidar_ros2 ]; then
  git clone https://github.com/Slamtec/sllidar_ros2.git ~/ros2_ws/src/sllidar_ros2
fi
set +u                       # ROS setup scripts use unset variables
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws && colcon build --symlink-install
set -u

grep -qxF "source /opt/ros/jazzy/setup.bash" ~/.bashrc || echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
grep -qxF "source ~/ros2_ws/install/setup.bash" ~/.bashrc || echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc

echo
echo "Done. Open a new terminal, then test the LiDAR:"
echo "  ros2 launch sllidar_ros2 sllidar_a1_launch.py serial_port:=/dev/ttyUSB0"
echo "  ros2 topic hz /scan      (in a second terminal; expect about 7-10 Hz)"
