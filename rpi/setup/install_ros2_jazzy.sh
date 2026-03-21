#!/bin/bash

set -e

echo "=== Updating system ==="
sudo apt update && sudo apt upgrade -y

echo "=== Installing basic tools ==="
sudo apt install -y curl gnupg lsb-release git build-essential python3-colcon-common-extensions python3-rosdep python3-vcstool

echo "=== Setting up ROS 2 Jazzy repo ==="
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | \
sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update

echo "=== Installing ROS 2 Jazzy Desktop ==="
sudo apt install -y ros-jazzy-desktop

echo "=== Initializing rosdep ==="
sudo rosdep init || true
rosdep update

echo "=== Sourcing ROS automatically ==="
if ! grep -q "ros/jazzy/setup.bash" ~/.bashrc; then
    echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
fi

source /opt/ros/jazzy/setup.bash

echo "=== Installing SLAM + Nav2 ==="
sudo apt install -y ros-jazzy-slam-toolbox ros-jazzy-nav2-bringup

echo "=== Creating workspace ==="
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws

echo "=== Cloning RPLidar driver ==="
cd src
if [ ! -d "rplidar_ros" ]; then
    git clone https://github.com/Slamtec/rplidar_ros.git
fi

cd ~/ros2_ws

echo "=== Installing dependencies ==="
rosdep install --from-paths src --ignore-src -r -y

echo "=== Building workspace ==="
colcon build

echo "=== Sourcing workspace ==="
if ! grep -q "ros2_ws/install/setup.bash" ~/.bashrc; then
    echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
fi

source install/setup.bash

echo "=== Setting USB permissions (temporary) ==="
sudo usermod -a -G dialout $USER

echo ""
echo "========================================"
echo " INSTALL COMPLETE "
echo "========================================"
echo ""
echo "👉 Reboot is recommended:"
echo "   sudo reboot"
echo ""
echo "👉 After reboot, test with:"
echo "   ros2 launch rplidar_ros rplidar.launch.py"
echo ""
