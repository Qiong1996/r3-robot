#!/usr/bin/env bash
# Cai goi r3_robot (ROS 2 Jazzy) tren Pi 5 Ubuntu 24.04.
# Chay: bash ~/r3_nav/install.sh
set -e
source /opt/ros/jazzy/setup.bash

echo "== 1. Cai goi ROS 2 can thiet (mat vai phut) =="
sudo apt update
sudo apt install -y \
  ros-jazzy-realsense2-camera ros-jazzy-depthimage-to-laserscan \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-rosbridge-server ros-jazzy-web-video-server ros-jazzy-cv-bridge \
  ros-jazzy-tf2-ros python3-serial python3-numpy python3-colcon-common-extensions git

echo "== 2. Quyen USB cho RealSense D430 =="
if [ ! -f /etc/udev/rules.d/99-realsense-libusb.rules ]; then
  sudo curl -fsSL -o /etc/udev/rules.d/99-realsense-libusb.rules \
    https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules
  sudo udevadm control --reload-rules && sudo udevadm trigger
fi

echo "== 2b. Lidar RPLIDAR S1: driver Slamtec (sllidar_ros2) + ten co dinh /dev/rplidar =="
mkdir -p ~/r3_ws/src
[ -d ~/r3_ws/src/sllidar_ros2 ] || git clone --depth 1 https://github.com/Slamtec/sllidar_ros2.git ~/r3_ws/src/sllidar_ros2
# Bo USB-UART CP2102 di kem RPLIDAR S1 (10c4:ea60). Neu may con thiet bi CP2102 khac, sua them serial.
echo 'KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0666", SYMLINK+="rplidar"' \
  | sudo tee /etc/udev/rules.d/99-r3-rplidar.rules >/dev/null
sudo udevadm control --reload-rules && sudo udevadm trigger

echo "== 3. Thu vien roslib.js cho trang web =="
mkdir -p ~/r3_nav/r3_robot/web
curl -fsSL -o ~/r3_nav/r3_robot/web/roslib.min.js https://cdn.jsdelivr.net/npm/roslib@1/build/roslib.min.js
# Trang web luu ban do vao /home/<user>/maps
sed -i "s#/home/micoair/maps/#$HOME/maps/#" ~/r3_nav/r3_robot/web/index.html

echo "== 4. Build workspace ~/r3_ws =="
mkdir -p ~/r3_ws/src
ln -sfn ~/r3_nav/r3_robot ~/r3_ws/src/r3_robot
cd ~/r3_ws && colcon build --symlink-install
grep -q "r3_ws/install/setup.bash" ~/.bashrc || {
  echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
  echo "source ~/r3_ws/install/setup.bash" >> ~/.bashrc
}
echo "== XONG. Mo terminal moi (hoac: source ~/.bashrc) roi chay:"
echo "   ros2 launch r3_robot slam.launch.py      # lap ban do + web"
echo "   ros2 launch r3_robot nav.launch.py       # lap ban do + tu di (bam tren web)"
echo "   Co RPLIDAR S1: r3 lidar s1  (hoac them lidar:=s1 vao lenh ros2 launch)"
echo "   Web: http://$(hostname -I | awk '{print $1}'):8000"
