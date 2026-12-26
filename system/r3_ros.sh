#!/usr/bin/env bash
# Khoi dong ROS 2 cho xe R3 (systemd goi file nay).
# Che do: R3_MODE=nav (lap ban do + tu di, mac dinh) hoac slam (chi lap ban do)
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/r3_ws/install/setup.bash" 2>/dev/null || true
# Dang ky goi bang tay (setup.bash cua colcon khong chay duoc tren may nay)
export AMENT_PREFIX_PATH="$HOME/r3_ws/install/r3_robot:$AMENT_PREFIX_PATH"
# Driver lidar Slamtec (chi co khi da cai, dung khi R3_LIDAR=s1)
if [ -d "$HOME/r3_ws/install/sllidar_ros2" ]; then
  export AMENT_PREFIX_PATH="$HOME/r3_ws/install/sllidar_ros2:$AMENT_PREFIX_PATH"
  export LD_LIBRARY_PATH="$HOME/r3_ws/install/sllidar_ros2/lib:$LD_LIBRARY_PATH"
fi
export PYTHONPATH="$HOME/r3_ws/install/r3_robot/lib/python3.12/site-packages:$PYTHONPATH"
export RCUTILS_COLORIZED_OUTPUT=0

# Don tien trinh cu con sot (tranh 2 driver cung mo UART)
pkill -f r3_driver || true
pkill -f realsense2_camera_node || true
pkill -f sllidar_node || true
pkill -f "http.server 8000" || true
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
sleep 1

mkdir -p "$HOME/maps"
MODE="${R3_MODE:-nav}"
exec ros2 launch r3_robot "${MODE}.launch.py"
