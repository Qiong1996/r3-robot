"""Web: rosbridge (9090) + web_video_server (8080) + trang web tinh (8000)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    web = os.path.join(get_package_share_directory('r3_robot'), 'web')
    return LaunchDescription([
        Node(package='rosbridge_server', executable='rosbridge_websocket', name='rosbridge',
             parameters=[{'port': 9090}]),
        Node(package='web_video_server', executable='web_video_server', name='web_video',
             parameters=[{'port': 8081}]),
        ExecuteProcess(cmd=['python3', '-m', 'http.server', '8000', '--directory', web],
                       output='log'),
    ])
