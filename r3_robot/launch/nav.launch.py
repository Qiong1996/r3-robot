"""Tu di + ne vat can: lap ban do dong thoi (slam) + Nav2 + web.

lidar:=s1 -> ban do vat can cua Nav2 dung ca lidar (/scan) lan D430 (/scan_cam).
"""
import copy
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']


def nav_params(base, lidar):
    """Tra duong dan file tham so Nav2. Co lidar: them nguon /scan_cam (D430) vao lop vat can."""
    if lidar != 's1':
        return base
    cfg = yaml.safe_load(open(base))
    for cm in ('local_costmap', 'global_costmap'):
        layer = cfg[cm][cm]['ros__parameters']['obstacle_layer']
        cam = copy.deepcopy(layer['scan'])
        cam['topic'] = '/scan_cam'
        layer['scan_cam'] = cam
        layer['observation_sources'] = 'scan scan_cam'
        layer['scan'].update({'raytrace_max_range': 6.0, 'obstacle_max_range': 5.0})
    tmp = os.path.join(tempfile.gettempdir(), 'r3_nav2_lidar.yaml')
    yaml.safe_dump(cfg, open(tmp, 'w'))
    return tmp


def nav_nodes(context):
    share = get_package_share_directory('r3_robot')
    lidar = LaunchConfiguration('lidar', default=os.environ.get('R3_LIDAR', '') or 'none') \
        .perform(context).strip().lower()
    params = nav_params(os.path.join(share, 'config', 'nav2.yaml'), lidar)
    pkgs = {'controller_server': 'nav2_controller', 'planner_server': 'nav2_planner',
            'behavior_server': 'nav2_behaviors', 'bt_navigator': 'nav2_bt_navigator'}
    bt = os.path.join(share, 'config', 'r3_nav_bt.xml')
    extra = {'bt_navigator': {'default_nav_to_pose_bt_xml': bt}}
    return [Node(package=pkgs[n], executable=n, name=n, output='screen',
                 parameters=[params] + ([extra[n]] if n in extra else []))
            for n in NAV_NODES]


def generate_launch_description():
    share = get_package_share_directory('r3_robot')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'slam.launch.py'))),
        OpaqueFunction(function=nav_nodes),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'autostart': True, 'node_names': NAV_NODES, 'bond_timeout': 10.0}]),
    ])
