"""Lap ban do (hoac dinh vi tren ban do da luu) + nen tang + web.

map_name:=<ten>  -> nap ~/maps/<ten>.posegraph, xe tu dinh vi va VAN cap nhat them ban do.
map_name:=''     -> dung ban do tu luu ~/maps/auto (neu chua co thi lap moi).
"""
import os
import tempfile
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def read_pose(path):
    try:
        d = yaml.safe_load(open(path))
        return [float(d['x']), float(d['y']), float(d['yaw'])]
    except Exception:  # noqa: BLE001
        return None


# Lidar 360 do (RPLIDAR S1) do xa hon D430 nhieu: cho slam_toolbox dung xa hon.
LIDAR_SLAM = {'s1': {'max_laser_range': 12.0, 'scan_buffer_maximum_scan_distance': 12.0,
                     'link_scan_maximum_distance': 3.0, 'loop_search_maximum_distance': 5.0}}


def slam_setup(context):
    share = get_package_share_directory('r3_robot')
    lidar = LaunchConfiguration('lidar', default=os.environ.get('R3_LIDAR', '') or 'none') \
        .perform(context).strip().lower()
    slam_share = get_package_share_directory('slam_toolbox')
    name = LaunchConfiguration('map_name').perform(context).strip() or 'auto'
    base = os.path.join(share, 'config', 'slam.yaml')
    path = os.path.expanduser(f'~/maps/{name}')
    online = os.path.join(slam_share, 'launch', 'online_async_launch.py')

    bad = []
    if os.path.exists(path + '.posegraph') and os.path.exists(path + '.data') \
            and os.path.getsize(path + '.data') < 20000:
        # file rong/hong (ban cu tung luu khi ban do con trong) -> slam_toolbox sap khi nap. Cat di.
        tag = time.strftime('%Y%m%d_%H%M%S')
        for ext in ('.posegraph', '.data', '_pose.yaml', '_grid.npz'):
            if os.path.exists(path + ext):
                os.replace(path + ext, f'{path}_hong_{tag}{ext}')
        bad = [LogInfo(msg=f'[r3] Ban do {path} bi rong/hong -> da cat thanh {name}_hong_{tag}.*, lap ban do moi')]
    lock = os.environ.get('R3_MAP_LOCK', '0') == '1'
    cfg = yaml.safe_load(open(base))
    p = cfg['slam_toolbox']['ros__parameters']
    p.update(LIDAR_SLAM.get(lidar, {}))
    if os.path.exists(path + '.posegraph') and os.path.exists(path + '.data'):
        if lock:
            # KHOA BAN DO: chi dinh vi tren ban do da luu, khong ve them -> ban do khong bi nhoe
            p['mode'] = 'localization'
            p['map_file_name'] = path
            pose = read_pose(path + '_pose.yaml')
            p['map_start_at_dock'] = pose is None
            if pose:
                p['map_start_pose'] = pose
            tmp = os.path.join(tempfile.gettempdir(), 'r3_slam_locked.yaml')
            yaml.safe_dump(cfg, open(tmp, 'w'))
            return bad + [
                LogInfo(msg=f'[r3] BAN DO DANG KHOA: chi dinh vi tren {path}.posegraph, khong ve them'),
                Node(package='slam_toolbox', executable='localization_slam_toolbox_node', name='slam_toolbox',
                     output='screen', parameters=[tmp, {'use_sim_time': False}]),
            ]
        # Nap ban do cu, dinh vi, tiep tuc mo rong khi gap vung moi (mapkeeper tu luu lai)
        p['mode'] = 'mapping'
        p['map_file_name'] = path
        pose = read_pose(path + '_pose.yaml')
        if pose:
            # xe tat may o dau thi bat lai o do -> dat xe tai vi tri cuoi cung da luu
            p['map_start_at_dock'] = False
            p['map_start_pose'] = pose
            where = f'vi tri luu cuoi x={pose[0]:.2f} y={pose[1]:.2f} goc={pose[2]:.2f}'
        else:
            p['map_start_at_dock'] = True
            where = 'diem xuat phat luc lap ban do'
        tmp = os.path.join(tempfile.gettempdir(), 'r3_slam_loaded.yaml')
        yaml.safe_dump(cfg, open(tmp, 'w'))
        return [
            LogInfo(msg=f'[r3] Nap ban do {path}.posegraph, xe o {where}'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(online),
                                     launch_arguments={'slam_params_file': tmp, 'use_sim_time': 'false'}.items()),
        ]
    tmp = os.path.join(tempfile.gettempdir(), 'r3_slam_new.yaml')
    yaml.safe_dump(cfg, open(tmp, 'w'))
    return bad + [
        LogInfo(msg=f'[r3] Chua co {path}.posegraph -> lap ban do moi (se tu luu vao ~/maps/auto)'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(online),
                                 launch_arguments={'slam_params_file': tmp, 'use_sim_time': 'false'}.items()),
    ]


def generate_launch_description():
    share = get_package_share_directory('r3_robot')
    inc = lambda p: IncludeLaunchDescription(PythonLaunchDescriptionSource(p))  # noqa: E731
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value=os.environ.get('R3_MAP', '')),
        inc(os.path.join(share, 'launch', 'bringup.launch.py')),
        OpaqueFunction(function=slam_setup),
        Node(package='r3_robot', executable='mapkeeper', name='mapkeeper', output='screen'),
        Node(package='r3_robot', executable='r3_brain', name='r3_brain', output='screen'),
        inc(os.path.join(share, 'launch', 'web.launch.py')),
    ])
