"""Nen tang: driver xe + D430 + /scan (+ lidar RPLIDAR S1 neu bat).

lidar:=none  -> /scan lay tu anh do sau D430 (nhu cu).
lidar:=s1    -> /scan lay tu RPLIDAR S1 (360 do, xa hon); D430 chuyen sang /scan_cam
                de Nav2 van thay vat thap duoi mat quet lidar.
Mac dinh lay tu bien moi truong R3_LIDAR (file system/r3.env).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

DEPTH = '/camera/camera/depth/image_rect_raw'
INFO = '/camera/camera/depth/camera_info'


def env(name, default):
    return os.environ.get(name, '') or default


def scan_nodes(context):
    """Chon nguon /scan theo lidar:=none|s1."""
    lidar = LC('lidar').perform(context).strip().lower() or 'none'
    camera = LC('camera').perform(context).strip().lower() == 'true'
    cam_scan = '/scan_cam' if lidar == 's1' else '/scan'
    out = []
    if camera:
        out.append(Node(
            package='depthimage_to_laserscan', executable='depthimage_to_laserscan_node',
            name='depth_to_scan',
            remappings=[('depth', DEPTH), ('depth_camera_info', INFO), ('scan', cam_scan)],
            parameters=[{'output_frame': 'camera_depth_frame', 'range_min': 0.25,
                         'range_max': 4.0, 'scan_height': 12, 'scan_time': 0.066}]))
    if lidar == 's1':
        out += [
            LogInfo(msg='[r3] Lidar RPLIDAR S1 -> /scan, D430 -> /scan_cam'),
            Node(package='tf2_ros', executable='static_transform_publisher', name='tf_lidar',
                 arguments=['--x', LC('lidar_x'), '--y', LC('lidar_y'), '--z', LC('lidar_z'),
                            '--yaw', LC('lidar_yaw'), '--frame-id', 'base_link', '--child-frame-id', 'laser']),
            # Driver chinh hang Slamtec (sllidar_ros2). S1 noi qua bo USB-UART CP2102, toc do 256000.
            Node(package='sllidar_ros2', executable='sllidar_node', name='sllidar_node', output='screen',
                 respawn=True, respawn_delay=3.0,
                 parameters=[{'channel_type': 'serial', 'serial_port': LC('lidar_port'),
                              'serial_baudrate': 256000, 'frame_id': 'laser',
                              'inverted': False, 'angle_compensate': True}],
                 remappings=[('scan', '/scan')]),
            Node(package='r3_robot', executable='lidar_guard', name='lidar_guard', output='screen',
                 parameters=[{'front_x': float(LC('body_front').perform(context)),
                              'rear_x': float(LC('body_rear').perform(context)),
                              'half_width': float(LC('body_half_width').perform(context))}]),
        ]
    elif lidar != 'none':
        out.append(LogInfo(msg=f'[r3] lidar:={lidar} khong ho tro (chi none | s1) -> bo qua lidar'))
    return out


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('r3_robot'), 'config', 'r3_driver.yaml')
    calib = os.path.expanduser('~/r3_calib.yaml')   # he so hieu chinh (r3 calib) neu co
    drv_params = [cfg] + ([calib] if os.path.exists(calib) else [])
    rs = os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('dry_run', default_value='false'),
        DeclareLaunchArgument('camera', default_value='true'),
        # Vi tri D430 so voi tam xe (m): x = phia truoc, z = do cao so voi san
        DeclareLaunchArgument('cam_x', default_value='0.14'),
        DeclareLaunchArgument('cam_z', default_value='0.055'),
        DeclareLaunchArgument('cam_pitch', default_value='0.0'),
        # Lidar: none | s1. Vi tri tam lidar so voi tam xe (m), goc xoay quanh truc dung (rad).
        DeclareLaunchArgument('lidar', default_value=env('R3_LIDAR', 'none')),
        DeclareLaunchArgument('lidar_port', default_value=env('R3_LIDAR_PORT', '/dev/rplidar')),
        DeclareLaunchArgument('lidar_x', default_value=env('R3_LIDAR_X', '0.0')),
        DeclareLaunchArgument('lidar_y', default_value=env('R3_LIDAR_Y', '0.0')),
        DeclareLaunchArgument('lidar_z', default_value=env('R3_LIDAR_Z', '0.15')),
        DeclareLaunchArgument('lidar_yaw', default_value=env('R3_LIDAR_YAW', '0.0')),
        # Kich thuoc than xe tu tam (m), lidar_guard bo diem tren than xe va do tu mep xe
        DeclareLaunchArgument('body_front', default_value=env('R3_BODY_FRONT', '0.15')),
        DeclareLaunchArgument('body_rear', default_value=env('R3_BODY_REAR', '0.15')),
        DeclareLaunchArgument('body_half_width', default_value=env('R3_BODY_HALF_WIDTH', '0.12')),

        Node(package='r3_robot', executable='r3_driver', name='r3_driver', output='screen',
             parameters=drv_params + [{'dry_run': LC('dry_run')}]),

        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_cam',
             arguments=['--x', LC('cam_x'), '--z', LC('cam_z'), '--pitch', LC('cam_pitch'),
                        '--frame-id', 'base_link', '--child-frame-id', 'camera_link']),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rs), condition=IfCondition(LC('camera')),
            launch_arguments={
                'enable_color': 'false', 'enable_infra1': 'false', 'enable_infra2': 'false',
                'enable_gyro': 'false', 'enable_accel': 'false',
                'depth_module.depth_profile': '424x240x15',
                'pointcloud.enable': 'false', 'publish_tf': 'true',
            }.items()),

        OpaqueFunction(function=scan_nodes),

        Node(package='r3_robot', executable='obstacle', name='obstacle',
             condition=IfCondition(LC('camera')), remappings=[('depth', DEPTH)]),

        Node(package='r3_robot', executable='explorer', name='explorer',
             condition=IfCondition(LC('camera'))),

        Node(package='r3_robot', executable='fence', name='fence'),

        # Tay khien RC ELRS (RadioMaster AX12): con thu CRSF -> UART2 (/dev/ttyAMA2)
        Node(package='r3_robot', executable='rc_crsf', name='rc_crsf', output='screen'),

        Node(package='r3_robot', executable='wander', name='wander',
             condition=IfCondition(LC('camera'))),

        Node(package='r3_robot', executable='depth_viz', name='depth_viz',
             condition=IfCondition(LC('camera')), remappings=[('depth', DEPTH)]),
    ])
