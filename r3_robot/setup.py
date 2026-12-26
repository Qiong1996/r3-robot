from glob import glob
from setuptools import setup

package_name = 'r3_robot'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'r3_driver = r3_robot.driver:main',
        'depth_viz = r3_robot.depth_viz:main',
        'wander = r3_robot.wander:main',
        'obstacle = r3_robot.obstacle:main',
        'explorer = r3_robot.explorer:main',
        'r3_calib = r3_robot.calib:main',
        'fence = r3_robot.fence:main',
        'mapkeeper = r3_robot.mapkeeper:main',
        'r3_brain = r3_robot.brain:main',
        'rc_crsf = r3_robot.rc_crsf:main',
        'lidar_guard = r3_robot.lidar_guard:main',
    ]},
)
