"""Headless version of co_lrio/launch/run.launch.py (same nodes, no RViz).

Three robots (robot_0..robot_2: static TF world->robot_i/odom, robot_state_publisher
from config/robot.urdf.xacro, co_lrio_lidar_odometry) plus the central
co_lrio_concentrated_mapping server, all with config/co_lrio_params.yaml.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('co_lrio')
    params = os.environ.get('CO_LRIO_PARAMS', os.path.join(share, 'config', 'co_lrio_params.yaml'))
    xacro_path = os.path.join(share, 'config', 'robot.urdf.xacro')
    ld = LaunchDescription()
    for i in range(3):
        ns = 'robot_%d' % i
        ld.add_action(Node(package='tf2_ros', namespace=ns, executable='static_transform_publisher',
                           arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'world', ns + '/odom'],
                           parameters=[params]))
        ld.add_action(Node(package='robot_state_publisher', executable='robot_state_publisher',
                           namespace=ns, name='robot_state_publisher', output='screen',
                           parameters=[{'robot_description': Command(['xacro', ' ', xacro_path])},
                                       {'frame_prefix': ns + '/'}]))
        ld.add_action(Node(package='co_lrio', namespace=ns, executable='co_lrio_lidar_odometry',
                           name='co_lrio_lidar_odometry', parameters=[params],
                           arguments=['--ros-args', '--log-level', 'INFO'], output='screen'))
    ld.add_action(Node(package='co_lrio', namespace='', executable='co_lrio_concentrated_mapping',
                       name='co_lrio_concentrated_mapping', parameters=[params],
                       arguments=['--ros-args', '--log-level', 'INFO'], output='screen'))
    return ld
