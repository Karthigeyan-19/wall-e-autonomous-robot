"""V8 independent launch; uses V7's fixed-target-free Nav2 base.

NEVER starts the previous fixed-coordinate or V7 visitor mission at the same time.
Robot URDF, Gazebo world and V4 navigation parameters remain unchanged.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav2_base = os.path.join(
        get_package_share_directory('wall_e_description'), 'launch',
        'trash_nav2_v7_base.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('enable_motion', default_value='false',
                              description='Explicit permission for V8 autonomous navigation'),
        DeclareLaunchArgument('enable_collection', default_value='false',
                              description='Explicit permission to remove Gazebo models'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(nav2_base)),
        TimerAction(period=8.0, actions=[Node(
            package='wall_e_vision', executable='color_vision',
            name='wall_e_vision_observer',
            parameters=[{'use_sim_time': True, 'min_area_px': 65,
                         'max_update_hz': 3.0}], output='screen')]),
        TimerAction(period=10.0, actions=[Node(
            package='wall_e_vision', executable='map_localizer',
            name='wall_e_vision_map_localizer',
            parameters=[{'use_sim_time': True, 'camera_optical_frame': 'camera_optical_frame',
                         'ground_z': 0.0, 'max_range_m': 5.5,
                         'max_x_abs': 4.1, 'max_y_abs': 3.1}], output='screen')]),
        TimerAction(period=18.0, actions=[Node(
            package='wall_e_v8', executable='vision_collect',
            name='wall_e_v8_vision_collect',
            parameters=[{'use_sim_time': True,
                         'enable_motion': LaunchConfiguration('enable_motion'),
                         'enable_collection': LaunchConfiguration('enable_collection')}],
            output='screen')]),
    ])
