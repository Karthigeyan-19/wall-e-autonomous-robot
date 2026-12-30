"""V9 separate from all proven V4/V8 launches; no fixed-target mission."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    base = os.path.join(get_package_share_directory('wall_e_description'),
                        'launch', 'trash_nav2_v9_base.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('enable_sorting', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(base)),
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
        TimerAction(period=20.0, actions=[Node(
            package='wall_e_v9', executable='vision_sort',
            name='wall_e_v9_vision_sort',
            parameters=[{'use_sim_time': True,
                         'enable_motion': LaunchConfiguration('enable_motion'),
                         'enable_sorting': LaunchConfiguration('enable_sorting')}],
            output='screen')]),
    ])
