"""New V7-only launch; does NOT start fixed-world-coordinate collection mission.

Default preview-only. To let vision control Nav2, pass enable_motion:=true.
The original trash_nav2.launch.py and V4/V6 launches remain unchanged.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    base = os.path.join(get_package_share_directory('wall_e_description'), 'launch',
                        'trash_nav2_v7_base.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('enable_motion', default_value='false',
                              description='Explicitly permit camera-derived Nav2 goals'),
        DeclareLaunchArgument('enable_search', default_value='false',
                              description='Allow bounded Nav2 Spin camera scanning only when motion is enabled'),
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
        TimerAction(period=18.0, actions=[Node(
            package='wall_e_v7', executable='vision_nav',
            name='wall_e_v7_vision_nav',
            parameters=[{'use_sim_time': True,
                         'enable_motion': LaunchConfiguration('enable_motion'),
                         'enable_search': LaunchConfiguration('enable_search')}],
            output='screen')]),
    ])
