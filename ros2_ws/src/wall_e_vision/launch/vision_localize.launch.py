"""V6 passive map estimates, while keeping the successful V4 mission in charge.

Includes V5 observer launch, which already starts V4 simulation exactly once.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('wall_e_vision')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'vision_observe.launch.py'))),
        TimerAction(period=9.0, actions=[Node(
            package='wall_e_vision', executable='map_localizer',
            name='wall_e_vision_map_localizer',
            parameters=[{'use_sim_time': True, 'camera_optical_frame': 'camera_optical_frame',
                         'ground_z': 0.0, 'max_range_m': 5.5,
                         'max_x_abs': 4.1, 'max_y_abs': 3.1}],
            output='screen')]),
    ])
