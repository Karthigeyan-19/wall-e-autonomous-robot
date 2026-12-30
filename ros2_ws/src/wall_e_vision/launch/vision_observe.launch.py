import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    description_share = get_package_share_directory('wall_e_description')

    nav2_launch = os.path.join(
        description_share,
        'launch',
        'trash_nav2.launch.py'
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch)
        ),
        TimerAction(
            period=8.0,
            actions=[
                Node(
                    package='wall_e_vision',
                    executable='color_vision',
                    name='wall_e_vision_observer',
                    parameters=[{
                        'use_sim_time': True,
                        'min_area_px': 65,
                        'max_update_hz': 3.0
                    }],
                    output='screen'
                )
            ]
        )
    ])
