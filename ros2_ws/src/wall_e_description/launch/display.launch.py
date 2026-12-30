from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():

    package_path = get_package_share_directory(
        'wall_e_description'
    )

    xacro_file = os.path.join(
        package_path,
        'urdf',
        'wall_e.urdf.xacro'
    )

    robot_description = ParameterValue(
        Command([
            'xacro ',
            xacro_file
        ]),
        value_type=str
    )


    return LaunchDescription([

        # Supplies positions for movable joints
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher'
        ),


        # Publishes Wall-E's TF tree
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[
                {
                    'robot_description':
                    robot_description
                }
            ]
        ),


        # Temporary world -> base_link transform
        # Used only for RViz visualization
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '0',
                '--y', '0',
                '--z', '0',
                '--yaw', '0',
                '--pitch', '0',
                '--roll', '0',
                '--frame-id', 'world',
                '--child-frame-id', 'base_link'
            ]
        ),


        # Start RViz
        Node(
            package='rviz2',
            executable='rviz2'
        )

    ])
