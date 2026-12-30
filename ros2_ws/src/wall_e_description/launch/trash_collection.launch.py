# New trash-collection simulation; no URDF/mesh/controller geometry changes.
from launch import LaunchDescription

from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    SetEnvironmentVariable
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch_ros.actions import Node

from launch.substitutions import Command

from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import (
    get_package_share_directory
)

import os


def generate_launch_description():

    # =================================================
    # PACKAGE PATHS
    # =================================================

    wall_e_package = get_package_share_directory(
        'wall_e_description'
    )

    ros_gz_sim_package = get_package_share_directory(
        'ros_gz_sim'
    )


    # =================================================
    # GAZEBO RESOURCE PATH
    # =================================================

    gazebo_resource_root = os.path.dirname(
        wall_e_package
    )

    old_resource_path = os.environ.get(
        'GZ_SIM_RESOURCE_PATH',
        ''
    )

    if old_resource_path:

        gazebo_resource_path = (
            gazebo_resource_root
            + os.pathsep
            + old_resource_path
        )

    else:

        gazebo_resource_path = (
            gazebo_resource_root
        )


    set_gazebo_resource_path = SetEnvironmentVariable(

        name='GZ_SIM_RESOURCE_PATH',

        value=gazebo_resource_path

    )


    # =================================================
    # FILE PATHS
    # =================================================

    xacro_file = os.path.join(

        wall_e_package,

        'urdf',

        'wall_e.urdf.xacro'

    )


    world_file = os.path.join(

        wall_e_package,

        'worlds',

        'trash_collection.sdf'

    )


    # =================================================
    # ROBOT DESCRIPTION
    # =================================================

    robot_description = ParameterValue(

        Command([

            'xacro ',

            xacro_file

        ]),

        value_type=str

    )


    # =================================================
    # START GAZEBO
    # =================================================

    gazebo = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(

                ros_gz_sim_package,

                'launch',

                'gz_sim.launch.py'

            )

        ),

        launch_arguments={

            'gz_args':
                '-r ' + world_file

        }.items()

    )


    # =================================================
    # ROBOT STATE PUBLISHER
    # =================================================

    robot_state_publisher = Node(

        package='robot_state_publisher',

        executable='robot_state_publisher',

        parameters=[

            {

                'robot_description':
                    robot_description,

                'use_sim_time':
                    True

            }

        ],

        output='screen'

    )


    # =================================================
    # SPAWN WALL-E
    # =================================================

    spawn_wall_e = Node(

        package='ros_gz_sim',

        executable='create',

        arguments=[

            '-world',
            'trash_collection',

            '-name',
            'wall_e',

            '-topic',
            '/robot_description',

            '-x',
            '0.0',

            '-y',
            '0.0',

            '-z',
            '0.36'

        ],

        output='screen'

    )


    delayed_spawn = TimerAction(

        period=3.0,

        actions=[

            spawn_wall_e

        ]

    )


    # =================================================
    # SIMULATION CLOCK BRIDGE
    # =================================================

    clock_bridge = Node(

        package='ros_gz_bridge',

        executable='parameter_bridge',

        arguments=[

            '/clock'
            '@rosgraph_msgs/msg/Clock'
            '[gz.msgs.Clock'

        ],

        output='screen'

    )


    # =================================================
    # LiDAR BRIDGE
    # =================================================

    lidar_bridge = Node(

        package='ros_gz_bridge',

        executable='parameter_bridge',

        arguments=[

            '/scan'
            '@sensor_msgs/msg/LaserScan'
            '[gz.msgs.LaserScan'

        ],

        parameters=[

            {
                'override_frame_id':
                    'lidar_link'
            }

        ],

        output='screen'

    )


    # =================================================
    # CAMERA BRIDGE
    # =================================================

    camera_bridge = Node(

        package='ros_gz_bridge',

        executable='parameter_bridge',

        arguments=[

            '/camera/image_raw'
            '@sensor_msgs/msg/Image'
            '[gz.msgs.Image',

            '/camera/camera_info'
            '@sensor_msgs/msg/CameraInfo'
            '[gz.msgs.CameraInfo'

        ],

        output='screen'

    )


    # =================================================
    # IMU BRIDGE
    # =================================================

    imu_bridge = Node(

        package='ros_gz_bridge',

        executable='parameter_bridge',

        arguments=[

            '/imu/data'
            '@sensor_msgs/msg/Imu'
            '[gz.msgs.IMU'

        ],

        parameters=[

            {
                'override_frame_id':
                    'imu_link'
            }

        ],

        output='screen'

    )


    # =================================================
    # CONTROLLERS
    # =================================================

    joint_state_broadcaster_spawner = Node(

        package='controller_manager',

        executable='spawner',

        arguments=[

            'joint_state_broadcaster',

            '--controller-manager',
            '/controller_manager',

            '--controller-manager-timeout',
            '30'

        ],

        output='screen'

    )


    diff_drive_controller_spawner = Node(

        package='controller_manager',

        executable='spawner',

        arguments=[

            'diff_drive_controller',

            '--controller-manager',
            '/controller_manager',

            '--controller-manager-timeout',
            '30'

        ],

        output='screen'

    )


    delayed_controllers = TimerAction(

        period=7.0,

        actions=[

            joint_state_broadcaster_spawner,

            diff_drive_controller_spawner

        ]

    )


    # =================================================
    # START EVERYTHING
    # =================================================

    return LaunchDescription([

        set_gazebo_resource_path,

        gazebo,

        robot_state_publisher,

        clock_bridge,

        lidar_bridge,

        camera_bridge,

        imu_bridge,

        delayed_spawn,

        delayed_controllers,

        # Existing safety node: all autonomous velocity commands pass through it.
        Node(
            package='wall_e_teleop',
            executable='obstacle_stop',
            parameters=[{'use_sim_time': True}],
            output='screen'
        ),

        # Read-only camera color observation (not an AI detector).
        Node(
            package='wall_e_trash',
            executable='camera_color_detector',
            parameters=[{'use_sim_time': True}],
            output='screen'
        ),

        # Starts only when /diff_drive_controller/odom and /scan are live.
        Node(
            package='wall_e_trash',
            executable='trash_mission',
            parameters=[{'use_sim_time': True}],
            output='screen'
        ),

    ])
