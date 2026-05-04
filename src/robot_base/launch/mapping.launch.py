#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    slam_params = os.path.expanduser('~/mapper_params_online_async.yaml')

    # ── 1. Sensors (RPLidar + IMU + static TFs) ───────────────────────────────
    sensor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('odometry'),
                'launch', 'master_robot.launch.py'
            )
        )
    )

    # ── 2. rf2o + base_controller (after sensors ready) ───────────────────────
    rf2o = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('rf2o_laser_odometry'),
                        'launch', 'rf2o_laser_odometry.launch.py'
                    )
                )
            ),
            Node(
                package='robot_base',
                executable='base_controller',
                name='base_controller',
                output='screen',
            ),
        ]
    )

    # ── 3. SLAM Toolbox (after rf2o is publishing odom) ───────────────────────
    slam = TimerAction(
        period=6.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('slam_toolbox'),
                        'launch', 'online_async_launch.py'
                    )
                ),
                launch_arguments={
                    'slam_params_file': slam_params,
                }.items(),
            )
        ]
    )

    return LaunchDescription([
        sensor_launch,
        rf2o,
        slam,
    ])
