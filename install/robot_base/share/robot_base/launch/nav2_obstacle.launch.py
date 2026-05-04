#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    nav2_params = os.path.expanduser('~/nav2_params.yaml')

    sensor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('odometry'),
                'launch', 'master_robot.launch.py'
            )
        )
    )

    base_controller = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='robot_base',
                executable='base_controller',
                name='base_controller',
                output='screen',
            )
        ]
    )

    nav2 = TimerAction(
        period=5.0,
        actions=[
            Node(package='nav2_controller', executable='controller_server',
                name='controller_server', output='screen', parameters=[nav2_params]),
            Node(package='nav2_smoother', executable='smoother_server',
                name='smoother_server', output='screen', parameters=[nav2_params]),
            Node(package='nav2_planner', executable='planner_server',
                name='planner_server', output='screen', parameters=[nav2_params]),
            Node(package='nav2_behaviors', executable='behavior_server',
                name='behavior_server', output='screen', parameters=[nav2_params]),
            Node(package='nav2_bt_navigator', executable='bt_navigator',
                name='bt_navigator', output='screen', parameters=[nav2_params]),
            Node(package='nav2_waypoint_follower', executable='waypoint_follower',
                name='waypoint_follower', output='screen', parameters=[nav2_params]),
            Node(package='nav2_velocity_smoother', executable='velocity_smoother',
                name='velocity_smoother', output='screen', parameters=[nav2_params]),
            Node(package='nav2_collision_monitor', executable='collision_monitor',
                name='collision_monitor', output='screen', parameters=[nav2_params]),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[{
                    'use_sim_time': False,
                    'autostart': True,
                    'node_names': [
                        'controller_server',
                        'smoother_server',
                        'planner_server',
                        'behavior_server',
                        'bt_navigator',
                        'waypoint_follower',
                        'velocity_smoother',
                        'collision_monitor',
                    ],
                }],
            ),
        ]
    )

    return LaunchDescription([
        sensor_launch,
        base_controller,
        nav2,
    ])