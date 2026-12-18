"""Nav2 navigation servers for my_bot (no localization: SLAM provides map -> odom).

Starts only what NavigateToPose needs, instead of nav2_bringup's navigation_launch.py,
which in this Nav2 version also starts route, docking, smoother and waypoint servers.

    planner_server       global path from the robot to the goal (global costmap)
    controller_server    follows that path, publishes cmd_vel_nav (local costmap)
    behavior_server      recovery behaviours, such as spin, back up and wait
    bt_navigator         behaviour tree that ties the above together (NavigateToPose action)
    velocity_smoother    applies velocity and acceleration limits
    collision_monitor    last safety check on the raw scan, publishes the final cmd_vel
    lifecycle_manager    configures and activates all of the above in order
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('my_bot'), 'config', 'nav2_params.yaml')
    params_file = LaunchConfiguration('params_file')

    # Nav2 nodes resolve /tf relative to their namespace; keep the global topics.
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'velocity_smoother',
        'collision_monitor',
        'bt_navigator',
    ]

    def nav2_node(package, executable, remappings=()):
        return Node(
            package=package,
            executable=executable,
            name=executable,
            output='screen',
            parameters=[params_file],
            remappings=tf_remaps + list(remappings))

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Nav2 parameters file'),

        nav2_node('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2_node('nav2_planner', 'planner_server'),
        nav2_node('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2_node('nav2_bt_navigator', 'bt_navigator'),
        nav2_node('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
        nav2_node('nav2_collision_monitor', 'collision_monitor'),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': lifecycle_nodes,
            }]),
    ])
