"""Mapless Nav2 (odom frame, LiDAR-only rolling costmaps) for chase.py --nav.

  ros2 launch ~/nav_mapless.launch.py

Needs bringup running (/scan, /odom, TF odom->base_footprint->rplidar_link).
The controller publishes /cmd_vel_nav; velocity_smoother caps it and publishes /cmd_vel_nav_out.
Nav2 never publishes /cmd_vel: chase.py is the only /cmd_vel publisher and forwards
/cmd_vel_nav_out only while it is pursuing (and clamps it to its own speed caps).
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node

PARAMS = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'nav_mapless.yaml')


def generate_launch_description():
    nodes = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother']
    return LaunchDescription([
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[PARAMS], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', output='screen', parameters=[PARAMS]),
        Node(package='nav2_behaviors', executable='behavior_server', output='screen',
             parameters=[PARAMS], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', output='screen', parameters=[PARAMS]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', output='screen',
             parameters=[PARAMS], remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_nav_out')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen', parameters=[{'autostart': True, 'node_names': nodes, 'bond_timeout': 10.0}]),
    ])
