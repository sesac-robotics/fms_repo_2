"""Saved farm map + AMCL + Nav2, for photo mode (./run.sh photo: FOLLOW, PURSUE and SEARCH all move with Nav2).

  ros2 launch ~/nav_map.launch.py                       (map: mate2_aligned_swapped.yaml in this folder)
  ros2 launch ~/nav_map.launch.py map:=/path/to/other.yaml

Needs bringup running (/scan, /odom, TF odom->base_footprint->rplidar_link).
After start, give the initial pose once in rviz (2D Pose Estimate, Fixed Frame map).
Nav2 never publishes /cmd_vel: velocity_smoother -> /cmd_vel_nav_out, which main.py (fsm.guard) forwards
with its own caps and stops while a Nav2 goal or spin is running (main.py is the only /cmd_vel publisher).
Params: nav_map.yaml (from pinky_navigation nav2_params.yaml, 0.05 m/s, small inflation).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))
PARAMS = os.path.join(HERE, 'nav_map.yaml')


def generate_launch_description():
    m = LaunchConfiguration('map')
    loc = ['map_server', 'amcl']
    nav = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother']
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(HERE, 'mate2_aligned_swapped.yaml')),
        Node(package='nav2_map_server', executable='map_server', output='screen',
             parameters=[PARAMS, {'yaml_filename': m}]),
        Node(package='nav2_amcl', executable='amcl', output='screen', parameters=[PARAMS]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
             output='screen', parameters=[{'autostart': True, 'node_names': loc}]),
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[PARAMS], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', output='screen', parameters=[PARAMS]),
        Node(package='nav2_behaviors', executable='behavior_server', output='screen',
             parameters=[PARAMS], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', output='screen', parameters=[PARAMS]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', output='screen',
             parameters=[PARAMS], remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_nav_out')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen', parameters=[{'autostart': True, 'node_names': nav, 'bond_timeout': 10.0}]),
    ])
