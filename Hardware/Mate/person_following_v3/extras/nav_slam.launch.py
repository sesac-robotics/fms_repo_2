"""Build the map while navigating: slam_toolbox (mapping) + Nav2, for chase.py --nav.

  ros2 launch ~/nav_slam.launch.py

Needs bringup running (/scan, /odom, TF odom->base_footprint->rplidar_link).
slam_toolbox publishes /map and map->odom (corrects wheel slip); no saved map, no AMCL.
Params: nav_slam.yaml (from pinky_navigation nav2_params.yaml, speed 0.08) and
slam_params.yaml (from pinky_navigation mapper_params.yaml, 5 cm cells).
Nav2 never publishes /cmd_vel: velocity_smoother -> /cmd_vel_nav_out, which chase.py forwards
only while pursuing (chase.py is the only /cmd_vel publisher).
Save the map afterwards if wanted:  ros2 run nav2_map_server map_saver_cli -f ~/room_map
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))
NAV = os.path.join(HERE, 'nav_slam.yaml')
SLAM = os.path.join(HERE, 'slam_params.yaml')


def generate_launch_description():
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': SLAM, 'use_sim_time': 'false'}.items())
    nodes = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother']
    return LaunchDescription([
        slam,
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[NAV], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', output='screen', parameters=[NAV]),
        Node(package='nav2_behaviors', executable='behavior_server', output='screen',
             parameters=[NAV], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', output='screen', parameters=[NAV]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', output='screen',
             parameters=[NAV], remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_nav_out')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen', parameters=[{'autostart': True, 'node_names': nodes, 'bond_timeout': 10.0}]),
    ])
