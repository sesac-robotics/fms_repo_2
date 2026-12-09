"""③ 보고 노드 (로봇 → FM: MB · MP · ME).   ros2 launch farmmate_robot report.launch.py ns:=mate2"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ns", description="로봇 이름 (mate1 ~ mate4)"),
        DeclareLaunchArgument("robot_id", default_value="0", description="0 이면 이름에서 (mate2 → 2)"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="farmmate_robot", executable="report_node", name="farmmate_report",
             namespace=LaunchConfiguration("ns"), output="screen",
             remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
             parameters=[{"robot_id": ParameterValue(LaunchConfiguration("robot_id"), value_type=int),
                          "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}]),
    ])
