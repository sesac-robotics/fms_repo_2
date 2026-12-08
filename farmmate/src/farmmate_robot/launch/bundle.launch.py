"""예전 이름 (문서 · 손에 익은 명령용). report.launch.py 와 같다."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
import os


def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))
    return LaunchDescription([
        DeclareLaunchArgument("ns"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(here, "report.launch.py")),
                                 launch_arguments={"ns": LaunchConfiguration("ns")}.items()),
    ])
