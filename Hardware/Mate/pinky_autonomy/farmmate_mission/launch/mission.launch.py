"""④ 임무 노드 (FM move_cmd → 주행 · 비전 · 도킹 → move_status)

  ros2 launch farmmate_mission mission.launch.py ns:=mate4
  ros2 launch farmmate_mission mission.launch.py ns:=mate4 vision:=true      # 비전 노드도 같이 (~/path_follow)
  예전 지도(1208.3edit)로: … config:=move_config_1208.yaml bays:=bays.yaml   (기본 = 새 지도 mate2)

켜는 것
  dock_node  : 라이다 칸 도킹 (dock.py --target bay --remote --ns <ns> --corridor 35 --scan-timeout 0.8, 칸 앞 통로 실측 35cm)
  move_node  : /<ns>/move_cmd → /<ns>/move_status (설정 config/move_config.yaml)
  (vision:=true) ~/path_follow/path_follow_onboard.py — 카메라(camera_ros format:=RGB888)는 따로 켜야 함
기록: MISSION_LOG (기본 ~/mission_log)
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as L
from launch_ros.actions import Node


def generate_launch_description():
    ns = L('ns')
    return LaunchDescription([
        DeclareLaunchArgument('ns', description='로봇 이름 (mate1 ~ mate4)'),
        DeclareLaunchArgument('robot_id', default_value='0', description='0 이면 이름에서 (mate4 → 4)'),
        DeclareLaunchArgument('dock', default_value='true', description='도킹 노드 켜기'),
        DeclareLaunchArgument('corridor', default_value='35', description='도킹 복도 폭 (cm). mate2 창고 칸 앞 통로 실측 35 (12-11)'),
        DeclareLaunchArgument('scan_timeout', default_value='0.8', description='도킹 중 /scan 끊김 한계 (s)'),
        DeclareLaunchArgument('config', default_value='move_config.yaml',
                              description='move_node 설정 (config/ 안 이름). 예전 지도 1208.3edit: move_config_1208.yaml'),
        DeclareLaunchArgument('bays', default_value='bays_mate2.yaml',
                              description='칸 좌표 (config/ 안 이름). 예전 지도 1208.3edit: bays.yaml'),
        DeclareLaunchArgument('vision', default_value='false', description='비전 노드도 켜기 (~/path_follow)'),
        DeclareLaunchArgument('vision_dir', default_value=os.path.expanduser('~/path_follow')),
        Node(package='farmmate_mission', executable='dock_node', name='mission_dock', output='screen',
             condition=IfCondition(L('dock')),
             arguments=['--target', 'bay', '--remote', '--ns', ns, '--corridor', L('corridor'),
                        '--scan-timeout', L('scan_timeout'), '--bays', L('bays')]),
        Node(package='farmmate_mission', executable='move_node', name='mission_move', output='screen',
             arguments=['--ns', ns, '--robot-id', L('robot_id'), '--config', L('config')]),
        ExecuteProcess(
            condition=IfCondition(L('vision')), cwd=L('vision_dir'), output='screen', name='path_follow',
            cmd=['python3', 'path_follow_onboard.py', '--model', 'path_v4.onnx', '--scan-front-deg', '180',
                 '--robot-half-width', '0.05',
                 '--cmd-topic', ['/', ns, '/cmd_vel'], '--scan-topic', ['/', ns, '/scan']]),
    ])
