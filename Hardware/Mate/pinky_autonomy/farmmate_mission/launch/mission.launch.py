"""④ 임무 노드 (FM move_cmd → 주행 · 비전 · 도킹 → move_status)

  ros2 launch farmmate_mission mission.launch.py ns:=mate4
  ros2 launch farmmate_mission mission.launch.py ns:=mate4 vision:=true      # 비전 노드도 같이 (~/path_follow)
  예전 지도(1208.3edit)로: … config:=move_config_1208.yaml bays:=bays.yaml   (기본 = 새 지도 mate2)

켜는 것
  dock_node  : 라이다 칸 도킹 (dock.py --target bay --remote --ns <ns> --corridor 35 --scan-timeout 0.8, 칸 앞 통로 실측 35cm)
  cdock_node : 충전 칸 V 라이다 도킹 (12-14, dock.py --target park --remote --topic cdock --pick-lat 9 --idle-skip,
               토픽 /<ns>/cdock/…, 기록 pdock_runs.csv). charger_stop = 라이다 → V 꼭짓점 정지 거리(cm), 실물 충전 단자에 맞게
  cdock_aligned_node : 검증된 후진 접근 전용. /<ns>/cdock_aligned/… 에서 제자리 회전·전진·재시도 후퇴를 거부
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


# 12-16 (043 R9): numpy · scipy 의 OpenBLAS 가 쉬는 동안에도 스레드를 돌려 도킹 노드 하나가 CPU 272% (mate4, 041 실주행)
#   → 라이다 · AMCL 이 밀려 주행이 멈칫. 계산이 작아(라이다 점 수백 개) 1개로 충분 (272% → 72%).
#   이 노드들 안의 numpy 내부 병렬 계산만 줄임. ROS 콜백 · 다른 노드(Nav2 · AMCL) · OpenCV 는 그대로.
#   비전 노드(onnxruntime 추론)에는 넣지 않음
ONE_BLAS = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1'}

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
        DeclareLaunchArgument('charger_v', default_value='true',
                              description='충전 칸 V 라이다 도킹 노드 켜기 (move_config charger_mode: lidar 일 때 필요)'),
        DeclareLaunchArgument('charger_stop', default_value='20.2',
                              description='충전 칸 V 도킹 정지 거리 (cm, 라이다 → V 꼭짓점). 12-14 mate1 충전 중 실측 19.43, '
                                          '정지 뒤 밀림 약 1cm (12-07) 고려. 바구니가 V 에 닿음 18.6'),
        DeclareLaunchArgument('charger_lat', default_value='0.6',
                              description='충전 V 도킹: 충전 자리에서 라이다가 읽는 옆 오차 (cm, dock_live 원값). 12-14 mate1 실측 +0.58 '
                                          '(라이다 장착이 같은 로봇은 그대로, 다르면 로봇마다 재서 덮어쓰기)'),
        DeclareLaunchArgument('charger_yaw', default_value='-1.4',
                              description='충전 V 도킹: 충전 자리에서 라이다가 읽는 각도 (도, dock_live 원값). 12-14 mate1 실측 -1.42'),
        DeclareLaunchArgument('vision', default_value='false', description='비전 노드도 켜기 (~/path_follow)'),
        DeclareLaunchArgument('vision_dir', default_value=os.path.expanduser('~/path_follow')),
        Node(package='farmmate_mission', executable='dock_node', name='mission_dock', output='screen', additional_env=ONE_BLAS,
             condition=IfCondition(L('dock')),
             arguments=['--target', 'bay', '--remote', '--ns', ns, '--corridor', L('corridor'),
                        '--scan-timeout', L('scan_timeout'), '--bays', L('bays')]),
        Node(package='farmmate_mission', executable='dock_node', name='mission_cdock', output='screen', additional_env=ONE_BLAS,
             condition=IfCondition(L('charger_v')),
             arguments=['--target', 'park', '--remote', '--ns', ns, '--topic', 'cdock', '--pick-lat', '9',
                        '--idle-skip', '--start-wait', '2', '--d-stop', L('charger_stop'),
                        '--lat-bias', L('charger_lat'), '--yaw-bias', L('charger_yaw'),
                        '--scan-timeout', L('scan_timeout')]),
        Node(package='farmmate_mission', executable='dock_node', name='mission_cdock_aligned', output='screen', additional_env=ONE_BLAS,
             condition=IfCondition(L('charger_v')),
             arguments=['--target', 'park', '--remote', '--ns', ns, '--topic', 'cdock_aligned', '--pick-lat', '9',
                        '--idle-skip', '--aligned-only', '--start-wait', '2', '--d-stop', L('charger_stop'),
                        '--lat-bias', L('charger_lat'), '--yaw-bias', L('charger_yaw'),
                        '--scan-timeout', L('scan_timeout')]),
        Node(package='farmmate_mission', executable='move_node', name='mission_move', output='screen', additional_env=ONE_BLAS,
             arguments=['--ns', ns, '--robot-id', L('robot_id'), '--config', L('config')]),
        ExecuteProcess(
            condition=IfCondition(L('vision')), cwd=L('vision_dir'), output='screen', name='path_follow',
            cmd=['python3', 'path_follow_onboard.py', '--model', 'path_v4.onnx', '--scan-front-deg', '180',
                 '--robot-half-width', '0.05',
                 '--cmd-topic', ['/', ns, '/cmd_vel'], '--scan-topic', ['/', ns, '/scan']]),
    ])
