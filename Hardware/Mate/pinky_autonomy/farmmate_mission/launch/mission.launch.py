"""④ 임무 노드 (FM move_cmd → 주행 · 비전 · 도킹 → move_status)

  ros2 launch farmmate_mission mission.launch.py ns:=mate4
  ros2 launch farmmate_mission mission.launch.py ns:=mate4 vision:=true      # 비전 노드도 같이 (~/path_follow)
  예전 지도(1208.3edit)로: … config:=move_config_1208.yaml bays:=bays.yaml   (기본 = 새 지도 mate2)

켜는 것
  dock_node  : 라이다 칸 도킹 (dock.py --target bay --remote --ns <ns> --corridor 35 --scan-timeout 0.8, 칸 앞 통로 실측 35cm)
  cdock_node : 충전 칸 V 라이다 도킹 (12-14, dock.py --target park --remote --topic cdock --pick-lat 9 --idle-skip,
               토픽 /<ns>/cdock/…, 기록 pdock_runs.csv). charger_stop = 라이다 → V 꼭짓점 정지 거리(cm), 실물 충전 단자에 맞게
  move_node  : /<ns>/move_cmd → /<ns>/move_status (설정 config/move_config.yaml)
  (vision:=true) ~/path_follow/path_follow_onboard.py — 카메라(camera_ros format:=RGB888)는 따로 켜야 함
  (follow:=true) 사람 추종 (12-17): 켤 때는 아무것도 안 켬 (충전소 대기 중 카메라 · 추종 없음).
                 move_node 가 FM 화면 "앞에 서세요" (추종 등록) 때 cam_udp.py (카메라 → FM 사진, UDP 5000) 를 켜고,
                 FM follow_cmd START 때 추종 프로그램 (follow_dir/run.sh) 을 켬. 추종이 끝나면 (STOP · move_cmd) 둘 다 끔.
                 등록 중 move_cmd 가 오면 (등록 취소) 카메라 끔.
                 move_node 는 그때 Nav2 값도 추종용으로 바꾸고 되돌림. 카메라를 쓰므로 vision:=true 와 같이 쓰지 말 것
  led_server : 로봇 LED (12-18, pinky_led). move_node 가 상태에 따라 /<ns>/set_led 를 부름. led:=false 로 끔
기록: MISSION_LOG (기본 ~/mission_log)
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as L, PythonExpression
from launch_ros.actions import Node


# 12-16 (043 R9): numpy · scipy 의 OpenBLAS 가 쉬는 동안에도 스레드를 돌려 도킹 노드 하나가 CPU 272% (mate4, 041 실주행)
#   → 라이다 · AMCL 이 밀려 주행이 멈칫. 계산이 작아(라이다 점 수백 개) 1개로 충분 (272% → 72%).
#   이 노드들 안의 numpy 내부 병렬 계산만 줄임. ROS 콜백 · 다른 노드(Nav2 · AMCL) · OpenCV 는 그대로.
#   비전 노드(onnxruntime 추론)에는 넣지 않음
ONE_BLAS = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1'}

def _follow(context):
    """follow:=true → 카메라 전송 · 추종 프로그램 (12-17). 로봇 번호 = robot_id, 0 이면 ns 의 숫자 (mate2 → 2)"""
    if L('follow').perform(context).lower() not in ('true', '1'):
        return []
    ns = L('ns').perform(context).strip('/')
    rid = L('robot_id').perform(context)
    if rid in ('', '0'):
        rid = ''.join(ch for ch in ns if ch.isdigit())
    if not rid:
        raise RuntimeError(f'follow:=true: 로봇 번호를 알 수 없음 (ns={ns}) → robot_id:=N')
    d = os.path.expanduser(L('follow_dir').perform(context))
    if not os.path.isfile(os.path.join(d, 'run.sh')):
        raise RuntimeError(f'follow:=true: 추종 폴더에 run.sh 가 없음: {d} → follow_dir:=…/person_following_v3/photo')
    return []   # 확인만. 카메라 전송 · 추종 프로그램은 move_node 가 켬 (--follow-dir): FM "앞에 서세요" · START 때


def _led(context):
    """pinky_led led_server. 빌드가 안 돼 있으면 알리고 LED 없이 켬 (LED 때문에 임무 노드가 안 켜지지 않게)"""
    if L('led').perform(context).lower() not in ('true', '1'):
        return []
    try:
        get_package_prefix('pinky_led')
    except PackageNotFoundError:
        return [LogInfo(msg='[LED] pinky_led 가 빌드돼 있지 않음 → LED 없이 켬 (colcon build --packages-select pinky_led)')]
    return [Node(package='pinky_led', executable='led_server', name='mission_led', output='screen',
                 namespace=L('ns').perform(context))]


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
        DeclareLaunchArgument('follow', default_value='false', description='사람 추종도 켜기 (카메라 → FM 사진 + 추종 프로그램)'),
        DeclareLaunchArgument('follow_dir', default_value='~/fms_repo_2/person_following_v3/photo',
                              description='추종 폴더 (run.sh · cam_udp.py · venv 가 있는 곳)'),
        DeclareLaunchArgument('fm_host', default_value='fmserver.local', description='카메라 사진 보낼 FM 서버 (이름 또는 IP)'),
        DeclareLaunchArgument('led', default_value='true', description='상태별 LED 표시 (pinky_led led_server) 켜기'),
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
        Node(package='farmmate_mission', executable='move_node', name='mission_move', output='screen', additional_env=ONE_BLAS,
             arguments=['--ns', ns, '--robot-id', L('robot_id'), '--config', L('config'),
                        '--follow-dir', PythonExpression(["'", L('follow_dir'), "' if '", L('follow'),
                                                          "'.lower() in ('true', '1') else ''"]),
                        '--fm-host', L('fm_host')]),
        ExecuteProcess(
            condition=IfCondition(L('vision')), cwd=L('vision_dir'), output='screen', name='path_follow',
            cmd=['python3', 'path_follow_onboard.py', '--model', 'path_v4.onnx', '--scan-front-deg', '180',
                 '--robot-half-width', '0.05',
                 '--cmd-topic', ['/', ns, '/cmd_vel'], '--scan-topic', ['/', ns, '/scan']]),
        OpaqueFunction(function=_follow),
        OpaqueFunction(function=_led),
    ])
