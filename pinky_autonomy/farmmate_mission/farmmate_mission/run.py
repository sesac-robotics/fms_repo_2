"""farmmate_mission 실행 입구 (ros2 run farmmate_mission <이름>) — 2026-12-09

core/ 안의 파일은 PC ~/pinky_pro (operator/ · dock/) 원본을 그대로 복사한 것 (sync.sh). 서로 'import orch_core' 처럼
평평하게 부르므로 core/ 를 sys.path 맨 앞에 넣고 실행한다. 원본 코드는 고치지 않음.

  move_node     관제(FM) /<ns>/move_cmd 받아 주행·비전·도킹, /<ns>/move_status 보고
  dock_node     라이다 칸 도킹 (dock.py, 오케스트레이터·move_node 가 /<ns>/dock/… 로 요청)
  orchestrator  경로 파일(YAML) 실행 (시험용, 상대 경로면 config/routes/ 에서도 찾음)
  pose_set      AMCL 초기 위치 숫자 지정 · 키보드 미세 조정
  fm_sim        FM 없이 혼자 시험: move_cmd 보내고 move_status 기다림 (home C1 · trip C1 1-1 · move · in · out · stop)

기록(…_runs.csv, …_trace/, move_events.csv 등)은 MISSION_LOG (기본 ~/mission_log) 에 쌓임.
launch 가 붙이는 --ros-args … 는 떼고 넘김 (토픽 이름은 --ns 로 정함).
"""
import os
import sys

PKG = 'farmmate_mission'
# 12-15: 폴더 이름 lib → core (저장소 .gitignore 의 lib/ 규칙에 걸려 git 에 안 올라가던 것)
LIB = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'core')


def _share():
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory(PKG)
    except Exception:                       # 빌드 안 하고 소스에서 바로 실행할 때
        return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def _prep(chdir=True):
    if '--ros-args' in sys.argv:
        sys.argv = sys.argv[:sys.argv.index('--ros-args')]
    sys.path.insert(0, LIB)
    share = _share()
    if chdir:
        log = os.path.expanduser(os.environ.get('MISSION_LOG', '~/mission_log'))
        os.makedirs(log, exist_ok=True)
        os.chdir(log)
        print(f'[{PKG}] 기록 폴더 {log}')
    return share


def _has(opt):
    return any(a == opt or a.startswith(opt + '=') for a in sys.argv[1:])


def _config_arg(opt, default, share):
    """--opt 값이 없으면 config/<default>, 있는데 그 경로에 파일이 없으면 config/<값> 으로"""
    cfg = os.path.join(share, 'config')
    if not _has(opt):
        sys.argv += [opt, os.path.join(cfg, default)]
        return
    for i, a in enumerate(sys.argv):
        if a == opt and i + 1 < len(sys.argv):
            v = os.path.expanduser(sys.argv[i + 1])
            if not os.path.exists(v) and os.path.exists(os.path.join(cfg, v)):
                sys.argv[i + 1] = os.path.join(cfg, v)


def move_node():
    share = _prep()
    _config_arg('--config', 'move_config.yaml', share)      # 새 지도 mate2 (예전 지도: --config move_config_1208.yaml)
    import move_node as m
    m.main()


def dock_node():
    share = _prep()
    _config_arg('--bays', 'bays_mate2.yaml', share)         # 새 지도 mate2 (예전 지도: --bays bays.yaml)
    import dock as m
    m.main()


def orchestrator():
    share = _prep(chdir=False)
    routes = os.path.join(share, 'config', 'routes')
    for i, a in enumerate(sys.argv[1:], 1):         # 첫 번째 위치 인자 = 경로 파일
        if not a.startswith('-'):
            if not os.path.exists(a) and os.path.exists(os.path.join(routes, a)):
                sys.argv[i] = os.path.join(routes, a)
            break
    sys.argv[1:] = [os.path.abspath(a) if (not a.startswith('-') and os.path.exists(a)) else a for a in sys.argv[1:]]
    log = os.path.expanduser(os.environ.get('MISSION_LOG', '~/mission_log'))
    os.makedirs(log, exist_ok=True)
    os.chdir(log)
    import orchestrator as m
    m.main()


def pose_set():
    _prep(chdir=False)
    import pose_set as m
    m.main()


def fm_sim():
    share = _prep(chdir=False)
    _config_arg('--graph', 'robot_graph_mate2.json', share)
    import fm_sim as m
    m.main()
