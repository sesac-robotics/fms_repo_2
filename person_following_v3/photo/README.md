# 사진 카드 추종 — 실행 안내

[추종 개요와 구현·검증 기록](../README.md) · [무주행 데모](#무주행-데모) · [FM 연동](#fm팀-nav2-연동) · [로봇 없이 회귀 시험](../../../../Servers/AI/experiments/person_following_v3/photo/README.md)

## 실행 환경

Pinky Pro, ROS 2 Jazzy, Python 3, 팀 bringup·Nav2 및 `farmmate_msgs`가 필요하다. 로봇 카메라 인식에는 Picamera2, OpenCV, NumPy, NCNN을 사용한다. 모델 파일 `model.ncnn.param`, `model.ncnn.bin`은 별도로 준비한다.

저장소에서는 `Hardware/Mate/person_following_v3/photo`, 로봇 배포본에서는 `~/fms_repo_2/person_following_v3/photo`를 사용한다. 아래 `cd` 경로는 실제 배포 위치에 맞춘다.

## 준비·설치

ROS와 설치된 로봇 워크스페이스의 `setup.bash`를 먼저 읽는다. 시스템에 Picamera2·OpenCV·ROS Python 패키지가 설치된 상태에서 실행한다.

```bash
cd ~/fms_repo_2/person_following_v3/photo
bash setup.sh
./run.sh --help
```

`setup.sh`는 시스템 패키지를 사용하는 `venv`를 만들고 NCNN을 설치한다. 모델은 `--model-dir`로 지정한다. 기본 탐색 위치는 이 폴더의 `yolo26n_ncnn_model`, 없으면 `~/yolo26n_ncnn_model`이다.

## 무주행 데모

Pinky 로컬 카메라와 NCNN 모델 경로가 필요하다. 이 데모에는 FM이나 Nav2를 켤 필요가 없다.

```bash
# 위에서 설치한 photo 폴더에서 실행. 모델 위치는 환경에 맞게 변경.
./run.sh --model-dir ~/yolo26n_ncnn_model --view 8080
```

브라우저에서 `http://<로봇 IP>:8080`을 열고 카드를 카메라에 보여 준 뒤 화면의 인식 표시를 확인한다. **이 명령은 `--drive`를 넣지 않아 바퀴를 움직이지 않는다.** 종료는 Ctrl+C. 단독 Nav2를 별도로 실행하려면 `nav_map.launch.py`와 실제 로봇의 지도·환경이 필요하다. 예제 `mate2_aligned_swapped.yaml`이 참조하는 `mate2_aligned_swapped.pgm`과 NCNN 모델 파일은 이 폴더에 포함되지 않는다.

## FM·팀 Nav2 연동

FM과 로봇의 ROS 도메인을 맞추고 `farmmate_msgs`, `farmmate_mission`을 빌드한다. 로봇 `mate.env`에서 `FOLLOW=true`, `FM_HOST=<FM 주소>`를 설정한다. 모델 서버 설치·실행은 [추종 AI 서버](../../../../Servers/AI/follow/README.md)를 참고한다.

```bash
# 로봇: 통합 실행. FM START 이후 실제 주행할 수 있다.
~/fms_repo_2/farmmate/start_all.sh
```

`start_all.sh`가 시작한 미션의 오케스트레이터가 FM 등록 요청에 카메라를, 추종 START에 추종 프로세스를 실행한다. 수동 진단은 통합 실행과 중복으로 켜지 않는다.

```bash
# 터미널 1: 카메라 전송
python3 cam_udp.py 2 --to <FM주소>
# 터미널 2: 팀 Nav2와 FM 관측을 사용하되 무주행
./run.sh --fms 2 --ns /mate2 --team-nav2 1 --dry-run
```

FM 모드는 `--dry-run`을 빼면 START 이후 실제 주행한다. 단독 모드의 `--drive` 규칙과 다르다. 종료는 실행 터미널에서 Ctrl+C를 사용하고 프로세스 정리를 기다린다.

카메라는 비전 노드와 공유한다. 추종 시험에서 `VISION=0`을 사용하면 비전 장애물 회피가 가동된다고 가정할 수 없다. 미션의 `obstacle_avoid: true`와 카메라·비전 실행 구성을 함께 확인한다.

## 주요 설정

| 옵션 | 기본값 | 의미 |
|---|---|---|
| `--fms` | 0 | 0은 로컬 인식, N은 `/mateN/follow_cmd` 사용 |
| `--ns` | 빈 문자열 | ROS 토픽·액션 접두사 |
| `--team-nav2` | 0 | 1은 팀 Nav2 사용 |
| `--hybrid-follow` | -1 | FM·팀 Nav2·namespace 조합에서 혼합 추종 자동 선택 |
| `--max-lin` | 0.05 m/s | 사진 모드 전진 속도 상한 |
| `--max-ang` | 0.3 rad/s | 조향 속도 상한 |
| `--goal-tol` | 0.03 m | 사진 모드 목표 도달 허용 거리 |
| `--conf-lock` / `--conf-track` | 0.35 / 0.25 | 등록·추적 검출 신뢰도 |
| `--no-turn` | 0 | 1이면 제자리 회전을 제한 |
| `--view` | 0 | 0은 미리보기 끔, 양수는 HTTP 포트 |

기본값은 `config.py` 기준이며 미션 실행 인자가 덮어쓸 수 있다. 전체 옵션은 `./run.sh --help`로 확인한다. Nav2 전용 값은 `nav2_follow.yaml`에 정의하며 미션 노드가 적용·복원한다.

## 인터페이스와 상태

| 경로 | 형식·역할 |
|---|---|
| `/mateN/follow_cmd` | `farmmate_msgs/msg/FollowCommand`, FM 추종 명령·관측 |
| `/mateN/follow_status` | `std_msgs/msg/String`, 추종 상태 보고 |
| `<ns>/scan`, `<ns>/odom` | `LaserScan`, `Odometry`, 주변 거리·로봇 자세 |
| `<ns>/cmd_vel` | `Twist`, 직접 주행 출력 |
| `<ns>/follow_path` | Nav2 `FollowPath` 액션, 팀 PURSUE 경로 |

WAIT에서 등록된 대상을 따라 FOLLOW에 진입한다. 대상 소실 후 PURSUE로 마지막 위치에 접근하고 SEARCH로 탐색한다. 팀 혼합 경로의 SEARCH는 양쪽 90° 탐색·25초 제한을 사용한다. 재인식하면 FOLLOW로 돌아간다. STOP·PAUSE 또는 FM 갱신 끊김 시 정지한다. 현재 직접 SEARCH 회전은 Collision Monitor를 우회한다.

## 문제 해결·기록

| 증상 | 확인할 항목 |
|---|---|
| 카메라 없음 | `rpicam-hello --list-cameras`, 케이블·CSI 포트 설정 |
| 카메라 busy | 기존 카메라·비전 프로세스 점유 |
| follow_cmd가 없음 | FM 프로세스, 도메인, 로봇 번호, 미션 상태 |
| 인식되지만 주행하지 않음 | dry-run 여부, FM START, Nav2 활성 상태, 센서 수신 |
| FM 모드 미리보기에 실영상이 없음 | FM 모드는 로봇 카메라를 직접 열지 않음. FM 영상 화면 사용 |

`cam_udp.py --trace-file <새 파일>`과 `trace_follow.py`는 FM 추적 기능이 켜진 환경에서 지연 분석에 사용한다. 전송 시각은 촬영 시작 시각과 다르다. `recorder.py`의 별도 `run_log.py` 연동은 선택 기능이며 배포본에는 해당 파일이 없다.

## 파일 역할

| 파일 | 역할 |
|---|---|
| `main.py` | 실행·입출력 루프와 명령 전달 |
| `config.py` | 옵션 기본값·입력 검증 |
| `fsm.py` | 추종 상태와 전환 |
| `vision.py`, `ncnn_adapter.py` | 관측 계산·대상 비교, 모델 추론 |
| `fms_link.py` | FM 명령 수신과 상태 보고 |
| `nav.py` | Nav2 액션 송신·취소·결과 관리 |
| `sensors.py` | LiDAR·odom 수신과 거리 검사 |
| `cam_udp.py` | 카메라 영상 송신 |
| `recorder.py`, `viewer.py` | 터미널·영상 표시 |
| `trace_follow.py` | 지연 기록 연결·분석 |
| `run.sh`, `setup.sh` | 실행·가상환경 준비 |
| `nav2_follow.yaml` | 팀 추종 Nav2 설정 |
| `nav_map.launch.py`, `nav_map.yaml`, `mate2_aligned_swapped.yaml` | 단독 Nav2 실행·설정과 mate2 지도 메타데이터 |
