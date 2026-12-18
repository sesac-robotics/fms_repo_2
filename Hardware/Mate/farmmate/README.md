# FarmMate — 로봇(Pinky) 실행 및 관리

FarmMate는 Pinky Pro 기반 로봇의 하드웨어 제어, 자율주행(Nav2), SLAM 및 FMS 상태 보고를 담당한다.

기존 `~/pinky_pro`와 `~/mateN`으로 분리되어 있던 ROS2 Workspace를 `~/fms_repo_2`로 통합하여 관리한다. 로봇에서는 배포 브랜치인 `deploy/mate`를 Clone하고 저장소 내부에서 빌드한다.

## 1. 디렉토리 구조

```text
~/fms_repo_2/
├── pinky_bringup/
├── pinky_description/
├── pinky_navigation/
├── pinky_interfaces/
├── pinky_imu_bno055/
├── pinky_sensor_adc/
├── pinky_led/
├── pinky_lamp_control/
├── sllidar_ros2/
│
├── farmmate/
│   ├── config/
│   │   ├── maps/           # 주행 지도 (YAML, PGM)
│   │   └── nav2/           # Nav2 파라미터 설정
│   │
│   ├── mate.env            # 로봇별 실행 설정
│   ├── mate.env.example    # 실행 설정 예제
│   ├── build.sh            # 통합 Workspace 빌드
│   ├── start.sh            # 로봇 실행
│   ├── stop.sh             # 로봇 종료
│   ├── bt/                 # Nav2 Behavior Tree
│   └── src/
│       ├── farmmate_bringup/
│       ├── farmmate_navigation/
│       ├── farmmate_robot/
│       └── farmmate_msgs/
│
├── colcon_defaults.yaml    # 공통 빌드 설정
├── .gitignore
├── build/                  # 빌드 시 자동 생성
├── install/                # 빌드 시 자동 생성
└── log/                    # 빌드 시 자동 생성
```

| 패키지 | 역할 |
|---|---|
| `farmmate_bringup` | 로봇 실행 순서 및 Namespace 관리 |
| `farmmate_navigation` | Nav2, SLAM 및 로봇별 주행 설정 |
| `farmmate_robot` | 배터리, 위치, 이벤트 상태 보고 |
| `farmmate_msgs` | FMS와 로봇 간 ROS2 메시지 정의 |
| `pinky_*` | Pinky Pro 하드웨어 및 기본 주행 기능 |
| `sllidar_ros2` | RPLIDAR 드라이버 |

## 2. 최초 설치 및 빌드

### 2.1. 저장소 Clone

로봇에서 배포 전용 브랜치인 `deploy/mate`를 Clone한다.

```bash
cd ~

git clone --single-branch -b deploy/mate \
    https://github.com/sesac-robotics/fms_repo_2.git
```

### 2.2. ROS2 Workspace 빌드

```bash
source /opt/ros/jazzy/setup.bash

cd ~/fms_repo_2

colcon build
```

빌드 완료 후 환경을 로드한다.

```bash
source install/setup.bash
```

또는 빌드 스크립트를 사용할 수 있다.

```bash
cd ~/fms_repo_2

./farmmate/build.sh
source install/setup.bash
```

`colcon_defaults.yaml`에 정의된 공통 빌드 설정이 적용되며, 실물 로봇에서 사용하지 않는 Gazebo 및 MuJoCo 패키지는 빌드 대상에서 제외된다.

### 2.3. 환경 설정 (선택)

기존 `~/.bashrc`의 `psetupbash` alias를 신규 Workspace 경로로 변경한다.

```bash
alias psetupbash='source ~/fms_repo_2/install/setup.bash && echo "[FarmMate] loaded"'
```

변경사항을 적용한다.

```bash
source ~/.bashrc
```

이후에는 다음 명령어로 Workspace를 로드할 수 있다.

```bash
psetupbash
```

## 3. 로봇별 설정 (mate.env)

딸기 영상 송신기는 차량 시작과 함께 실행된다. 송신기는 카메라와 촬영 타이머가 꺼진 상태로 시작하며 FM의 `/mateN/strawberry_udp_sender/enable` 서비스 요청으로 켜고 끈다. 차량 종료 시 기존 bringup 종료 절차가 송신기도 종료한다.

```bash
STRAWBERRY_FM_HOST=farmmate.local
STRAWBERRY_FM_PORT=5100
STRAWBERRY_CAMERA_DEVICE=/dev/video0
STRAWBERRY_CAMERA_SIDE=left
```

주소와 장치 경로는 차량 환경에 맞춘다. 송신기를 끄려면 `STRAWBERRY_SENDER_ENABLED=0`을 설정한다. FM이 활성 상태를 4초마다 갱신하며, 갱신이 15초 동안 없으면 카메라를 해제한다. 서비스 ON 성공은 장치 열기를 확인한 결과이며 영상 수신 여부는 AI 세션 상태로 확인한다. 기존 `camera_ros` 등이 같은 USB 장치를 사용하면 장치 점유가 충돌할 수 있으므로 실제 장치 경로와 기존 프로세스를 확인한다. 카메라 및 FM 릴레이는 기존 네트워크와 ROS 도메인을 사용한다. 송신기와 서버의 FSV1 구현은 `farmmate/strawberry_transport/protocol.py` 한 파일을 공유한다. 서버 및 차량에 같은 저장소 커밋이 반영돼야 한다.

현재 자동 배포 워크플로는 `main`의 `Hardware/Mate` 변경을 `deploy/mate`로 게시한다. `feature/strawberry_edit`에 푸시한 변경은 팀이 main에 병합하고 해당 워크플로가 완료된 뒤 차량 배포 브랜치에 도착한다.

로봇마다 다른 Namespace, ROS Domain, 지도, 초기 위치 및 Nav2 설정은 `farmmate/mate.env`에서 관리한다.

최초 실행 전 예제 파일을 복사한다.

```bash
cd ~/fms_repo_2/farmmate

cp mate.env.example mate.env
nano mate.env
```

### 설정 예시

```bash
MATE_NS=mate2
ROS_DOMAIN_ID=10
ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

MAP=map_farm_1cm
NAV2_PARAMS=nav2_basket          # 바구니 없는 로봇은 nav2_no_basket

START_POSE="2.295 2.387 -1.571"

# PARTS=bringup,nav2,report
```

| 항목 | 설명 |
|---|---|
| `MATE_NS` | 로봇 Namespace (mate1, mate2, ...) |
| `ROS_DOMAIN_ID` | ROS2 통신 그룹 |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | ROS2 노드 탐색 범위 |
| `MAP` | 사용할 지도 파일 이름 |
| `NAV2_PARAMS` | 사용할 Nav2 설정 파일 이름 |
| `START_POSE` | 로봇 초기 위치 및 방향 (x, y, yaw) |
| `PARTS` | 실행할 구성 요소 (기본: bringup,nav2,report) |

초기 위치는 사용하는 지도와 실제 로봇의 배치 위치를 기준으로 설정한다.

`mate.env`는 로봇별 개별 설정 파일이므로 GitHub에 업로드하지 않는다.

## 4. 지도 및 Nav2 설정 관리

실제 로봇 운영에 필요한 지도와 Nav2 설정은 `farmmate/config/`에서 관리한다.

### 4.1. 지도 (Map)

```text
farmmate/config/maps/
├── map_farm_1cm.yaml     # 확정 지도 (12-14). 지도는 이것 하나
└── map_farm_1cm.pgm
```

`mate.env`에는 사용할 지도 이름을 입력한다. 확정 지도는 `map_farm_1cm` (1 cm, 관제와 같은 좌표: (0,0) = 바닥 왼쪽 아래 구석, x 동쪽 · y 북쪽).

```bash
MAP=map_farm_1cm
```

지도 YAML과 이미지 파일(PGM 또는 PNG)을 함께 관리하며, YAML 내부의 `image` 경로가 실제 이미지 파일을 참조해야 한다.

### 4.2. Nav2 파라미터

```text
farmmate/config/param/
├── nav2_no_basket.yaml   # 바구니 없는 로봇 (몸 11 cm 네모, Spin 있음)
├── nav2_basket.yaml      # 바구니 달린 로봇 (몸 + 바구니 8점, Spin 없음 → bt/ 의 Spin 없는 BT 사용)
└── nav2_params.yaml      # 예전 설정
```

바구니 없는 로봇:

```bash
NAV2_PARAMS=nav2_no_basket
```

바구니 달린 로봇:

```bash
NAV2_PARAMS=nav2_basket
```

`nav2_basket.yaml` 안의 BT 경로는 `farmmate` 폴더 기준 상대 경로(`bt/navigate_to_pose_nospin.xml`)로 적는다. 켤 때 `make_mate_nav2_params` 가 그 로봇의 절대 경로로 바꿔 `/tmp/nav2_<이름>.yaml` 에 넣는다 (라이다 토픽 · amcl `scan_topic` 도 `/<이름>/scan` 으로). 그래서 두 파일은 모든 로봇에서 그대로 쓴다.

`start.sh`에서 파일 이름을 기준으로 설정 경로를 자동으로 탐색한다. 필요한 경우 상대경로 또는 절대경로를 직접 지정할 수도 있다.

지도와 Nav2 설정은 소스 디렉토리에서 직접 읽으므로 해당 설정만 변경한 경우에는 `colcon build`를 다시 실행할 필요가 없다. 변경사항은 로봇을 재실행할 때 적용된다.

## 5. 로봇 실행 및 종료

### 5.1. 일반 주행 (Nav2)

```bash
cd ~/fms_repo_2/farmmate

./start.sh
```

또는 다른 디렉토리에서 직접 실행할 수 있다.

```bash
~/fms_repo_2/farmmate/start.sh
```

### 5.2. 지도 생성 (SLAM)

```bash
./start.sh slam
```

SLAM 실행 시 지도 파일 사전 검증이 일반 주행에만 적용되도록 설정해야 한다.

### 5.3. 초기 위치 변경

이번 실행에만 다른 초기 위치를 적용하려면 다음과 같이 실행한다.

```bash
START_POSE="0.5 2.3 -1.57" ./start.sh
```

### 5.4. 로봇 종료

실행 중인 터미널에서 `Ctrl+C`를 입력하여 종료한다.

기존 `stop.sh`를 이용한 별도 터미널 종료도 지원하지만, 다른 ROS2 프로젝트를 동시에 실행하는 경우에는 프로세스 이름이 중복될 수 있으므로 `Ctrl+C` 종료를 권장한다.

`kill` 또는 `pkill`로 모터 제어 프로세스를 직접 강제 종료하지 않는다.

## 6. 실행 과정

`start.sh` 실행 시 다음 순서로 동작한다.

1. `mate.env`에서 로봇별 설정을 읽는다.
2. 통합 Workspace의 `install/setup.bash`를 로드한다.
3. 지도 및 Nav2 설정 파일의 경로를 자동으로 탐색하고 검증한다.
4. 기존 Pinky Bringup 실행 여부를 확인하여 모터 및 LiDAR 장치의 중복 사용을 방지한다.
5. Bringup을 실행하고 로봇별 Namespace를 적용한다.
6. Nav2 설정을 `/tmp/nav2_mateN.yaml`로 변환하고 초기 위치를 적용한 후 Nav2를 실행한다.
7. 배터리, 위치, 이벤트 보고 노드를 실행하여 FMS와 통신한다.

주요 ROS2 토픽 예시 (mate2 기준):

```text
/mate2/scan
/mate2/odom
/mate2/cmd_vel
/mate2/tf
/mate2/tf_static
```

Nav2 주행 노드가 90초 이내에 활성화되지 않으면 Lifecycle Manager를 통해 재활성화를 시도한다.

## 7. FMS 통신 인터페이스

운영 환경에서는 ROS_DOMAIN_ID를 관제 서버와 일치시키고, Namespace를 통해 각 로봇을 구분한다.

| 방향 | 인터페이스 | 역할 |
|---|---|---|
| 관제 → 로봇 | `navigate_through_poses` | 노드 순서 기반 주행 |
| 관제 → 로봇 | `Dock` | 도킹 요청 |
| 관제 → 로봇 | `MoveCommand` | 이동 명령 메시지 |
| 로봇 → 관제 | `MoveStatus` | 이동 상태 메시지 |
| 로봇 → 관제 | `BatteryStatus` | 배터리 상태 |
| 로봇 → 관제 | `RobotPose` | 로봇 위치 |
| 로봇 → 관제 | `RobotEvent` | 로봇 이벤트 |

`Dock`, `MoveCommand`, `MoveStatus`의 메시지 정의와 실제 명령 처리 노드의 구현 여부는 구분한다. 메시지가 등록되어 있더라도 대응하는 서버 또는 명령 처리 노드가 구현되어 있어야 사용할 수 있다.

## 8. 코드 업데이트

코드가 변경되면 로봇에서 최신 배포 브랜치를 내려받는다.

```bash
cd ~/fms_repo_2

git pull --ff-only

colcon build

source install/setup.bash
```

지도 및 Nav2 설정 파일만 변경된 경우 빌드는 생략할 수 있다.

## 9. GitHub 배포 구조

```text
main
└── Hardware/Mate/
        │
        │ GitHub Actions (Subtree Split)
        ▼
    deploy/mate
        │
        │ git clone / git pull
        ▼
    ~/fms_repo_2
        │
        │ colcon build
        ▼
    build/ · install/ · log/
```

- 소스코드 및 공통 설정은 `Hardware/Mate`에서 관리한다.
- `main` 브랜치의 변경사항은 GitHub Actions를 통해 `deploy/mate`에 반영된다.
- 로봇에서는 `deploy/mate` 브랜치만 사용한다.
- `build/`, `install/`, `log/`, `mate.env`는 GitHub 관리 대상에서 제외한다.

## 10. 주의사항

- 기존 `~/pinky_pro` Workspace는 신규 Workspace의 빌드 및 실기 검증이 완료된 후 정리한다.
- `pinky_devices`, `pinkylib`, `ap` 등 하드웨어 및 시스템 서비스 관련 디렉토리는 유지한다.
- 기존 Workspace가 로드되지 않은 새 터미널에서 빌드한다.
- 로봇별 Namespace 및 ROS_DOMAIN_ID를 확인한 후 실행한다.
- 지도에 맞는 초기 위치와 로봇 유형에 맞는 Nav2 파라미터를 사용한다.
- 로봇별 설정인 `mate.env`는 GitHub에 커밋하지 않는다.


## LCD 상태 표시 (선택)

차량에서 `./build.sh`로 다시 빌드하고 `mate.env`에 `LCD_ENABLED=1`을 넣으면 시작할 때 LCD 상태 노드를 실행한다. 기본값은 꺼짐이다. `pinky_emotion`의 LCD 드라이버, SPI/GPIO, Pillow 및 한글 글꼴(`fonts-noto-cjk` 또는 `fonts-nanum`)이 필요하다. 기존 표정 서버를 먼저 중지한다. 장치 사용 검사에는 권한과 시작 시점에 따른 한계가 있다.

FM은 `/mateN/display_state`로 상태를 주기적으로 보내며 기존 `/mateN/display` 안내는 잠시 표시한다. FM 연결이 6초간 끊기면 연결 확인 화면을 표시한다. 이 브랜치는 비상정지 상태를 유지하지 않으므로 LCD에서 비상정지를 표시한다고 보장하지 않는다. 충전소 대기는 실제 충전 전류 확인이 아니다. 실제 LCD, 글꼴 및 화면 방향은 차량에서 확인해야 한다.
