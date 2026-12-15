# Pinky Pro 사람 추종

이 패키지는 로봇에서 센서와 모터를 연결한다. 탐지·추적·Re-ID와 사용자 잠금 UI는 기존 AI Server에서 실행한다.

| 경로 | 역할 |
| --- | --- |
| `camera/camera_publisher.py` | 기존 ROS 이미지와 CameraInfo 발행 |
| `camera/camera_stream_app.py` | 타임스탬프와 선택적 촬영 서명을 포함한 HTTP MJPEG |
| `sensor_fusion/bridge.py` | 스캔·TF·로봇 시각을 읽기 전용 HTTP로 전달 |
| `sensor_fusion/lidar_camera_projection.py` | 기존 시각 진단 |
| `sensor_fusion/scan.py`, `path_safety.py` | 메시지와 좌표 변환 및 LiDAR 경로 판단 |
| `robot_control/robot_node.py`, `controller.py` | AI 관측·LiDAR·Odometry를 결합해 후보와 STOP을 판단 |
| `robot_control/motor_node.py`, `actuation.py`, `camera_origin.py` | 전용 모터 경로, 300ms 명령 만료, 촬영 서명 |

## 설정

`/home/pinky`에서 Python 모듈을 실행한다. 아래 예시의 `PROFILE`은 `/home/pinky/person_following/sensor_fusion/mate1.yaml`이다. 프로필의 `sources`에는 로봇 하나를 설정한다. 다른 Pinky Pro에서는 로봇 ID를 호스트의 짧은 이름과 일치시키고 소스 ID 및 네임스페이스를 AI Server의 해당 소스와 맞춘다. ROS 도메인, 토픽, 프레임, 카메라 주소 및 보정 경로는 해당 로봇의 값으로 지정한다. 하드웨어 모드에서는 카메라 서비스와 컨트롤러에 그 로봇만의 32바이트 키 파일(권한 0600)을 제공한다. 키는 AI Server로 전송하지 않는다. `control.yaml`의 LiDAR 기준과 Watchdog은 기존 값을 유지한다.

## 실행과 종료

아래는 운영 명령 예시다. 카메라 서비스 전환, 모터 연결과 구동은 현장 승인 후 각각 수행한다. ROS Jazzy와 기존 Pinky 워크스페이스를 source한다.

```bash
cd /home/pinky
PROFILE=/home/pinky/person_following/sensor_fusion/mate1.yaml
python3 -m person_following.sensor_fusion.bridge --config "$PROFILE"
```

카메라 실행에는 `FOLLOW_ROBOT_PROFILE`과 `FOLLOW_CAMERA_KEY_FILE`을 서비스 환경에 지정하고 `python3 -m person_following.camera.camera_stream_app`을 사용한다. 기존 HTTP 카메라와 같은 포트를 사용하므로 전환 시 기존 포트 소유자를 먼저 확인한다. 브리지와 AI 관측 API는 연결을 loopback으로 제한하고 전용 터널을 사용한다.

```bash
python3 -m person_following.robot_control.robot_node --profile "$PROFILE" \
  --port 18766 --session SESSION --track-id ID --lock-generation GENERATION --log /path/to/run.jsonl
```

이 명령의 기본 상태는 속도 발행 없음이다. 실제 모터 어댑터는 기존 모터 노드와 자동 재시작을 제어한 뒤 `python3 -m person_following.robot_control.motor_node --profile "$PROFILE" --hardware-approved`로 실행한다. 컨트롤러에는 별도로 `--enable-motion --camera-key-file /path/to/key`가 필요하며, 운영자가 `SIGUSR1`로 인가한다. 초기 회전은 양쪽에서 비활성이다. 회전 승인 후에만 양쪽 회전 옵션과 검증한 점유 반경을 적용한다.

제어 경로와 권한 정책은 명시적으로 선택할 때만 바뀐다. 기본값은 `--control-path A --authority-policy legacy`이다. 실기에서 기본값이 아닌 조합을 쓰려면 별도 승인이 필요하다.

- **`--control-path E`**
  - AI LiDAR 판단 대신 `vision_following_intent`를 쓴다.
  - 로컬 경로 판단은 occlusion-aware 경로 규칙(`coverage_rule="path"`)을 쓴다.
  - `--shadow`와 함께 쓸 수 없다. Shadow 후보는 배포 경로 A와 비교하기 때문이다.
- **`--authority-policy pause_hold`**
  - 방위 일시정지(`hold`, `rotation_disabled`) 동안 속도 0으로 제어권을 최대 10 s 유지한다.
- **`--authority-policy transient_pause`**
  - `pause_hold`에 더해, 통신 실패·명령 만료·카메라 만료가 발생하면 같은 tick에 속도를 0으로 하고 제어권을 최대 1 s 유지한다(PAUSE).
  - 재개하려면 다음을 모두 만족해야 한다.
    - 서로 다른 새 카메라 관측 3회가 연속으로 들어온다.
    - 대상 ID와 Lock Generation이 같다.
    - 로컬 전방이 1.1 m 이상이다.
  - 폴링 실패 중에는 대상이 알 수 없음으로 표시된다. 이 상태는 같은 대상이라는 근거로 쓰지 않는다.
  - 폴링 실패 중에는 운영자 요청도 없는 것으로 본다. 복귀한 첫 응답의 정지 요청은 권한 판단보다 먼저 적용된다.
  - 다음 경우에는 제어권을 해제한다. 해제 뒤에는 새 `SIGUSR1`이 있어야 다시 움직인다.
    - 1 s를 넘는 단절
    - 대상 상실 또는 대상 변경
    - 장애물
    - 로컬 센서 장애
    - 운영자 정지
- **dry run `--shadow`**
  - 권한 후보 A(legacy), D(A + pause_hold), E(E + pause_hold), F(E + transient_pause)를 함께 기록한다.

300 ms 명령 만료, 속도 상한, 정지 1.0 m와 재개 1.1 m는 어느 조합에서나 같다.

제어권을 해제하려면 컨트롤러에 `SIGUSR2`를 보낸다. 종료는 컨트롤러, 전용 모터 어댑터 순서로 `SIGTERM`을 보낸 뒤 브리지와 카메라를 종료한다. 직렬 경로가 해제된 것을 확인한 뒤 기존 모터 노드를 복구한다. 물리 비상 정지는 현장의 독립 차단 수단을 사용한다.

## 모터 전환 및 무주행 확인

`robot_control/motor_session.py`는 기존 모터의 실행 인수·환경·작업 경로를 권한 0600의 `restore.json`에 기록하고, 종료 → 포트 해제 → 이전 endpoint 소멸 → 전용 모터 초기화 → 피드백 확인 → 종료 → 기존 모터 복구를 수행한다. 기존 launch나 서비스를 변경하거나 종료하지 않는다. 자동 재시작으로 포트를 다시 점유하면 전환을 거부한다. 강제 종료·재시도 루프는 사용하지 않는다.

```bash
python3 -B -m person_following.robot_control.motor_session \
  --profile "$PROFILE" --stock-pid CURRENT_VENDOR_PID \
  --log-dir /home/pinky/person_following/logs/motor-session-UNIQUE \
  --hardware-approved
```

이 명령은 **무주행 검증 전용**이다. 전용 모터를 `--no-motion`으로 실행하여 모든 비영점 입력을 거부한다. 최종 모터 입력에 Nav2·teleop·추종 발행자가 있으면 기존 모터 종료 전에 중단한다. 실행 중 다른 작업자가 명령 발행자를 시작하면 안 된다. 복구 시 발행자가 나타나면 기존 모터를 자동으로 실행하지 않고 기록을 남긴다. 별도 승인 없이 Nav2나 서비스를 종료하지 않는다.

정상 판정은 네 항목을 분리한다.

- `/proc`의 PID와 시작 시각으로 프로세스를 식별하고 좀비를 제외한다.
- ROS endpoint는 시리얼 소유권과 별도로 확인한다. 잔류 endpoint를 임의 삭제하거나 ROS daemon을 재시작하지 않는다.
- 실제 장치의 열린 FD 소유자를 확인한다. 다른 사용자의 `/proc`가 읽히지 않으면 `sudo -n /usr/bin/fuser` 읽기 조회를 사용한다. 조회 권한이 없으면 안전하게 중단하며 소유권 확인 성공으로 기록하지 않는다.
- 전용 모터의 기존 피드백 읽기에 계측을 붙여 양쪽 속도·위치 읽기 성공과 신선도를 확인한다. 별도 프로세스에서 시리얼을 읽지 않는다. 복구한 공식 모터는 단독 포트 소유 및 유일한 공식 odom 발행자의 증가하는 최신 stamp를 확인한다. 이는 정상 통신 확인이며 실제 바퀴 구동 성공을 의미하지 않는다.

전용 모터는 장치 FD의 advisory lock과 Linux `TIOCEXCL`을 유지한다. vendor 포트 open 직후, 초기화 전에 다른 소유자가 없는지 재확인하고 배타 open을 설정한다. 외부의 특권 프로세스는 이를 우회할 수 있으므로 기존 자동 재시작/다른 운영자의 실행을 금지해야 한다. 초기화 중 예외에도 생성된 드라이버를 정리하고 포트를 닫는다. 기존 vendor 초기화·종료의 zero RPM과 torque 설정은 그대로 사용하므로 무주행 확인도 모터 초기화를 포함한다.

피드백 오류 또는 300ms 만료는 전용 경로의 비영점 명령을 차단하고 zero를 요청한다. 피드백 오류 후 자동 재개하지 않는다. 기존 명령 300ms Watchdog, 속도 상한, 전진·회전 분리와 LiDAR 기준은 유지한다. 프로세스 자체가 멈추면 소프트웨어 Watchdog도 실행되지 않으므로 물리 전원 차단 수단은 계속 필요하다.

전용 모터는 vendor 초기화 순서(토크 ON 후 1 s 뒤 Goal 0) 대신 `dxl_safety.py`의 순서를 따른다.
1. 토크를 끈 상태에서 두 모터의 다음 항목을 확인한다. 하나라도 실패하면 구동을 금지한다.
   - 모델 1200, 펌웨어 46 이상
   - Startup Configuration과 Drive Mode bit 3: 자동 토크가 꺼져 있는지 읽기 전용으로 확인한다.
   - 속도 모드
   - Goal Velocity 0(쓴 뒤 다시 읽어 확인)
2. 첫 executor tick에서 Bus Watchdog 100 ms(5)를 쓰고 다시 읽은 뒤에 토크를 켠다.

| 상황 | 동작 |
| --- | --- |
| 프로세스 강제 종료·응답 정지·직렬 단절 | 명령 패킷이 100 ms 끊기면 모터가 스스로 정지한다. |
| 프로세스가 살아 있고 상태 조회만 계속되는 경우 | Watchdog이 갱신되므로 정지하지 않는다. 300 ms 명령 lease와 무명령 회전 감지(0.3 s)가 막는다. |
| Watchdog 트립·값 변경, 상태 조회 실패, 무명령 회전, 피드백 오류 | 속도 0, 토크 OFF로 고정한다. 자동 해제와 자동 재출발은 하지 않는다. 다시 쓰려면 전용 모터를 새로 기동한다. |
| 정상 종료 | 토크 OFF, Bus Watchdog 0으로 되돌린다. |

기존 `pinky_bringup`은 수정하지 않았다. 따라서 기존 bringup에는 vendor 초기화 순서의 기동 위험이 남아 있다.

복구 실패 시 `restored.log`, `adapter.log`, `motor-health.json`, `restore.json`을 보존하고 실행을 금지한다. 기존 소스·서비스 수정 없이 원래 명령을 복원하며, 정상 확인에 실패한 복구 프로세스도 종료한다. `restore.json`에는 환경 정보가 있으므로 공유하거나 출력하지 않는다. 세 파일의 배포 전 백업은 이번 배포의 `logs/` 하위 백업 디렉터리에 보관한다.
