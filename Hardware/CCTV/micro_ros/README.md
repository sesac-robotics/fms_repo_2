# YOLOE-26 micro-ROS CCTV

별도 micro-ROS 버전입니다. 상위 폴더의 기존 시리얼 버전과 펌웨어는 유지합니다. ESP32는 GPIO19 PAN, GPIO18 TILT, USB `/dev/ttyUSB0` 115200. 카메라는 `/dev/video2`, 180도 회전입니다. 기기에 맞게 점검하세요.

YOLOE `wild pig`와 `person`을 탐지하고 3프레임 확인 후 한 대상을 추적합니다. CONF=0.15는 오탐 가능성이 있고 사람 탐지는 거수자 판별이 아닙니다. 객체 중심이 화면 중심에서 양 축 각각 20px 이내면 ALIGNED로 표시합니다. `~/ai_cctv/events`에 이미지와 JSONL을 저장하며 FMS 알림은 구현하지 않았습니다. 각도는 명령값이지 실측값이 아닙니다.

## 준비

- ROS 2 Jazzy, Jazzy micro-ROS Agent 및 rclpy, std_msgs가 필요합니다. Agent는 [공식 Jazzy 안내](https://github.com/micro-ROS/micro-ROS-Agent/tree/jazzy)에 따라 설치하고 해당 환경을 source합니다.
- ESP32 Dev Module, [micro_ros_arduino v2.0.8-jazzy](https://github.com/micro-ROS/micro_ros_arduino/tree/v2.0.8-jazzy)와 ESP32 Arduino 코어 2.0.2 조합으로 컴파일했습니다. Arduino IDE 또는 CLI에서 라이브러리를 설치하고 `pan_tilt_micro_ros/pan_tilt_micro_ros.ino`를 컴파일/업로드합니다. 기존 펌웨어가 교체됩니다.
- `~/ai_cctv/.venv`의 기존 YOLOE 환경과 `~/ai_cctv/yoloe-26s-seg.pt`를 사용합니다. `run_cctv.sh`는 이 위치에서 모델을 찾습니다. 라이브러리와 가중치는 별도 준비해야 합니다.
- 0.10초 이동 간격은 Python과 펌웨어 양쪽에 적용되어 있으므로 새 펌웨어를 업로드해야 합니다. 실제 속도는 추론 속도에 영향을 받습니다.

## 실행

agent와 다른 프로그램이 동일 USB 포트를 동시에 사용하지 않도록 합니다. 펌웨어 부팅 시 PWM은 꺼져 있으며 `c` 또는 자동 실행 시 30/130으로 이동합니다. 종료 시 PWM을 해제하며 2초 명령 중단 watchdog도 있습니다. 외부 전원 차단을 대신하지 않습니다.

터미널 A (설치한 Agent 환경을 먼저 source):

```bash
source /opt/ros/jazzy/setup.bash
# source <micro-ROS-Agent 설치 경로>/install/local_setup.bash
export ROS_DOMAIN_ID=0
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200 -v4
```

터미널 B (이 디렉터리에서):

```bash
./run_manual.sh  # c 활성화/중심, a 오른쪽, d 왼쪽, w 위, s 아래, x 정지, q 종료
./run_cctv.sh    # 수동 종료 후 실행; 중심 이동 및 자동 회전 시작
```

상태 확인: `source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=0; ros2 topic echo /cctv/pan_tilt/status`. 상태는 `[응답번호, PAN명령각, TILT명령각, 활성화, 사유]`. 명령 UInt32는 `(순번 << 8) | ASCII`이며 `h` heartbeat, `x` 정지, `c` 중심 활성화. 단일 컨트롤러만 사용하세요.

## 검증과 제한

펌웨어 컴파일, ROS 소프트웨어 peer, 사람 및 멧돼지 정지 이미지 추론을 확인했습니다. 사용자가 수동 모터 동작 및 사람 이벤트를 확인했습니다. 0.10초 속도 변경과 두 축 교대 추적의 실기 검증은 확인되지 않았습니다. 자동 정렬은 기구 한계 또는 검출 누락 시 실패할 수 있습니다. 모델 가중치, 툴체인, 이벤트 및 로그는 포함하지 않습니다.


## 2026-12-17 로컬 최신 소스 반영

로컬 `micro_ros_cctv`의 최신 Python 소스, 실행/빌드 스크립트와 ESP32 스케치를 반영했다. 위 검증 기록은 이전 버전의 이력이며, 이번 변경 전체가 장비 검증되었다는 뜻은 아니다.

- `run_sector_stable.sh`: 최신 구간 스캔/추적 버전 (`yoloe26_sector_stable.py`, `cctv_ros_transport_stable.py`), 이동 간격 0.15초.
- `run_sector_cctv.sh`: 구간 스캔 버전. `run_boar_test.sh`, `run_dual_cctv.sh`: 탐지 시험용 변형. 동시에 여러 제어기를 실행하지 않는다.
- **TILT 미해결**: 사용자가 자동 추적 중 상하 움직임이 작동하지 않는 것 같다고 보고했다. 원인은 확인되지 않았으며 수정 완료로 간주하지 않는다. 수동 `w`/`s`와 상태 배열 세 번째 값(TILT 명령각)을 비교해 Python 제어/통신과 배선/전원/서보 문제를 구분해야 한다. TILT 범위는 60–150도, 중심 90도이며 상태 각도는 실측값이 아니다.
- **PIR 미검증**: 현재 `pan_tilt_micro_ros.ino`에는 GPIO26 INPUT_PULLDOWN, 부팅 후 60초 대기, 200ms마다 `/cctv/pir/motion` (`std_msgs/Bool`, best effort) 발행 코드가 있다. 실제 센서/토픽/자동 추적 트리거 통합 동작은 확인되지 않았다. PIR 발행 구현만으로 CCTV 트리거 연동 완료를 의미하지 않는다.
- `ir_gpio_test/`와 `ir_rx_test/`는 GPIO27의 별도 IR 진단 스케치이며 PIR 연동 펌웨어가 아니다. IRremote 라이브러리는 별도 설치한다. 업로드하면 기존 CCTV 펌웨어를 교체하므로 시험 후 CCTV 펌웨어를 다시 업로드해야 한다.
- 이전 대화에서는 펌웨어 복구 업로드 성공이 보고되었지만, 실제 업로드된 바이너리와 현재 PIR 포함 소스의 일치 여부는 재확인되지 않았다.

### 빌드 스크립트 준비

툴체인, 외부 Agent 소스, 가상환경, 모델은 저장소에 포함하지 않는다. `arduino-cli.example.yaml`을 `arduino-cli.yaml`로 복사하고 자신의 절대 경로를 지정한다. ESP32 코어/라이브러리는 위 준비 절차에 따라 별도 설치한다.

`build_agent.sh`는 별도 준비한 `agent_ws/src/micro-ROS-Agent` 및 `agent_ws/src/micro_ros_msgs`를 공백 없는 작업 경로로 복사해 빌드한다. 기본 빌드/실행 경로는 `$HOME/cctv_jazzy_agent_ws`이며 `CCTV_AGENT_WS`로 변경할 수 있다. 빌드와 실행에 같은 값을 사용한다. ROS 2 Jazzy 및 colcon 의존성이 필요하다.

이번 반영에서는 정적 문법 및 변경 파일 검사를 수행한다. 실물 장치 제어, 새 펌웨어 업로드, PIR/tilt 통합 시험은 수행하지 않는다. 원본 보관본/중복 백업, 빌드 결과, toolchain, venv, 로그, 이벤트 이미지, 모델, 기기별 설정과 민감정보는 이번 커밋에서 제외한다.


## FMS 연동 참고

최신 main의 관련 서버 소스·통신 규격·지도 좌표는 [fms_reference/README.md](fms_reference/README.md)에 정리했다. 원본 기준 커밋과 파일 해시는 해당 폴더의 manifest에 있다. CCTV 영상 수신은 지원하지만 객체 탐지 이벤트 수신과 지도 구역 표시는 추가 구현이 필요하다.


## CCTV 전송·DB 저장 구현 (2026-12-17)

최신 안정화 버전에 영상 UDP 송출과 탐지 이벤트 HTTP 전송을 추가했다. [FMS_SETUP.md](FMS_SETUP.md)의 관제 수신기·설정·실행 절차를 따른다. `run_fms_cctv.sh`는 별도 `Servers/FM/cctv_events.py` 수신기와 연동해 CctvEvent 테이블에 기록한다. 주소 미설정 시 기존 독립 실행을 유지한다. 로컬 HTTP/UDP·임시 DB 통합 시험을 통과했으며 실제 PC 간 연결은 관제 주소 확정 후 검증해야 한다. 이전 문단의 “FMS 미구현”은 당시 상태 기록이며, 지도 구역 표시는 여전히 미구현이다.


## 기본 TILT 60° 변경 (2026-12-17)

기본/중심 명령 `c`는 PAN 90°, TILT 60°로 이동한다. 스캔 복귀 TILT도 60°로 맞췄고 Python과 MCU의 TILT 허용 범위를 60–110°로 통일했다. 최소 확장으로 기본값이 하한에 있으므로 60°에서 `w`는 더 움직이지 않으며 `s`는 각도를 증가시킨다. 이는 명령 각도이며 물리 방향/실측 각도를 보장하지 않는다.

**ESP32 펌웨어를 다시 빌드·업로드해야 적용된다.** Python만 바꾸고 이전 MCU 펌웨어를 사용하면 `c`가 여전히 90°로 이동한다. 자동 CCTV, 수동 제어, Agent를 종료하고 `build_firmware.sh`로 빌드한 다음 `build/esp32`를 업로드한다. 펌웨어 업로드 전후 모든 축은 PWM OFF 상태로 시작하고, `c` 또는 자동 CCTV 실행 시 새 기본 각도로 이동한다.


## 아래를 바라보도록 기본 TILT 120°로 정정 (2026-12-17)

현재 제어 방향은 `w`=TILT 감소/위, `s`=TILT 증가/아래다. 카메라가 아래를 보도록 기본값과 스캔 복귀 각도를 **PAN 90° / TILT 120°**로 정정했다. 앞선 60° 설정은 숫자를 낮춘 것으로 사용자가 원한 아래 방향과 반대였다. 사용자 요청에 맞춰 범위는 60–120°로 확장했다. 120°는 우선 시험할 명령각이며 실제 설치 각도를 측정한 값은 아니다. 화면을 보며 수동 `w`/`s`로 필요한 자세를 확인한다.

새 펌웨어 빌드·업로드가 필요하다. 아직 업로드하지 않은 MCU는 기존 기본값을 사용하므로 실제 장비 적용 완료로 간주하지 않는다. 위 60° 변경 문단은 변경 이력이다.


## 설치 범위에 맞춘 PAN 구간 순찰 (2026-12-17)

현재 기본 위치는 **PAN 30° / TILT 120°**다. MCU와 Python의 PAN 운용 범위를 **30–120°**로 맞춰 설치 위치의 최대 120°를 넘는 명령을 제한했다. `c`도 30°/120°로 이동한다. 위 기본 PAN 90° 기록은 이전 설정이다.

`run_sector_stable.sh` / `run_fms_cctv.sh`와 `run_sector_cctv.sh`는 **30°에서 10초 → 65°에서 10초 → 120°에서 10초 → 30°로 복귀**를 반복한다. 목표 명령각에 도착한 것을 확인한 뒤 10초를 세며 이동 시간은 포함하지 않는다. 기존 추가 0.5초 안정화 대기는 제거했다. 실제 전환 시점은 프레임 처리와 제어 주기에 따라 약간 늦어질 수 있다. 탐지 시 기존 자동 추적을 우선하며 추적 중에는 순찰 대기를 중단하고 복귀 시 다시 센다. 구형 자동/시험 버전은 같은 범위 제한을 적용하지만 기존 연속 스캔 동작을 유지한다.

펌웨어를 다시 업로드하고 Agent/CCTV를 재시작해야 MCU의 기본 위치와 제한도 적용된다. 실물 설치 범위는 별도 확인이 필요하며 이번 변경에서 펌웨어를 자동 업로드하지 않는다.


## 기본 TILT 125° (2026-12-17 변경 이력)

기본 위치/`c`/스캔 복귀는 **PAN 30° / TILT 125°**로 변경했다. TILT 운용 범위는 Python·MCU 모두 **60–150°**다. PAN 범위 30–120°와 **30° 10초 → 65° 10초 → 120° 10초** 순찰은 유지한다. 위 120° 기본 TILT 설명은 이전 변경 이력이다. ESP32에 새 펌웨어를 업로드한 뒤 Agent와 CCTV를 재시작해야 실제 장비에 반영된다. 실물 125° 동작은 아직 검증하지 않았다.


## TILT 상한 150° (2026-12-17 변경 이력)

사용자 요청으로 TILT 최대 명령각을 Python·MCU 모두 **150°**로 늘렸다. 최소 60°, 기본/`c`/스캔 복귀는 **125°**를 유지한다. PAN은 기본 30°/상한 120°, 순찰은 30°·65°·120° 각 10초 그대로다. 수동 `s`는 150°까지 증가하고 그 이상 명령은 MCU에서 제한한다. 기존 125° 상한 설명은 이전 이력이다. 새 펌웨어 업로드가 필요하며 실물 장치의 150° 동작/기계적 여유는 미검증이다.


## 같은 노트북에서 임시 FMS 확인 (2026-12-18)

[노트북 시험 안내](LAPTOP_TEST.md)에 따라 `run_laptop_fms.sh`로 수신 화면을 열고, `run_laptop_cctv.sh`로 송신을 켠다. HTTP 18201/UDP 15000과 별도 시험 DB를 사용하며 운영 설정/DB와 구분한다.


## 탐지 화면 경고·로그+캡처 저장 (2026-12-18)

새 사람/멧돼지 탐지 경고와 선택형 경고음, 탐지 프레임·로그 연결 저장을 추가했다. 음성 안내는 사용하지 않는다. 노트북 화면에서 캡처 보기/로그+캡처 ZIP 저장을 제공한다. [노트북 안내](LAPTOP_TEST.md)를 따른다.


## 기본 TILT 130° (2026-12-18)

현재 기본 위치는 PAN 30° / TILT 130°다. `c`와 자동 순찰 복귀 시에도 TILT 130°를 사용한다. TILT 운용 범위는 60–150°다. ESP32에 다시 빌드한 펌웨어를 업로드한 뒤 실행한다.
