# YOLOE-26 micro-ROS CCTV

별도 micro-ROS 버전입니다. 상위 폴더의 기존 시리얼 버전과 펌웨어는 유지합니다. ESP32는 GPIO19 PAN, GPIO18 TILT, USB `/dev/ttyUSB0` 115200. 카메라는 `/dev/video2`, 180도 회전입니다. 기기에 맞게 점검하세요.

YOLOE `wild pig`와 `person`을 탐지하고 3프레임 확인 후 한 대상을 추적합니다. CONF=0.15는 오탐 가능성이 있고 사람 탐지는 거수자 판별이 아닙니다. 객체 중심이 화면 중심에서 양 축 각각 20px 이내면 ALIGNED로 표시합니다. `~/ai_cctv/events`에 이미지와 JSONL을 저장하며 FMS 알림은 구현하지 않았습니다. 각도는 명령값이지 실측값이 아닙니다.

## 준비

- ROS 2 Jazzy, Jazzy micro-ROS Agent 및 rclpy, std_msgs가 필요합니다. Agent는 [공식 Jazzy 안내](https://github.com/micro-ROS/micro-ROS-Agent/tree/jazzy)에 따라 설치하고 해당 환경을 source합니다.
- ESP32 Dev Module, [micro_ros_arduino v2.0.8-jazzy](https://github.com/micro-ROS/micro_ros_arduino/tree/v2.0.8-jazzy)와 ESP32 Arduino 코어 2.0.2 조합으로 컴파일했습니다. Arduino IDE 또는 CLI에서 라이브러리를 설치하고 `pan_tilt_micro_ros/pan_tilt_micro_ros.ino`를 컴파일/업로드합니다. 기존 펌웨어가 교체됩니다.
- `~/ai_cctv/.venv`의 기존 YOLOE 환경과 `~/ai_cctv/yoloe-26s-seg.pt`를 사용합니다. `run_cctv.sh`는 이 위치에서 모델을 찾습니다. 라이브러리와 가중치는 별도 준비해야 합니다.
- 0.10초 이동 간격은 Python과 펌웨어 양쪽에 적용되어 있으므로 새 펌웨어를 업로드해야 합니다. 실제 속도는 추론 속도에 영향을 받습니다.

## 실행

agent와 다른 프로그램이 동일 USB 포트를 동시에 사용하지 않도록 합니다. 펌웨어 부팅 시 PWM은 꺼져 있으며 `c` 또는 자동 실행 시 90/90으로 이동합니다. 종료 시 PWM을 해제하며 2초 명령 중단 watchdog도 있습니다. 외부 전원 차단을 대신하지 않습니다.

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
