# Farmmate IO — 온습도·조도 센서와 LCD (micro-ROS)

재배지(비닐하우스)에 다는 IO 장치 중 **센서값 읽기와 LCD 표시**까지를 담은 폴더다.
ESP32 두 대가 Wi-Fi로 노트북의 micro-ROS agent에 붙고, 값은 ROS 2 토픽으로 오간다.

- 이번 범위: 온습도(DHT11), 조도(CdS), 1602 LCD 표시
- 범위 밖: 지붕 서보 2개(코드에 자리만 있고 잠금 상태), FMS 서버 연결, 에어컨·히터 판단

## 구성

```
ESP1 sensor_esp  ── DHT11 · CdS ──▶ /farmmate/sensor/*  ──┐
                                                           ├─ Wi-Fi UDP 8888 ─ [노트북] micro_ros_agent
ESP2 lcd_esp     ◀── /farmmate/display/lcd  ───────────────┘                    │
                                                              [노트북] farmmate_bridge.py (센서값 → LCD 글자)
```

- **ESP1 (입력)**: 2.5초마다 온도, 습도, 조도를 발행만 한다.
- **ESP2 (출력)**: 노트북이 보낸 두 줄 글자를 LCD에 띄운다. 5초 넘게 받지 못하면 `PC LINK LOST`를 띄운다.
- **노트북**: `farmmate_bridge.py`가 센서값을 받아 LCD용 글자를 1초마다 보낸다. 나중에는 이 자리를 FMS 서버가 맡는다.

## 폴더

| 경로 | 내용 |
|---|---|
| `firmware/sensor_serial_check/` | micro-ROS 없이 USB 시리얼로만 센서값을 찍는 배선 확인용 스케치 (115200 baud) |
| `firmware/sensor_esp/` | ESP1: DHT11 · CdS 값을 ROS 2 토픽으로 발행 |
| `firmware/lcd_esp/` | ESP2: `/farmmate/display/lcd` 글자를 1602 LCD에 표시 |
| `firmware/*/farmmate_config.example.h` | Wi-Fi · agent 주소 예시. `farmmate_config.h`로 복사해서 쓴다 |
| `host/farmmate_bridge.py` | 센서값 → LCD 글자 변환 노드 |
| `host/sensor_monitor.py` | 센서값만 보여 주는 노트북 창(tkinter). 출력은 보내지 않는다 |

## 배선 (ESP32 Dev Module 기준)

| 보드 | 부품 | ESP32 핀 |
|---|---|---|
| ESP1 | DHT11 DATA | GPIO 4 |
| ESP1 | CdS 분압 출력 | GPIO 34 (ADC1, Wi-Fi 켜도 읽힘) |
| ESP2 | LCD RS / E | GPIO 21 / 22 |
| ESP2 | LCD D4 / D5 / D6 / D7 | GPIO 23 / 27 / 32 / 33 |
| ESP2 | LCD RW | GND (쓰기 전용) |
| ESP2 | LCD V0 (명암) | 10 kΩ 가변저항 가운데 다리 |

- LCD는 I2C 보드 없는 병렬 1602이고 4비트 방식으로 쓴다.
- 조도는 lux가 아니라 ADC 원시값(0~4095)이다. CdS 분압은 보정하지 않았다.
- **주의**: 센서 · LCD 전원과 핀 배열은 실제 모듈 표기로 먼저 확인한다. 5V LCD에 3.3V 신호를 쓰므로 모듈 사양도 확인한다. +5V가 ESP 신호 핀에 닿으면 보드가 과열된다.

## 준비 (노트북, 처음 한 번)

1. ROS 2 Jazzy와 micro-ROS agent를 준비한다. agent는 `micro_ros_setup`으로 빌드한다.
   ```bash
   mkdir -p ~/micro_ros_ws/src && cd ~/micro_ros_ws
   git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
   source /opt/ros/jazzy/setup.bash
   rosdep install --from-paths src --ignore-src -y && colcon build && source install/local_setup.bash
   ros2 run micro_ros_setup create_agent_ws.sh && ros2 run micro_ros_setup build_agent.sh
   ```
2. Arduino 환경: **ESP32 코어 2.0.2** + **micro_ros_arduino 2.0.8-jazzy**(precompiled). 이 조합으로 세 스케치 컴파일을 확인했다. ESP32 코어 3.x는 확인하지 않았다.
3. 각 스케치 폴더에서 설정 파일을 만든다.
   ```bash
   cp farmmate_config.example.h farmmate_config.h
   ```
   SSID · 비밀번호 · 노트북 Wi-Fi IP를 채운다. `farmmate_config.h`는 `.gitignore`로 빠져 있으니 **비밀번호가 든 파일을 커밋하지 않는다**.
   `lcd_esp`의 `ROOF_MOTORS_ENABLED`는 `0` 그대로 둔다(서보 잠금).

## 실행 순서

FMS와 섞이지 않도록 로컬 시험은 `ROS_DOMAIN_ID=20`을 쓴다(FMS 기본은 10). agent, bridge, 확인 터미널을 모두 같은 번호로 맞춘다.

1. **[노트북] agent 켜기**
   ```bash
   source /opt/ros/jazzy/setup.bash && source ~/micro_ros_ws/install/local_setup.bash
   export ROS_DOMAIN_ID=20
   ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
   ```
2. **[노트북] 업로드** — 보드를 하나씩 꽂고 올린다. 포트는 `arduino-cli board list`로 확인.
   ```bash
   arduino-cli compile --fqbn esp32:esp32:esp32 firmware/sensor_esp
   arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 firmware/sensor_esp
   ```
   ESP2는 `firmware/lcd_esp`로 같은 방법. agent를 먼저 켠 뒤 ESP를 부팅해야 붙는다. agent나 Wi-Fi를 재시작했으면 ESP도 리셋한다.
3. **[노트북] 센서값 확인**
   ```bash
   export ROS_DOMAIN_ID=20
   ros2 topic echo /farmmate/sensor/temperature_c
   ```
   또는 창으로 보기: `python3 host/sensor_monitor.py`
4. **[노트북] LCD 띄우기**
   ```bash
   source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=20
   python3 host/farmmate_bridge.py
   ```

센서 배선만 먼저 확인할 때는 2~4 대신 `sensor_serial_check`를 올리고 시리얼 모니터(115200)를 본다.

## LCD 화면

`farmmate_bridge.py`가 4초마다 두 화면을 번갈아 보낸다.

```
T:23.0C H:45%        ROOF:? AC:?
LIGHT RAW:1830       HEATER:?
```

- 오른쪽 화면의 지붕 · 에어컨 · 히터 상태는 FMS가 판단해서 보내 줄 값이다. 지금은 연결 전이라 `?`로 나온다.
- 온도나 습도가 8초 넘게 안 들어오면 `SENSOR ERROR`를 띄운다.
- 1602 LCD는 한글을 표시하지 못해 영문으로 쓴다.

## ROS 2 토픽

| 토픽 | 타입 | 방향 |
|---|---|---|
| `/farmmate/sensor/temperature_c` | `std_msgs/Float32` | ESP1 → 노트북 (best effort) |
| `/farmmate/sensor/humidity_percent` | `std_msgs/Float32` | ESP1 → 노트북 (best effort) |
| `/farmmate/sensor/light_raw` | `std_msgs/Float32` | ESP1 → 노트북 (best effort, 0~4095) |
| `/farmmate/display/lcd` | `std_msgs/String` | 노트북 → ESP2. 16자 + `\|` + 16자, 정확히 33자 |
| `/farmmate/roof/set_percent`, `/farmmate/roof/output_percent` | `std_msgs/Int16` | 서보용 자리. 이번 범위 밖, ESP에서 잠금 |

DHT11 읽기에 실패한 주기에는 조도만 발행한다.

## 다음 단계

- 지붕 서보 2개: 무부하로 각도 범위를 잡은 뒤 `ROOF_MOTORS_ENABLED`를 연다.
- FMS 연결: `farmmate_bridge.py --enable-fms`가 FMS용 메시지(`FarmIoStatus` 등)를 쓰도록 준비돼 있지만, 이 메시지는 아직 `farmmate_msgs`에 없다. FMS 담당과 메시지 정의와 도메인을 맞춘 뒤 진행한다.
