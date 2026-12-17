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

## 배선

두 보드 모두 ESP32 Dev Module(보드 인쇄 `D숫자` = GPIO 번호) 기준이다. 아래는 2026-12-14 로컬 시험에서 실제로 쓴 배선이다.

### ESP1 — 센서 보드 (온습도 + 조도)

센서값을 읽어서 노트북으로 보내기만 하는 보드. 펌웨어는 `firmware/sensor_esp`(배선만 볼 때는 `firmware/sensor_serial_check`).

**온습도: DHT11 모듈 (3핀)**

| DHT11 핀 | ESP1 연결 |
|---|---|
| VCC / + | 3.3V |
| GND / − | GND |
| OUT / DATA | D4 (GPIO 4) |

- 모듈형 DHT11은 DATA 풀업 저항이 기판에 있어서 저항을 따로 달지 않는다. 소자만 있는 4핀 DHT11이면 DATA와 3.3V 사이에 10 kΩ을 단다.
- 모듈마다 핀 순서가 다르니 기판에 인쇄된 글자(`+`, `−`, `S`/`OUT`)를 보고 꽂는다.
- 측정 범위 0~50 °C, 20~90 %RH, 1초보다 자주 읽으면 실패한다(펌웨어는 2.5초마다 읽음).

**조도: CdS 광센서 + 10 kΩ 저항 (분압)**

| 부품 | 다리 | ESP1 연결 |
|---|---|---|
| CdS | 한쪽 다리 | 3.3V |
| CdS | 다른 쪽 다리 | D34 (GPIO 34) **그리고** 10 kΩ 한쪽 |
| 10 kΩ | 나머지 다리 | GND |

```
3.3V ── CdS ──┬── D34 (ADC)
              └── 10kΩ ── GND
```

- 밝을수록 CdS 저항이 작아져 D34 전압이 올라간다 → 값이 커진다(0~4095).
- 값은 lux가 아니라 ADC 원시값이다. 보정하지 않았다.
- GPIO 34는 ADC1이라 Wi-Fi를 켜도 읽힌다. ADC2 핀(GPIO 0, 2, 4, 12~15, 25~27)은 Wi-Fi 사용 중 아날로그 입력이 안 된다.
- CdS 쪽은 반드시 **3.3V**에 연결한다. 5V를 넣으면 ESP 입력 한계를 넘는다.

### ESP2 — 출력 보드 (LCD)

노트북이 보낸 글자를 LCD에 띄우기만 하는 보드. 펌웨어는 `firmware/lcd_esp`.

**1602A 병렬 LCD (16핀, I2C 보드 없음, 4비트 모드)**

| LCD 핀 | 이름 | ESP2 연결 |
|---|---|---|
| 1 | VSS (GND) | GND |
| 2 | VDD | 5V (VIN) |
| 3 | V0 (명암) | 명암 분압 접점 (아래) |
| 4 | RS | D21 (GPIO 21) |
| 5 | RW | GND (쓰기 전용) |
| 6 | E | D22 (GPIO 22) |
| 7~10 | D0~D3 | 연결 안 함 |
| 11 | D4 | D23 (GPIO 23) |
| 12 | D5 | D27 (GPIO 27) |
| 13 | D6 | D32 (GPIO 32) |
| 14 | D7 | D33 (GPIO 33) |
| 15 | A (BLA, 백라이트 +) | 5V → 220 Ω → A |
| 16 | K (BLK, 백라이트 −) | GND |

**명암(V0) 회로** — 시험에서 화면이 정면에서 잘 보였던 값

```
5V ── 10kΩ ×3 (병렬) ──┬── V0
                        └── 220Ω ── GND
```

- 가변저항(B10K)으로 처음 잡았을 때는 비스듬히 봐야만 보였다. 위 고정 분압으로 바꾼 뒤 정면에서 보였다. 가변저항을 쓸 경우 양 끝을 5V·GND, 가운데를 V0에 연결하고 글자가 보일 때까지 돌린다.
- 백라이트용 220 Ω은 명암용 220 Ω과 별개다. 백라이트를 저항 없이 5V에 바로 물리지 않는다.
- RW를 GND에 묶어 LCD가 ESP 쪽으로 신호를 내보내지 않게 한다. 그래서 5V LCD에 3.3V 신호만 들어간다. 그래도 LCD 모듈 사양에서 3.3V 입력이 High로 인식되는지 확인한다.
- 전원을 켰는데 윗줄에 네모만 꽉 차 있으면 명암은 맞고 통신이 안 되는 상태다 → RS/E/D4~D7 배선을 확인한다.

### 공통 주의

- 5V 선이 ESP의 신호 핀(GPIO)에 닿지 않게 한다. 12-08 틸팅캠 오배선으로 ESP가 과열됐고, 이 IO 초기 배선 중에도 연기가 났다(부위·원인 미확인). 점검하지 않은 그때 부품은 다시 쓰지 않는다.
- 배선을 바꿀 때는 USB를 뽑은 상태에서 한다.
- 지붕 서보(ESP2의 D25 · D26)는 이번 범위가 아니다. 서보 전원은 ESP가 아닌 별도 5V에서 받고 GND만 공통으로 묶는다.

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
