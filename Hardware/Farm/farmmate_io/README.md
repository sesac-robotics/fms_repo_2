# Farmmate IO — 온습도·조도 센서와 LCD (micro-ROS)

재배지(비닐하우스)에 다는 IO 장치 중 **센서값 읽기와 LCD 표시**까지를 담은 폴더다.
ESP32 두 대가 Wi-Fi로 노트북의 micro-ROS agent에 붙고, 값은 ROS 2 토픽으로 오간다.

- 이번 범위: 온습도(DHT11), 조도(CdS), 1602 LCD 표시
- 범위 밖: 지붕 서보 2개(코드에 자리만 있고 잠금 상태), FMS 서버 연결, 지붕·에어컨·히터 판단
- 확인: 2026-12-17 ESP1·ESP2 실물로 센서값 수신과 LCD 표시까지 확인했다(ROS 도메인 10, FM 서버는 켜지 않음)

## 구성

```
ESP1 sensor_esp  ── DHT11 · CdS ──▶ /farmmate/sensor/*  ──┐
                                                           ├─ Wi-Fi UDP 8888 ─ [노트북] micro_ros_agent
ESP2 lcd_esp     ◀── /farmmate/display/lcd  ───────────────┘                    │
                                                              [노트북] farmmate_bridge.py (센서값 → LCD 글자)
```

- **ESP1 (입력)**: 2.5초마다 온도, 습도, 조도를 발행만 한다. USB 시리얼(115200)에 Wi-Fi · agent 접속 과정과 측정값을 찍는다.
- **ESP2 (출력)**: 노트북이 보낸 두 줄 글자를 LCD에 띄운다. 5초 넘게 받지 못하면 `PC LINK LOST`를 띄운다.
- **노트북**: `farmmate_bridge.py`가 센서값을 받아 LCD용 두 줄 글자를 1초마다 보낸다. 지붕 · 에어컨 · 히터 상태는 나중에 FMS가 판단해서 브리지로 보내 주고, 브리지가 LCD 글자로 만든다.

## 폴더

| 경로 | 내용 |
|---|---|
| `firmware/sensor_serial_check/` | micro-ROS 없이 USB 시리얼로만 센서값을 찍는 배선 확인용 스케치 (115200 baud) |
| `firmware/sensor_esp/` | ESP1: DHT11 · CdS 값을 ROS 2 토픽으로 발행 |
| `firmware/lcd_esp/` | ESP2: `/farmmate/display/lcd` 글자를 1602 LCD에 표시 |
| `firmware/*/farmmate_config.example.h` | Wi-Fi · agent 주소 예시. `farmmate_config.h`로 복사해서 쓴다 |
| `host/farmmate_bridge.py` | 센서값 → LCD 두 줄 글자(추정 PPFD 포함) 변환 노드 |
| `host/sensor_monitor.py` | 센서값만 보여 주는 노트북 창(tkinter). 출력은 보내지 않는다 |

## 배선

두 보드 모두 ESP32 Dev Module(보드 인쇄 `D숫자` = GPIO 번호) 기준이다. 아래는 2026-12-17 실물 시험에서 동작을 확인한 배선이다.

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

**명암(V0) 회로: 고정저항 분압** (지금 보드에 꽂혀 있는 회로)

```
5V ── 10kΩ ×3 (병렬) ──┬── V0 (LCD 3번)
                        └── 220Ω ── GND
```

- 10 kΩ 세 개를 병렬로 묶어(약 3.3 kΩ) 5V와 V0 사이에, V0와 GND 사이에 저항 하나를 둔다. 아래쪽 저항 값은 12-14 기록 기준 220 Ω이다.
- 이 회로로 정면에서 글자가 잘 보이는 것을 확인했다.
- 글자가 너무 진하거나(검은 네모) 흐리면 10 kΩ 가변저항(B10K)으로 바꿔 맞출 수 있다. 양 끝은 5V와 GND, 가운데 다리를 V0에 연결하고 글자가 또렷해질 때까지 돌린다.
- 백라이트용 220 Ω은 명암용 220 Ω과 별개다. 백라이트를 저항 없이 5V에 바로 물리지 않는다.
- RW를 GND에 묶어 LCD가 ESP 쪽으로 신호를 내보내지 않게 한다. 그래서 5V LCD에 3.3V 신호만 들어간다. 그래도 LCD 모듈 사양에서 3.3V 입력이 High로 인식되는지 확인한다.
- 전원을 켰는데 윗줄에만 네모가 꽉 차 있으면 명암은 맞고 LCD 초기화가 안 된 상태다 → 아래 "문제 해결"을 본다.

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
   SSID · 비밀번호 · 노트북 Wi-Fi IP(`ip -4 addr`로 확인)를 채운다. Wi-Fi는 2.4 GHz여야 한다. `FARM_DOMAIN_ID`는 10 그대로 둔다(main의 FMS · 로봇과 같은 번호). `farmmate_config.h`는 `.gitignore`로 빠져 있으니 **비밀번호가 든 파일을 커밋하지 않는다**.
   `lcd_esp`의 `ROOF_MOTORS_ENABLED`는 `0` 그대로 둔다(서보 잠금).

## 실행 순서

ROS 도메인은 main의 FMS(`fms.sh`) · 로봇과 같은 **10**을 쓴다. ESP의 도메인은 `farmmate_config.h`의 `FARM_DOMAIN_ID`로 정해지고, 브리지와 확인용 터미널은 `ROS_DOMAIN_ID=10`으로 맞춘다. 같은 Wi-Fi에서 FMS · 로봇이 돌고 있으면 서로 노드가 보이지만 토픽 이름(`/farmmate/...`)이 겹치지 않아 동작에는 문제없다.

**터미널 두 개를 따로 띄워서 둘 다 켜 둔다.** agent 창에서 Ctrl+C를 누르면 ESP가 노트북과 끊긴다.

1. **[노트북 터미널 1] agent 켜기** (끄지 말고 둔다)
   ```bash
   source /opt/ros/jazzy/setup.bash && source ~/micro_ros_ws/install/local_setup.bash
   ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
   ```
   `running... | port: 8888`이 나오면 된다. 같은 포트로 agent를 하나 더 켜면 `bind error`가 나니 하나만 켠다.
2. **[노트북] 업로드** (처음 한 번, 코드를 바꿨을 때) — 보드를 하나씩 꽂고 올린다. 포트는 `arduino-cli board list`로 확인.
   ```bash
   arduino-cli compile --fqbn esp32:esp32:esp32 firmware/sensor_esp
   arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 firmware/sensor_esp
   ```
   ESP2는 `firmware/lcd_esp`로 같은 방법.
3. **[ESP1 · ESP2] EN(리셋) 버튼 누르기** — agent를 먼저 켠 뒤에 리셋해야 붙는다. 붙으면 agent 창에 `session established`가 찍힌다. agent나 Wi-Fi를 다시 켰을 때도 ESP를 리셋한다.
4. **[노트북 터미널 2] 브리지 켜기** (끄지 말고 둔다)
   ```bash
   source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=10
   python3 host/farmmate_bridge.py
   ```
   LCD가 `WAITING FOR PC`에서 센서값 화면으로 바뀐다.
5. **[노트북] 확인** (필요할 때)
   ```bash
   source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=10
   ros2 node list          # /farmmate_sensor_esp, /farmmate_lcd_esp, /farmmate_io_bridge
   ros2 topic echo /farmmate/display/lcd
   ```
   센서값만 창으로 보려면 `python3 host/sensor_monitor.py`.

센서 배선만 먼저 확인할 때는 `sensor_serial_check`를 올리고 시리얼 모니터(115200)를 본다. agent나 브리지는 필요 없다.

## 문제 해결

| LCD · 증상 | 원인 | 할 일 |
|---|---|---|
| 화면 전체가 검게 꽉 참 | 명암(V0)이 너무 진함 | V0–GND 저항을 키우거나 가변저항으로 바꿔 옅어지는 쪽으로 맞춘다 |
| 윗줄에만 검은 네모 | LCD 초기화 실패: 신호선 배선이나 펌웨어 | RW(5번)→GND, D4~D7이 LCD **11~14번**(7~10번 아님), ESP 핀 D21·D22·D23·D27·D32·D33, GND 공통, 헤더 납땜을 확인. 이 보드에 `lcd_esp`가 올라가 있는지 확인 |
| `ROS INIT ERROR` | ESP가 켜질 때 agent가 없었음 | 터미널 1에서 agent를 켜고 ESP를 리셋 |
| `WAITING FOR PC`에서 안 바뀜 | 브리지가 꺼져 있거나 도메인이 다름 | 터미널 2에서 브리지를 켠다. `ROS_DOMAIN_ID=10` 확인 |
| `PC LINK LOST` | 5초 넘게 LCD 글자를 못 받음 | agent와 브리지가 둘 다 켜져 있는지 확인 |
| 윗줄 `--C --%` | ESP1 값이 8초 넘게 안 들어옴 | ESP1 전원 · 리셋, 시리얼 로그(115200)로 Wi-Fi · agent 접속 확인 |

ESP1 시리얼에 `Agent unreachable`이 반복되면 `FARM_AGENT_IP`가 노트북 IP와 같은지, 노트북 방화벽이 UDP 8888을 막는지 확인한다.

## LCD 화면

두 줄을 항상 같이 띄운다(화면 전환 없음). 1602 LCD는 한글이 안 나와서 영문으로 쓴다.

```
26.1C 32% P3
ROOF:?   A/H:?
```

**윗줄: 온도, 습도, 조도(추정 PPFD)**
- 온도 °C, 습도 %, `P` 뒤는 PPFD(µmol/m²/s)다. 8초 넘게 안 들어온 값은 `--`로 나온다.
- 딸기 재배 기준(광합성, 하루 누적 광량 DLI)이 PPFD로 나와 있어서 PPFD로 표시한다.
- **보정하지 않은 추정값이다.** CdS 원시값 → 저항 → lux(GL5528 계열 가정: 10 lx에서 약 14 kΩ, 감마 0.7) → PPFD(햇빛 기준 54 lx = 1 µmol/m²/s) 순서로 계산한다. 실내 조명 아래에서는 한 자릿수, 한낮 햇빛에서는 1000~2000 정도가 나온다.
- 실제 농장 온실 제어기는 일사량(W/m²)이나 PAR 센서의 PPFD를 쓴다. PAR 측정기와 나란히 두고 맞추면 `farmmate_bridge.py` 맨 위 상수만 바꾸면 된다.

**아랫줄: 지붕, 에어컨 또는 히터**

| 표시 | 뜻 |
|---|---|
| `ROOF:ON` / `ROOF:OFF` / `ROOF:MOV` | 지붕 열림 / 닫힘 / 움직이는 중 |
| `AC:ON` | 에어컨 켜짐 |
| `HT:ON` | 히터 켜짐 |
| `A/H:OFF` | 에어컨 · 히터 둘 다 꺼짐 |
| `?` | FMS에서 받은 상태가 없음 |

- 에어컨과 히터는 같이 켜지지 않으므로 켜진 쪽 하나만 보여 준다.
- 이 상태는 FMS가 판단해서 보내 줄 값이다. FMS 연결 전인 지금은 `ROOF:?   A/H:?`로 나오는 게 정상이다. 실제 에어컨 · 히터는 없고 표시만 한다.

## ROS 2 토픽

| 토픽 | 타입 | 방향 |
|---|---|---|
| `/farmmate/sensor/temperature_c` | `std_msgs/Float32` | ESP1 → 노트북 (best effort) |
| `/farmmate/sensor/humidity_percent` | `std_msgs/Float32` | ESP1 → 노트북 (best effort) |
| `/farmmate/sensor/light_raw` | `std_msgs/Float32` | ESP1 → 노트북 (best effort, 0~4095) |
| `/farmmate/display/lcd` | `std_msgs/String` | 노트북 → ESP2. 16자 + `\|` + 16자, 정확히 33자. 길이가 다르면 ESP2가 무시한다 |
| `/farmmate/roof/set_percent`, `/farmmate/roof/output_percent` | `std_msgs/Int16` | 서보용 자리. 이번 범위 밖, ESP에서 잠금 |

DHT11 읽기에 실패한 주기에는 조도만 발행한다.

## 다음 단계

- 지붕 서보 2개: 무부하로 각도 범위를 잡은 뒤 `ROOF_MOTORS_ENABLED`를 연다.
- FMS 연결 (2026-12-17 방향 결정)
  - 센서값: 브리지가 main의 `FarmStatus`로 바꿔 `/farm1/status`에 1초마다 보낸다(조도는 추정 lux). 지금 `--enable-fms` 코드는 예전 초안 메시지(`FarmIoStatus` 등)를 쓰고 있어 이 방식으로 고쳐야 한다.
  - 지붕 · 에어컨 · 히터 표시: FM은 상태 값만 보내고 브리지가 LCD 글자를 만든다. 이를 위한 메시지(`FarmDisplayState`)를 FMS 담당과 정해 `farmmate_msgs`에 추가해야 한다.
  - 도메인은 이미 FMS와 같은 10이다.
