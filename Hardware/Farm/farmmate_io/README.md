# Farmmate IO — 재배지 온습도·조도 센서, LCD, 지붕 서보 (micro-ROS)

재배지(딸기 비닐하우스)에 다는 IO 장치 폴더다. ESP32 세 대가 Wi-Fi로 PC의 micro-ROS agent에 붙고, 값은 ROS 2 토픽으로 오간다.
**ESP의 Agent 주소와 ROS 도메인을 맞춘 뒤** 서버 PC에서 `fms.sh`를 실행하면 IO 브리지도 함께 시작한다. Agent를 자동으로 띄우려면 Docker가 필요하다.

- 됨 (2026-12-19 main, PR #14): 온습도(DHT11) · 조도(CdS) → FM, FM 판단(온도 자동 · GUI 수동) → LCD 표시 + 지붕 서보 2개 개폐, ESP 자동 재접속, `fms.sh`에서 같이 켜기
- 지붕 기준: **27°C 이상 열림 / 26°C 이하 닫힘** (FM `Servers/FM/site_io.py` 기본값, `FM_CLIMATE`로 바꿈). 에어컨 · 히터는 LCD 표시만
- 확인: 2026-12-18 실물 3대, ROS 도메인 10. GUI 열기/닫기 → FM → 브리지 → 지붕 ESP 서보 동작

## 서버 PC에서 켜기

1. 깨끗한 작업 사본의 저장소 루트에서 최신 `main`을 받는다.

   ```
   git switch main && git pull --ff-only origin main
   ```

2. FMS 켜기 (로봇 번호는 그날 쓰는 것으로, 예: mate2)

   ```
   ROS_DOMAIN_ID=10 Servers/FM/fms.sh 2
   ```

   - 재배지 IO(`FARM_IO=1` 기본)도 같이 켜진다: micro-ROS agent(UDP 8888, Docker 이미지 `microros/micro-ros-agent:jazzy`) + 브리지
   - UDP 8888이 비어 있으면 Docker로 Agent를 시작한다. 포트가 이미 열려 있으면 런처는 재사용하므로, **실제 micro-ROS Agent가 그 포트를 사용 중인지** 확인한다. Docker를 쓰지 않으면 맞는 Agent를 미리 실행해 둔다.

3. Agent IP·포트·ROS 도메인이 맞는 ESP 3대(센서·LCD·지붕)에 전원을 넣는다. 보드가 연결될 때까지 기다린다.
4. LCD 윗줄의 온습도와 관리자 화면 모니터링 탭의 "재배지 1"을 확인한다. 지붕 버튼은 목표만 보낸다. **기본값은 서보 잠금**이라 실제 움직임은 지붕 전용 ESP에서 하드웨어 확인 뒤 잠금을 풀었을 때만 가능하다.

주의:
- **ESP는 정해진 IP의 agent에만 붙는다** (`farmmate_config.h`의 `FARM_AGENT_IP`·`FARM_AGENT_PORT`). 서버 PC가 바뀌면 해당 설정을 갱신한다. `FARM_DOMAIN_ID`와 서버의 `ROS_DOMAIN_ID`도 같아야 한다(팀 시연 기본 10).
- **서버는 같은 도메인(10)에 한 대만** 켠다. 두 대면 FM · 브리지가 둘이 되어 로봇 명령과 지붕 열림/닫힘이 섞인다 (12-18 시험 때 겪음)
- 서버 PC에서 `start_farm_io.sh`를 따로 켜지 않는다 (브리지가 둘이 됨). `start_farm_io.sh`는 FMS 없이 IO만 시험할 때 쓴다
- LCD가 "WAITING FOR PC"에서 안 벗어나면 Agent 접속과 브리지 실행을 둘 다 확인한다. 아래 [문제 해결](#문제-해결) 참고

## 서버 연결 검증

ROS 2 Jazzy 로컬 격리 환경에서 실제 FM 코드와 IO 브리지를 연결했다. 가상 온도 28°C에서 지붕 목표 100%, 26.5°C에서 유지, 25°C에서 0%와 LCD 갱신을 확인했다. 수동 우선과 센서 끊김 후 자동 지붕 명령 중단도 확인했다. 이 재검증에는 실물 ESP·서보나 관리자 웹 화면이 포함되지 않는다.

## 구성

```
ESP1 sensor_esp ── DHT11 · CdS ──▶ /farmmate/sensor/* ──┐                         ┌──▶ /farm1/status (FarmStatus) ──▶ FM
                                                         ├─ Wi-Fi UDP 8888 ─ agent ─ 브리지
ESP2 lcd_esp    ◀── /farmmate/display/lcd ───────────────┤                       └◀── /farm1/display_state (FarmDisplayState) ◀── FM
ESP3 roof_esp   ◀── /farmmate/roof/set_percent ──────────┘
```

- **ESP1 (입력)**: 2.5초마다 온도, 습도, 조도(원시값)를 발행만 한다. USB 시리얼(115200)에 Wi-Fi · agent 접속 과정과 측정값을 찍는다.
- **ESP2 (표시)**: 브리지가 보낸 두 줄 글자를 LCD에 띄운다.
- **ESP3 (지붕)**: `/farmmate/roof/set_percent`를 받고 지붕을 제어한다. `/farmmate/roof/output_percent`는 서보 목표값이지 실측 위치가 아니다.
- **브리지** `host/farmmate_bridge.py`: 센서값으로 LCD 두 줄을 만들어 1초마다 보낸다. `--enable-fms`면 센서값을 `FarmStatus`로 FM에 보내고, FM이 보낸 지붕 · 에어컨 · 히터 상태를 LCD 아랫줄에 넣는다.
- **ESP 자동 재접속**: agent가 ESP보다 늦게 켜지거나 재시작돼도 ESP가 1초마다 확인해서 스스로 다시 붙는다. EN 버튼을 누를 필요가 없다.

## 폴더

| 경로 | 내용 |
|---|---|
| `start_farm_io.sh` | agent + 브리지를 같이 켜는 스크립트. Ctrl+C로 둘 다 끈다 |
| `firmware/sensor_esp/` | ESP1: DHT11 · CdS 값을 ROS 2 토픽으로 발행 |
| `firmware/lcd_esp/` | ESP2: 1602 LCD 표시 |
| `firmware/roof_esp/` | ESP3: 지붕 명령 수신·서보 제어 |
| `firmware/sensor_serial_check/` | micro-ROS 없이 USB 시리얼로만 센서값을 찍는 배선 확인용 스케치 (115200 baud) |
| `firmware/*/farmmate_config.example.h` | Wi-Fi · agent 주소 · 도메인 예시. `farmmate_config.h`로 복사해서 쓴다 |
| `host/farmmate_bridge.py` | 센서 ↔ LCD ↔ FM 브리지 (추정 PPFD · lux 계산 포함) |
| `host/sensor_monitor.py` | 센서값만 보여 주는 노트북 창(tkinter). 출력은 보내지 않는다 |
| (저장소) `Hardware/Mate/farmmate/src/farmmate_msgs/msg/FarmDisplayState.msg` | FM → IO 표시 상태 메시지. 인터페이스 문서 `Shared/API/ros_interface.md`의 FD |

## 배선

세 보드 모두 ESP32 Dev Module(보드 인쇄 `D숫자` = GPIO 번호) 기준이다. 아래는 2026-12-17 실물 시험에서 동작을 확인한 배선이다.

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
- 지붕 서보 2개는 지붕 전용 ESP3(`firmware/roof_esp`)에 단다: 서보1 신호 D25(문 왼쪽 끝), 서보2 신호 D26(문 오른쪽 끝). 두 서보가 문 한 짝의 양쪽 끝에 달려 같이 연다(안정적으로 열리게). SG90 기준.
  - 서보 전원은 ESP가 아닌 별도 5V에서 받고, 별도 전원 −와 ESP3 GND를 공통으로 묶는다. 전원이 약하면 움직일 때 ESP가 재부팅된다.
  - 두 서보는 마주 보고 달려서 각도는 반대로 돌고 문은 한 방향으로 움직인다: 지붕 0%(닫힘) → 100%(열림)일 때 서보1 90° → 150°, 서보2 150° → 90°.
  - 두 서보는 항상 같은 %로 같이 움직인다. 닫힘 각도를 맞춰 혼을 끼우고, 각도를 좁힐 때도 두 서보가 움직이는 폭은 같게 둔다(다르면 문이 비틀리고 서보가 서로 버틴다).
  - 안전 범위 90 ~ 150° (서보를 틀에 단단히 고정한 채 지붕이 열리는 범위): 펌웨어가 서보에 보내기 직전에 이 범위로 자르고, 설정 각도가 범위 밖이면 컴파일 오류가 난다 (`ROOF_SAFE_MIN_DEG` · `ROOF_SAFE_MAX_DEG`).
  - 움직임: `ROOF_STEP_PERCENT` 100 = 목표 각도로 한 번에 간다(지금 설정). 10이면 200ms마다 10%(6°)씩 나눠 간다. 잠금 `ROOF_MOTORS_ENABLED 0`이 기본이다.
  - 첫 명령을 받기 전에는 서보 신호를 내지 않고, 첫 명령에서 닫힘(0%)으로 먼저 간다. 그래서 지붕은 닫힌 위치에서 연결한다.
  - 명령: `/farmmate/roof/set_percent` (std_msgs/Int16, 0~100). 브리지(--enable-fms)가 FM의 지붕 상태(`/farm{N}/display_state`)를 받아 열림 → 100, 닫힘 → 0으로 1초마다 보낸다. FM이 끊기면 보내지 않아 지붕은 그 자리에 있다. 상태: `/farmmate/roof/output_percent` (보낸 목표 %, 명령 전 -1).
  - FM은 같은 도메인에 하나만 켠다. 둘이면 지붕 열림/닫힘이 섞인다(12-18 시험 때 겪음).

## 준비 (agent를 돌릴 PC, 처음 한 번)

1. ROS 2 Jazzy와 micro-ROS agent를 준비한다. agent는 `micro_ros_setup`으로 빌드한다. 빌드 대신 Docker가 있으면 `start_farm_io.sh`가 공식 이미지 `microros/micro-ros-agent:jazzy`로 띄운다.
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
   SSID · 비밀번호 · agent를 돌릴 PC의 Wi-Fi IP(`ip -4 addr`로 확인)를 채운다. FMS와 붙일 때는 FMS PC IP다(공유기에서 고정해 두기). Wi-Fi는 2.4 GHz여야 한다. `FARM_DOMAIN_ID`는 10 그대로 둔다(main의 FMS · 로봇과 같은 번호). `farmmate_config.h`는 `.gitignore`로 빠져 있으니 **비밀번호가 든 파일을 커밋하지 않는다**.
   실제 지붕은 `roof_esp`만 담당하며 기본은 잠금이다. 이전 `lcd_esp` 펌웨어를 사용하는 보드에 서보 설정이 남아 있다면 `ROOF_MOTORS_ENABLED=0`을 유지한다.

## 실행 순서

ROS 도메인은 main의 FMS(`fms.sh`) · 로봇과 같은 **10**을 쓴다. ESP의 도메인은 `farmmate_config.h`의 `FARM_DOMAIN_ID`로 정해지고, 스크립트 · 확인용 터미널은 `ROS_DOMAIN_ID=10`(스크립트 기본값)이다. 같은 Wi-Fi에서 FMS · 로봇이 돌고 있으면 서로 노드가 보이지만 토픽 이름이 겹치지 않아 동작에는 문제없다.

1. **[ESP1 · ESP2] 전원 넣기** — USB 전원이면 된다. 처음이거나 코드를 바꿨으면 먼저 업로드한다(보드를 하나씩 꽂고, 포트는 `arduino-cli board list`).
   ```bash
   arduino-cli compile --fqbn esp32:esp32:esp32 firmware/sensor_esp
   arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 firmware/sensor_esp
   ```
   ESP2는 `firmware/lcd_esp`로 같은 방법. LCD에 `CONNECTING WIFI` → `WAITING FOR PC`가 뜬다.
2. **[PC] IO 켜기** — 저장소 맨 위에서
   ```bash
   Hardware/Farm/farmmate_io/start_farm_io.sh
   ```
   - agent를 `~/micro_ros_ws`가 아닌 곳에 빌드했으면 `MICRO_ROS_WS=<그 폴더>`를 앞에 붙인다.
   - FMS 없이 센서 → LCD만 볼 때는 `FARM_IO_FMS=0`을 앞에 붙인다.
   - 몇 초 안에 ESP가 스스로 붙고(`session established` 두 번) LCD에 센서값이 뜬다. 끄기는 Ctrl+C.
3. **[PC] 확인** (필요할 때)
   ```bash
   source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=10
   ros2 node list          # /farmmate_sensor_esp, /farmmate_lcd_esp, /farmmate_io_bridge
   ros2 topic echo /farmmate/display/lcd
   ```
   `/farm1/status`를 보려면 스크립트가 빌드한 메시지를 먼저 불러온다: `source /tmp/farmmate_msgs_ws_io_$(id -u)/install/setup.bash`. 센서값만 창으로 보려면 `python3 host/sensor_monitor.py`.

터미널 두 개로 따로 켜도 된다: agent(`ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888`)와 브리지(`python3 host/farmmate_bridge.py`). 같은 포트로 agent를 두 번 켜면 `bind error`가 나니 하나만 켠다.

센서 배선만 먼저 확인할 때는 `sensor_serial_check`를 올리고 시리얼 모니터(115200)를 본다. agent나 브리지는 필요 없다.

## 문제 해결

| LCD · 증상 | 원인 | 할 일 |
|---|---|---|
| 화면 전체가 검게 꽉 참 | 명암(V0)이 너무 진함 | V0–GND 저항을 키우거나 가변저항으로 바꿔 옅어지는 쪽으로 맞춘다 |
| 윗줄에만 검은 네모 | LCD 초기화 실패: 신호선 배선이나 펌웨어 | RW(5번)→GND, D4~D7이 LCD **11~14번**(7~10번 아님), ESP 핀 D21·D22·D23·D27·D32·D33, GND 공통, 헤더 납땜을 확인. 이 보드에 `lcd_esp`가 올라가 있는지 확인 |
| `CONNECTING WIFI`에서 안 바뀜 | Wi-Fi 접속 실패 | SSID · 비밀번호, 2.4 GHz인지 확인 |
| `WAITING FOR PC`에서 안 바뀜 | agent에 못 붙음, 또는 붙었는데 브리지가 없음, 또는 agent가 막힘 | `fms.sh`(또는 `start_farm_io.sh`)가 켜져 있는지, `FARM_AGENT_IP`가 그 PC IP인지, 도메인이 10인지 확인. `ss -uln \| grep 8888`에서 Recv-Q가 계속 쌓이면 예전 agent가 막힌 것이다 (12-18): 그 agent를 끄고(`pgrep -af micro_ros_agent`로 찾아 `kill -9`) 다시 켠다 |
| 지붕이 GUI 버튼과 다르게 움직임 · 왔다 갔다 함 | 서버(FM)가 두 대 켜져 서로 다른 값을 보냄 | 같은 도메인에 `fms.sh`를 한 대만 켠다 (`ros2 node list`에 `/fm`이 둘이면 두 대) |
| `PC LINK LOST` | agent와 끊김, 또는 5초 넘게 LCD 글자를 못 받음 | agent · 브리지를 다시 켜면 스스로 다시 붙는다 |
| 윗줄 `--C --%` | ESP1 값이 8초 넘게 안 들어옴 | ESP1 전원 · 리셋, 시리얼 로그(115200)로 Wi-Fi · agent 접속 확인 |

ESP1 시리얼에 `Waiting for agent`가 반복되면 `FARM_AGENT_IP`가 노트북 IP와 같은지, 노트북 방화벽이 UDP 8888을 막는지 확인한다.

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
| `/farmmate/roof/set_percent`, `/farmmate/roof/output_percent` | `std_msgs/Int16` | 서보용 자리. ESP2에서 잠금, 브리지는 아직 안 씀 |
| `/farm1/status` | `farmmate_msgs/FarmStatus` | 브리지 → FM, 1초, Best Effort. 센서값이 모두 있을 때만 (`--enable-fms`) |
| `/farm1/display_state` | `farmmate_msgs/FarmDisplayState` | FM → 브리지, 1초, Reliable. 5초 넘게 없으면 LCD `?` (`--enable-fms`) |

DHT11 읽기에 실패한 주기에는 조도만 발행한다.

## FMS 연동: 할 일 나누기

2026-12-17 정리. 목표는 **ESP 전원만 넣어 두고 FMS PC에서 `fms.sh`를 켜면 IO도 같이 동작**하는 것이다.
메시지 형식은 IO 쪽(재배지 IO 담당)이 만들어 CCTV 쪽 메시지와 함께 구현하기로 했다.

### 이미 된 것 (IO, 이 브랜치)

| 항목 | 내용 |
|---|---|
| 메시지 | 센서 → FM은 main에 있던 `FarmStatus`(`/farm{N}/status`)를 그대로 쓴다. FM → IO 표시용 `FarmDisplayState`(`/farm{N}/display_state`)를 `farmmate_msgs`에 추가하고 `Shared/API/ros_interface.md`에 FD로 적었다 |
| 브리지 | `--enable-fms`: 1초마다 `FarmStatus` 발행(조도 = 추정 lux, `light_on` false, 서보 각도 0), `FarmDisplayState`를 받아 LCD 아랫줄에 표시 |
| ESP | 둘 다 자동 재접속. agent가 늦게 켜지거나 재시작돼도 스스로 붙는다 |
| 실행 | `start_farm_io.sh` 하나로 agent + 브리지. 메시지 빌드, agent(빌드한 것 또는 Docker), 끌 때 정리까지 한다 |

### IO 쪽 남은 일 (재배지 IO 담당)

1. **메시지 확정**: CCTV 메시지를 넣을 때 `FarmDisplayState`도 같이 다시 보고 확정한다. 바뀌면 브리지와 `ros_interface.md`를 같이 고친다.
2. **ESP를 FMS PC에 붙이기**: FMS PC IP를 공유기에서 고정한 뒤 두 ESP의 `FARM_AGENT_IP`를 그 IP로 바꿔 다시 올린다.
3. **지붕 서보 2개**: 기구와 분리해 각도 범위를 잡고 `ROOF_MOTORS_ENABLED`를 연다. FM의 `FarmCommand`(SERVO1 · SERVO2 각도)를 ESP2에 넘기는 방식과, `FarmStatus`의 서보 각도를 채우는 방식을 정한다.
4. **조도 보정**: PAR 측정기와 나란히 두고 `farmmate_bridge.py` 맨 위 상수를 맞춘다.

### FMS 쪽 할 일 (FMS 담당)

1. **`fms.sh`에서 IO 같이 켜기** — Jazzy가 깔린 PC(Docker 없이 바로 켜는 경우) 기준 제안. 서버들이 읽는 값을 `export`한 다음, 마지막 실행 부분(`if [ "${RUN_MODE:-auto}" != docker ] …`) 앞에 넣는다.
   ```bash
   # 재배지 IO (micro-ROS agent + 브리지). FARM_IO=0 이면 안 켬
   if [ "${FARM_IO:-1}" = 1 ] && [ -x Hardware/Farm/farmmate_io/start_farm_io.sh ]; then
     Hardware/Farm/farmmate_io/start_farm_io.sh & CLEAN+="kill $! 2>/dev/null; "
   fi
   ```
   FMS PC에 micro-ROS agent(빌드한 것이면 `MICRO_ROS_WS`, 아니면 Docker)가 있어야 한다. Jazzy 없이 Docker로 FMS를 켜는 PC는 브리지도 컨테이너 안에서 돌려야 해서 따로 정한다.
2. **FM이 센서값 받기**: `ros_driver.py`에서 `/farm{N}/status`(`FarmStatus`, Best Effort)를 구독한다. 3초 넘게 없으면 그 재배지는 끊김.
3. **웹에 보이기**: `/api/config`의 `farms`(예: `[{"id": 1, "name": "재배지 1"}]`)와 `/api/state`의 `farm`을 채운다. 관리자 화면(`admin.js`)이 쓰는 이름: `id`, `temp_c`, `humidity`, `illuminance`, `light_on`, `servo1_deg`, `servo2_deg`, `online`. `illuminance`는 보정 전 추정 lux다.
4. **판단해서 보내기**: 온도로 지붕 열림 · 에어컨 · 히터를 정해 `/farm{N}/display_state`(`FarmDisplayState`, Reliable)로 **1초마다** 보낸다. 에어컨과 히터는 동시에 ON이 아니다. 딸기 기준 온도(지붕 열고 닫는 온도, 에어컨 · 히터 켜고 끄는 온도)는 같이 정한다. 실제 에어컨 · 히터 장치는 없고 표시만 한다.
5. **서보 수동 조작** (서보 작업 때): `POST /api/farm/{id}/control`을 받으면 `/farm{N}/command`(`FarmCommand`)를 발행하고, 웹 서버(`server.py`)에도 이 경로를 FM으로 넘기는 줄을 추가한다.

### 같이 정할 것 (IO 담당 + FMS 담당)

| 정할 것 | 왜 필요한가 | 정해지면 |
|---|---|---|
| **FMS PC IP 고정** | ESP는 agent가 도는 PC의 IP로 접속한다. IP가 바뀌면 ESP가 못 붙는다 | 공유기에서 FMS PC에 IP 예약 → IO 담당이 두 ESP의 `FARM_AGENT_IP`를 바꿔 업로드 |
| **딸기 기준 온도** | FM이 지붕 열림 · 에어컨 · 히터를 판단할 기준. 열고 닫는(켜고 끄는) 온도를 따로 두어 기준값 근처에서 계속 바뀌지 않게 한다 | 지붕 열기 / 닫기, 에어컨 켜기 / 끄기, 히터 켜기 / 끄기 온도 6개 → FMS 담당이 FM 판단에 넣음 |
| **Docker로 FMS를 켜는 PC의 브리지 위치** | Jazzy가 없는 PC는 FMS가 컨테이너 안에서 돈다. 브리지는 ROS 2(rclpy)가 필요해서 `start_farm_io.sh`를 PC에서 그대로 못 돌린다 | 브리지를 FMS 컨테이너 안에서 같이 돌릴지, agent · 브리지만 Jazzy 깔린 다른 PC(예: IO 담당 노트북)에서 돌릴지 결정 |

### 붙여 보는 순서

1. FMS PC IP 고정 → ESP 두 대 `FARM_AGENT_IP` 변경 · 업로드 (IO)
2. `fms.sh`에 IO 켜기 추가 (FMS) → `fms.sh` 실행만으로 LCD에 센서값, `ros2 topic echo /farm1/status` 확인
3. FM 센서 수신 · 웹 표시 (FMS) → 관리자 화면에 온습도 · 조도
4. FM 판단 · `display_state` 발행 (FMS) → LCD 아랫줄 `ROOF:… AC/HT:…`
5. 지붕 서보 (IO + FMS)
