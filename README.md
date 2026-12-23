# FarmMate

**여러 대의 로봇이 스마트팜에서 운반, 작업자 추종, 순찰을 나눠 맡는 통합 운영 시스템**입니다. 관제 서버(FMS)가 작업을 배정하고, 로봇끼리 부딪히거나 길이 막히지 않게 경로를 조정합니다.

![로봇 여러 대가 테스트베드에서 동시에 작업하는 모습](Docs/images/multi_robot.gif)

- **팀:** 새싹 방범대 (7명)
- **기간:** 2026년 11~12월 (5주)
- **로봇:** Pinky Pro 4대 (이 프로젝트에서는 **Mate**라고 부릅니다)
- **테스트베드:** 300 × 275 cm (재배지, 창고, 충전소)

## 주요 기능

| 서비스 | 내용 |
|---|---|
| **물품 운반** | 작업자가 상차·하차 지점을 고르면 로봇이 선반에 도킹하고 물건을 나릅니다. |
| **작업자 추종** | 작업자가 부르면 찾아가 거리를 유지하며 따라갑니다. |
| **작물 순찰** | 재배지를 돌며 딸기의 숙성도와 병해를 검사하고 보고서를 만듭니다. |
| **현장 감시** | 팬·틸트 CCTV로 사람과 멧돼지를 탐지해 관리자에게 알립니다. |
| **환경 관리** | 온습도와 조도를 재고, 온도에 따라 지붕을 여닫습니다. |
| **통합 관제** | 로봇의 위치, 배터리, 작업을 한 화면에서 보고 관리합니다. |

![관제 화면에서 로봇 4대가 동시에 작업하는 모습](Docs/images/control_gui.gif)

## 시스템 구성

![시스템 구성도](Docs/images/architecture.png)

브라우저의 요청은 Web 서버를 거쳐 FM 서버로 갑니다. FM 서버는 로봇과 ROS 2로 통신하고, 영상 분석은 AI 서버에 맡깁니다. 관제 DB는 SQLite 파일입니다.

<img src="Docs/images/testbed.jpg" alt="재배지와 창고로 나뉜 테스트베드" width="560">

## 기술 스택

| 분야 | 기술 |
|---|---|
| **로봇** | ROS 2 Jazzy, Nav2, SLAM Toolbox, Pinky Pro (RPLIDAR C1, 카메라, IMU) |
| **관제** | Python, FastAPI, SQLite, A\*, CBS(MAPF), 헝가리안 알고리즘 |
| **화면** | HTML, CSS, JavaScript |
| **주행 AI** | YOLO11n-seg, ONNX Runtime |
| **추종 AI** | YOLO26n(NCNN), DEIMv2, Deep OC-SORT, OSNet |
| **작물 검사 AI** | YOLO26n, BoT-SORT, YOLO26n-cls, ResNet50, TensorRT |
| **CCTV** | YOLOE, ESP32, micro-ROS |
| **재배지 장치** | ESP32, micro-ROS, DHT11, CdS, LCD, 서보모터 |
| **시뮬레이션** | Gazebo, MuJoCo |
| **배포** | Docker, GitHub Actions |

## 역할 분담

| 이름 | 담당 |
|---|---|
| 강지우 | 정밀 도킹, 비전 주행 |
| 송승우 | 작업자 인식·추적 AI |
| 원지승 | 병해 인식 AI, 그래프 주행 |
| 위다인 | FMS, 관제 GUI |
| 유선혁 | 자율주행, 순찰 |
| 이준범 | 추종 주행, IO, 시뮬레이션 |
| 장윤호 | 작물 숙성도 AI, 하드웨어 |

## 핵심 기술

### 1. 다중 로봇 관제

작업 하나는 세 단계를 거쳐 로봇에게 전달됩니다.

1. **작업 배정:** 급한 작업(추종 > 상하차 > 순찰)부터, 배터리가 충분한 로봇 중 이동 거리의 합이 가장 작은 조합을 헝가리안 알고리즘으로 찾습니다. 오래 밀린 작업은 우선순위를 올립니다.
2. **경로 계획:** 지점 59개와 길 64개로 된 그래프에서 A\*로 길을 찾고, 로봇끼리 겹치면 CBS로 기다리거나 돌아가게 합니다.
3. **교통 관리:** 로봇은 앞의 지점을 예약해야 들어갈 수 있습니다. 서로 막히면 비용이 작은 로봇이 비켜 줍니다. 급한 작업을 맡은 로봇일수록 덜 양보합니다.

| 기다리기 | 돌아가기 |
|---|---|
| ![교차점에서 한 로봇이 기다리는 모습](Docs/images/cbs_wait.gif) | ![정면 충돌을 피해 한 로봇이 돌아가는 모습](Docs/images/cbs_detour.gif) |

### 2. 정밀 도킹과 좁은 길 주행

바구니 양옆 여유가 3.1 cm인데 지도 위치는 최대 5 cm까지 어긋났습니다. 그래서 선반과 충전소 앞에서는 지도 대신 **라이다로 벽과 V자 판을 직접 재며** 들어갑니다. 좁은 길은 카메라로 바닥을 분할해 가운데를 따라갑니다.

| 실물 시험 (12월 11~15일) | 성공 |
|---|---|
| 선반 진입 | 33 / 37 (89%) |
| 선반 이탈 | 26 / 26 (100%) |
| 충전 도킹 | 10 / 11 (91%) |

### 3. 작업자 추종

카메라로 등록한 대상을 찾아 방향과 거리를 구하고 따라갑니다. 놓치면 마지막 위치로 가서 좌우를 살피고, 통신이 끊기면 멈춥니다. 축소된 테스트베드에서는 작업자 대신 **인물 사진 카드**를 따라갑니다.

![호출한 로봇이 찾아와 사진 카드를 따라가는 모습](Docs/images/follow.gif)

실제 사람을 따라가는 모드는 옷차림을 비교해 같은 사람인지 확인합니다. 시험 영상 62프레임 중 52프레임에서 맞게 찾았고, 다른 사람으로 착각한 경우는 83프레임 중 0건이었습니다. 설정을 조정한 영상으로 잰 결과라, 새 영상에서는 다를 수 있습니다.

### 4. 딸기 검사

과실을 찾아 추적하고, 가장 잘 찍힌 사진만 골라 숙성도와 병해를 검사합니다. 확실하지 않으면 `UNKNOWN`으로 남깁니다.

- 검사할 영역을 사방으로 10% 넓혀 과실이 온전히 담긴 비율을 **68.7%에서 81.1%** 로 높였습니다.
- 대표 사진만 골라 검사해 병해 검사 횟수를 **177회에서 84회**로 줄였습니다.

![딸기의 숙성도 분포를 보여 주는 순찰 보고서](Docs/images/patrol_report.png)

## 문제 해결

| 문제 | 원인 | 해결 |
|---|---|---|
| 라이다 오른쪽 20~40° 구간이 거의 안 보임 | 튀어나온 LCD 커버가 가림 | 커버 위치 조정 후 유효 측정 비율 0.15% → 98.71% |
| 도킹 중 옆 칸을 목표로 착각 | 비켜서는 동안 라이다가 옆 칸을 인식 | 목표가 갑자기 크게 움직이면 그 측정값을 버림. 이후 옆 칸 진입 0건 |
| 충전기 앞에서 2~3 cm 일찍 멈춤 | 지도 좌표만 보고 후진 | V자 판까지의 거리를 라이다로 재며 정지 |

## 실행

### 로봇 없이 화면 보기

브라우저 안에서 가짜 로봇이 움직이는 모의 모드입니다. ROS 2가 없어도 됩니다.

```bash
git clone https://github.com/sesac-robotics/fms_repo_2.git
cd fms_repo_2
python3 -m venv .venv
.venv/bin/pip install fastapi "uvicorn[standard]" httpx

cd Servers/Web
MAP_DIR=../FM/map ../../.venv/bin/python server.py
```

브라우저에서 `http://localhost:8000/index.html#admin`을 열고, 아무 이름과 화면 아래에 적힌 관리자 키를 입력합니다. 주소에 `?server=1`이 붙으면 실제 서버에 연결하려고 하니 빼야 합니다.

### 실제 로봇과 실행하기

관제 PC에는 Ubuntu 24.04와 ROS 2 Jazzy가 필요합니다. Jazzy가 없다면 먼저 `docker build -t fms-jazzy Deploy/docker`로 Docker 이미지를 만듭니다.

```bash
# 1. 로봇마다: 충전소에 놓고 실행 (설치와 설정은 아래 로봇 문서 참고)
~/fms_repo_2/farmmate/start.sh

# 2. 관제 PC: 사용할 로봇 번호를 적어 실행
ROS_DOMAIN_ID=10 Servers/FM/fms.sh 1 2
```

화면 주소는 실행하면 터미널에 나옵니다. 외부에서 접속할 수 있는 곳에서는 `ADMIN_KEY` 환경 변수로 관리자 키를 꼭 바꾸세요.

## 저장소 구조

| 경로 | 내용 | 문서 |
|---|---|---|
| `Servers/FM/` | 관제 서버: 작업 배정, 경로 계획, 교통 관리 | [README](Servers/FM/README.md) |
| `Servers/Web/` | 웹 서버: 로그인, 화면 제공 | [README](Servers/Web/README.md) |
| `Servers/AI/follow/` | 사진 카드 추종 서버 | [README](Servers/AI/follow/README.md) |
| `GUI/` | 관리자와 작업자 화면 (전체 화면 캡처) | [README](GUI/README.md) |
| `Hardware/Mate/farmmate/` | 로봇 설치, 설정, 실행 | [README](Hardware/Mate/farmmate/README.md) |
| `Hardware/Mate/pinky_autonomy/` | 비전 주행, 도킹, 임무 실행 | [README](Hardware/Mate/pinky_autonomy/README.md) |
| `Hardware/Mate/person_following_v3/` | 작업자 추종 | [README](Hardware/Mate/person_following_v3/README.md) |
| `Hardware/Farm/farmmate_io/` | 온습도·조도 센서, LCD, 지붕 | [README](Hardware/Farm/farmmate_io/README.md) |
| `Shared/API/` | ROS 2 인터페이스 | [문서](Shared/API/ros_interface.md) |

일부 기능의 코드는 아직 `main`에 합쳐지지 않았습니다.

| 브랜치 | 내용 |
|---|---|
| [`feature/strawberry_edit`](https://github.com/sesac-robotics/fms_repo_2/tree/feature/strawberry_edit) | 딸기 검사 AI 서버 |
| [`feature/yoloe-ai-cctv`](https://github.com/sesac-robotics/fms_repo_2/tree/feature/yoloe-ai-cctv) | CCTV 탐지와 팬·틸트 제어 |
| [`deploy/mate`](https://github.com/sesac-robotics/fms_repo_2/tree/deploy/mate) | 로봇 배포용 (`Hardware/Mate`에서 자동 생성) |

## 한계

- 축소된 테스트베드에서 시험했습니다. 실제 농장에서는 검증하지 않았습니다.
- 바구니를 싣고 좁은 모퉁이 길(25 cm)에 들어간 실물 시험에서는 벽에 닿았습니다. 닿지 않고 끝까지 가는지는 아직 확인하지 못했습니다.
- 카메라를 이용한 장애물 회피는 실물에서 통과했지만, 반복 성공률은 재지 않았습니다.
- 지붕은 화면의 열기·닫기 버튼으로 실제 동작을 확인했습니다. 온도에 따른 자동 개폐는 가상 온도로만 시험했습니다.
- 딸기 검사 모델은 병해가 있는 실제 재배 환경에서 추가 검증이 필요합니다.

## 외부 코드

로봇의 기본 패키지는 [Pinky Pro](https://github.com/pinklab-art/pinky_pro), 라이다 드라이버는 [sllidar_ros2](https://github.com/Slamtec/sllidar_ros2)를 사용했습니다. 자세한 출처는 [THIRD_PARTY.md](Hardware/Mate/THIRD_PARTY.md)에 있습니다.
