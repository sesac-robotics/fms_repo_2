# dock — 라이다 후진 도킹 (V자 스테이션 · 선반 · 충전소)

로봇 뒤쪽 라이다 스캔에서 도킹 대상을 찾아(numpy만, URDF/TF 없이 라이다 좌표 그대로) 거리·옆 오차·각도를 구하고, 후진으로 들어갑니다. PC에서 실행하고 `/scan` + `/odom` → `/cmd_vel` 을 씁니다.

| 대상 `--target` | 무엇 | 인식 방법 |
| --- | --- | --- |
| `v` | V자 스테이션 (90°, 한 변 18cm, 높이 18cm) | V 꼭짓점 + 양쪽 변 직선 |
| `shelf` | 선반 (폭 30 × 깊이 15 × 높이 23cm, 라이다 높이에서 앞이 열림) | 뒤판 직선 + 옆판 한 쌍 → 중심축·앞면 |
| `charger` | 충전소 축소 V 4개 나란히 (한 변 12.5cm, 칸 폭 18.25cm) | V 인식 + 옆 오차가 가장 작은 V 선택 |

모든 명령은 이 폴더(`cd dock`)에서 실행합니다. 로봇 bringup이 떠 있고 PC와 `ROS_DOMAIN_ID`가 같아야 합니다.

## 사용법

| 하고 싶은 것 | 명령 |
| --- | --- |
| 선반 도킹 (확정값 기본) | `python3 dock.py --target shelf` |
| V자 도킹 | `python3 dock.py --target v` |
| 모의 실행 (계산만, 로봇 안 움직임) | 위 명령 뒤에 `--dry-run` — **처음엔 이것부터** |
| 오케스트레이터에서 부르는 원격 모드 | `python3 dock.py --target charger --remote` |
| 실시간 인식 확인·정확도 측정 | `python3 dock_live.py --target shelf` (`m` 키 = 30프레임 평균을 `<대상>_meas.csv`에) |
| 저장한 스캔으로 인식 시험 | `python3 dock_offline.py --target shelf scans/*_20261127_*.csv --rotate` |
| 스캔 확인·저장 | `python3 scan_check.py` (3/5/8 키 = d30/d50/d80 이름으로 30프레임 → `scans/`) |
| 대상별 옵션·기본값 보기 | `python3 dock.py --target shelf --help` |

키 (창을 클릭한 상태에서): Space = 도킹 시작 / 즉시 정지, q·Esc = 정지 후 종료 (Ctrl+C도 정지 후 종료).

### 상태
`IDLE`(대기) → 방향 오차가 25° 넘으면 `ROTATE`(제자리 회전) → `APPROACH`(대상 중심축을 따라 후진하며 옆·각도 보정, 0.03m/s) → `--d-gate` 에서 정렬 검사 → `FINAL`(0.015m/s, `--d-stop` 이 되거나 바퀴가 멈추면 `DONE`).
게이트에서 정렬이 안 됐으면 `BACKOFF`(`--d-backoff` 까지 앞으로 나와 다시) 최대 2번, 그래도 안 되면 `FAIL`.

### 안전
속도 상한 0.04m/s · 0.6rad/s. `/scan` 끊김(기본 0.4초), 대상 0.6초 놓침, 60초 초과, FINAL 최대 이동 거리 초과 시 정지.

### 부호
- `lat` + = 로봇이 대상 축보다 **로봇 기준 왼쪽**에 있음
- `yaw` − = 로봇이 위에서 볼 때 **반시계**로 돌아가 있음

## 파일

| 파일 | 내용 |
| --- | --- |
| `dock.py` | 도킹 노드 (키보드 모드 / `--remote` 모드) |
| `dock_live.py`, `dock_offline.py` | 실시간 확인, 오프라인 시험 |
| `dock_targets.py` | **대상별 기본값** (정지 거리, 겨냥점, 회전 이득, 옆 보정, 스캔 겹침 등) — 값 바꿀 때 여기만 |
| `dock_ctrl.py` | 제어 법칙 (접근·마지막 구간 명령 계산) |
| `vdock_core.py`, `sdock_core.py` | V 인식, 선반 인식 (numpy만) |
| `scan_geom.py` | 두 인식이 같이 쓰는 기하 함수 (점 변환, 덩어리, 직선 분할·피팅) |
| `dock_draw.py` | 화면 그리기, 스캔 CSV 읽기 |
| `scan_check.py` | 스캔 화면 확인·저장 |
| `odom_test.py` | 오도메트리 확인 (정해진 거리·각도 주행 후 줄자 값 입력 → `odom_test.csv`) |
| `vdock_*.py`, `sdock_dock/live/offline.py` | 예전 이름 호환용 (몇 줄짜리, 예전 명령 그대로 동작) |
| `backup/` | 수정 전 원본: `backup_20261127/`(V·선반 병합 전 9개), `backup_20261130/`(충전소 추가 전) |

### 기록
| 대상 | 회차 요약 | 프레임별 | 정확도 측정 |
| --- | --- | --- | --- |
| V | `vdock_runs.csv` | `vdock_trace/run_XX.csv` | `vdock_meas.csv` |
| 선반 | `sdock_runs.csv` | `sdock_trace/` | `sdock_meas.csv` |
| 충전소 | `cdock_runs.csv` (Gazebo) | `cdock_trace/` | |

`scans/`: `d30/d50/d80_날짜.csv` = 대상 축 위 30·50·80cm에서 저장한 스캔 (11-23 V1, 11-25 V2, 11-27 선반), `scan_20261127_101137.csv` = 선반 비스듬히.

## 확정 설정 (dock_targets.py)

| | V | 선반 | 충전소 |
| --- | --- | --- | --- |
| 정지 거리 `--d-stop` | 19.7cm (라이다–꼭짓점) | 6.3cm (라이다–앞면, 바구니가 선반 안) | 11cm (**Gazebo 로봇, 바구니 없음** — 실물은 약 21cm로 다시 정할 것) |
| 정렬 검사 `--d-gate` / 빠져나옴 `--d-backoff` | 33 / 50cm | 30 / 45cm | |
| 겨냥점 `--look` / 회전 이득 `--k-w` | 8cm / 1.5 | 15cm / 1.0 | |
| 옆 보정 `--lat-bias` | 0 | −0.7cm | |
| 정지 중 스캔 겹침 `--stack` | 1 | 10 | 1 |
| 마지막 구간 최대 이동 | 20cm | (d_gate − d_stop) + 5cm | 25cm |

빈 칸은 `--help` 로 확인. 공통: `--yaw-bias 2.9`(실물 라이다 장착 치우침).
Gazebo에서는 **`--yaw-bias 0 --scan-timeout 1.0`** (시뮬 라이다는 치우침이 없고, 시뮬 속도 흔들림에 0.4초 기준은 빡빡함).

로봇 치수(코드에 들어간 실측값): 라이다 중심 → 몸체 뒤 끝 6cm, → 바구니 뒤 끝 16cm, 몸체 폭 8cm(바퀴 포함 11cm).

## 원격 모드 (`--remote`, 오케스트레이터 `dock` 구간용)

- 창 없음. `/dock/enable`(Bool) 하트비트: False→True 로 바뀔 때 시작 요청(req 번호 +1) → WAIT(최대 1초 대상 찾기) → APPROACH…
- True가 1초 끊기면 FAIL(하트비트 끊김) — 그 뒤엔 False를 한 번 받아야 다음 요청을 받음. False를 받으면 FAIL(중지 요청)
- `/dock/status`(String): `<상태> req=<번호> run=<번호> dist=.. lat=.. yaw=.. | <메시지>`
- `/cmd_vel`은 도킹 중에만 보냄 (대기 중 0을 계속 보내면 Nav2·비전 주행 명령을 덮어씀)

## 충전소 인식 (`--target charger`)

- 옆 오차(|lateral|)가 가장 작은 V를 고름. |lat| 9cm 넘는 V는 버림(옆 칸 V를 고르느니 못 찾음)
- 도킹 중엔 고른 V 근처(6cm)만 추적, 직전 꼭짓점 22cm 안 점만 계산 (계산 평균 80→16ms)
- 각도 94±8°(90° V가 라이다에서 87~100°로 보임), 변 8~16cm, 정면 ±60°, 변 끝 점 2개 버림·직선 허용 4mm (끝에 붙은 옆 V·벽 점 때문에 각도가 치우치던 것 보정)
- `vdock_core.VParams`의 새 옵션(`pick`, `track_r`, `end_skip`, `max_lat`)은 기본값이 예전 동작 그대로 (`--target v` 결과 예전 코드와 600/600 동일)

## 검증 기록

- 11-27 V·선반 코드 병합: 저장 스캔 10개 × 회전 4방향 × 설정 조합 6170개 인식 결과가 병합 전과 바이트 단위로 같음. ROS 없이 폐루프(V 5, 선반 6 조건) 매 프레임 상태·명령·추정·기록 동일
- 선반 실물 17회(`sdock_runs.csv`): 확정값으로 옆 ±6cm 출발은 재시도 0~2회, 옆 −17.7cm + 각도 +33° 출발도 재시도 2회 후 DONE
- 충전소: Gazebo에서만 (`cdock_runs.csv` 4회, 4회째 DONE)
- 시뮬 시험 스크립트(`v_sim_eval.py --charger`, `dock_sim_test.py`, `dock_remote_test.py`)는 `~/pinky/sim_farm/dock`(이 저장소 밖)에 있고, 이 폴더 코드를 불러씀 (기본 `~/pinky_pro/dock`, 다른 곳이면 `DOCK_SRC=<이 dock 폴더 경로>`)

## 남은 과제

- 폴더 정리(12-01, `dock/`로 이동) 뒤 로봇에서 V 도킹 1회, 선반 도킹 1회 다시 확인
- 충전소: 실물 + 바구니 기준 `--d-stop` 다시 정하기
- 선반 60~80cm 출발 (열린 선반은 80cm에서 옆판 점이 적어 50cm 이하 출발 권장)
