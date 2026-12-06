# 23. 개선 구조 실기 검증 (Shadow Mode, 모터 없음)

작성 2026-12-06. 기준 `8ab41e0`, `3ebf906`, `5d18221`, `f52ea8d`, `68e58a7`에 Shadow 기록 두 커밋을 더했다.
- 승인 범위: 최신 코드 임시 배포, 읽기 전용 센서 수집, Shadow Mode, 모터 없는 Dry Run.
- 승인되지 않은 것: 운영 파일 변경, 미검증 Coverage의 실제 제어 적용, 자동 재개 정책 변경, 모터 명령, 주행.
- 결과 표는 시험 후 이 문서 §7에 채운다.

## 1. 배포와 출처

| 위치 | 내용 | 버전·해시(sha256 앞 16자) |
|---|---|---|
| unified-ai `58ec7a8` | AI가 LiDAR 없는 intent(`vision_following_intent`, `vision_decision_reason`)를 함께 보고. 배포 intent는 `lidar_role: gate` 그대로 | — |
| unified-ai `547720a` | `robot_node --shadow`: A 입력을 B·C·E 컨트롤러에 그대로 주고, A·D·E 권한을 모의 운영자로 계산해 기록 | — |
| live-monitor `e36e1d3`, `be4628b` | Shadow 행 2개, `local_lidar_reason` 전달 누락 수정, 검증 시나리오 4개 | — |
| Pinky `/tmp/pf-live-20261205/pkg2` | 기존 임시 `pkg` 복사본 + HEAD 파일 7개. `~/person_following`은 변경하지 않음 | control.yaml `97d44afce43ed6fb`, controller `9c14548c9fb276b0`, robot_node `46b846077d0b5544`, follow_state `821d95c033a277d0`, shadow `c4ae081eb94dda0a`, path_safety `9dc8862e05d69945`, scan `dd2193b41d7b151f` |
| 컨테이너 `/tmp/fms-dev/unified-ai-t4` (127.0.0.1:18868) | HEAD `547720a` 런타임. 장치 YAML은 t3에서 복사 | control.yaml `97d44afce43ed6fb`, mate1.dryrun.yaml `d85c2a3d8e13a1c0`, mate1.yaml `6e63d93539a59779`, mate1_calibration.yaml `7fbf93666c6683c1` |

- control.yaml은 이전 배포본과 `lidar_role: gate` 한 줄만 다르다. 안전 임계값은 같다(정지 1.0 m, 재개 1.1 m, corridor ±0.20 m, 6°, 5°/10°).
- 운영 AI 18766은 호출·재시작하지 않았다.

**모터 차단 확인(실측)**
- `--shadow`와 `--enable-motion`을 함께 주면 인자 단계에서 거부된다(Pinky에서 확인).
- path 규칙 컨트롤러는 `enable_motion=True`이면 생성 자체가 거부된다.
- Shadow 컨트롤러 B·C·E는 모두 `enable_motion=False`다.
- `ros2 node info /mate1/person_follow_controller`의 Publisher는 `/parameter_events`, `/rosout`뿐이다. `/mate1/cmd_vel*` 발행자는 Nav2·bringup만 있다.
- 로그의 `actual_command`는 항상 null, `armed`는 false다.

**자원(실측)**
- robot_node CPU: Shadow 포함 1코어의 33%(이전 28.6%).
- 기록 한 줄 약 2.3 kB.
- follow-input 응답 1,045 bytes(한도 4,096).

**자동 기동**
- Pinky `lock_watch.py`가 AI follow-input을 읽기 전용으로 조회한다(로봇 상태 헤더 없음).
- 운영자가 새 대상을 잠그면 그 `(track_id, generation)`으로 `robot_node --shadow`를 다시 띄운다. `--enable-motion` 경로는 없다.

## 2. Pinky 크기와 안전 Footprint

`robot_description`(실행 중인 robot_state_publisher)과 collision mesh를 읽기 전용으로 분석했다. 모두 **모델 값**이며 측량이 아니다.

| 항목 | URDF/mesh 값 (base_link 기준) | 의미 |
|---|---|---|
| base_link | 좌우 바퀴 축의 중점, 바닥 위 28 mm(바퀴 반지름) | 차동 구동이므로 **제자리 회전 중심**이다 |
| 구동 바퀴 | 중심 y = ±40.55 mm, 반지름 28 mm, 폭 14.5 mm → 바깥면 ±55 mm | 제품 폭 110 mm와 일치 |
| 차체 | x −74.5 ~ +38.7 mm, y −40.6 ~ +47.3 mm(좌우 비대칭), 카메라 하우징 앞끝 +40.1 mm | 회전 중심이 앞쪽에 치우쳐 있다(앞 약 40 mm, 뒤 약 75 mm) |
| 캐스터 | x ≈ −70 mm | 뒤쪽 지지점 |
| LiDAR | 회전 중심 x −17 mm, y 0, 바닥 위 125 mm. 180° 회전 장착 | 바닥 위 약 12 cm 이하 물체는 스캔 면 아래다 |
| 카메라 | x +35 mm, 바닥 위 65 mm | |
| 회전 스윕 반경 | 후방 모서리 hypot(74.5, 47.3) ≈ 88 mm | Shadow의 `rotation_observation`은 대칭 가정 81 mm를 쓴다. 회전은 계속 비활성이다 |

**모델과 현재 기준의 차이(변경하지 않음)**
- Nav2 footprint는 base_link 중심 ±0.06 m 정사각형이다. 모델 차체 뒤끝 −74.5 mm보다 15 mm 짧다(padding 10 mm 포함 시 5 mm).
- 정지 거리 1.0 m는 base_link 기준이다. 차체 앞면 기준으로는 약 0.96 m다.
- 몸체 폭 0.055 m(`body0.03`의 기준)는 바퀴 바깥면 모델 값과 같다.

**측량 요청 항목(자·캘리퍼, 바닥에 테이프 표시)**
1. 좌우 바퀴 바깥면 사이 폭. 바퀴 축 높이에서 잰다.
2. 바퀴 축 중심의 위치. 축 캡 중심을 바닥에 수직으로 표시한 뒤 차체 앞면까지, 뒷면까지 잰다.
3. 가장 넓은 곳의 폭과 그 앞뒤 위치. 스위치·커넥터·케이블 돌출을 포함하고, 특히 왼쪽(+y)을 확인한다.
4. 가장 뒤쪽 점(캐스터, 램프, 케이블)과 축 중심 사이 거리.
5. LiDAR 회전 중심의 축 중심 대비 앞뒤·좌우 오프셋과 바닥에서 스캔 창 중앙까지의 높이.
6. 카메라 렌즈 중심의 축 대비 앞뒤 위치와 높이.
7. 앞쪽 하단 돌출과 바닥 최저 높이.
8. 축 중심에서 가장 먼 차체 점까지의 거리. 이것이 회전 반경이다.

**안전 여유(후보, 승인 필요)**
- 측량 footprint + Nav2 padding 0.01 m + watchdog 300 ms 동안의 이동 거리(0.05 m/s에서 0.015 m, 0.10 m/s에서 0.035 m).
- corridor 0.10 m와 body 0.03 m는 계속 후보다.

## 3. 기존 원본 스캔: P2 근접 물체 구간의 나머지 0.7%

- P2(01:38:40–01:44:50, 3,705 스캔) 중 장애물 검사(front ≤ 1.0 m)로 정지한 스캔은 3,679개(99.3%)다. 나머지 26개(0.70%)를 하나씩 분류했다(`p2_rest.py`).

| 분류 | 스캔 | 내용 | 6° 규칙 | `c0.10+body0.03` |
|---|---|---|---|---|
| 구간 시작 1.4 s | 21 | 01:38:40.05–42.05. 물체가 다가오는 중(front 2.65 → 1.06 m). 아직 정지 거리 밖 | 통과 7, 실패 14 | 통과 20, 실패 1(1.059 m, 몸체 폭 0.049 m 미관측) |
| 물체가 잠시 경로 밖 | 3 | 01:39:11.3–11.5, front 1.45 m | 통과 | 통과 |
| 경로 대부분 무반환 | 2 | 01:40:16.66, 01:43:40.07. 미관측 0.20 m(corridor 전체), gap 89.5° | **정지(커버리지)** | **정지(커버리지)** |

- 1.0 m 안의 물체를 두 규칙이 놓친 경우는 없다.
- 마지막 2개는 장애물 검사가 반응하지 않은 스캔이다. 그래도 두 커버리지 규칙이 모두 정지시켰다. 이 유형은 "기존 규칙의 장애물 검사도 놓치는 경우"로 따로 기록한다.
- 새 규칙만 허용한 13개는 모두 front ≥ 1.13 m(재개 거리 이상)였다. 새 규칙이 기존보다 위험하게 허용한 사례는 P2에 없다.

## 4. pause_hold 값의 의미

| 값 | 의미 | 근거 | 적용 |
|---|---|---|---|
| `max_pause_s = 10.0` | 정상 일시정지(`hold`: bearing 5–10°, `rotation_disabled`: ≥ 10°, `distance_hold`)로 HOLD가 이어질 수 있는 최대 시간이다. 넘으면 `pause_timeout`으로 DISARMED가 되고 운영자 재시작이 필요하다 | 데이터 근거 없는 후보다. 작업자가 방향을 바꾸는 짧은 정지만 권한 유지로 덮고, 긴 정지는 재허가로 돌리는 상한이다. 이번 시험의 HOLD 지속 분포로 확인한다 | `pause_hold` 정책(D, E Shadow) |
| `resume_valid_ticks = 10` | 장애물로 HOLD된 뒤 자동 재개하려면 연속 10틱(50 ms 주기, 0.5 s) 동안 이동 후보 + front ≥ 1.1 m가 필요하다 | 깜빡임 한 번으로 재개하지 않도록 하는 최소 연속성 | `obstacle_auto_resume=True`일 때만. **어떤 정책에서도 꺼져 있다(Mock만)** |
| `lease_s = 30.0` | 운영자 start 후 30 s가 지난 권한은 장애물 HOLD에서 자동 재개할 수 없다(`authorization_lease_expired`) | 자동 재개를 운영자의 최근 명시 허가 안에서만 허용 | 위와 같음. Mock만 |

**전이(`pause_hold`)**
- FOLLOW → HOLD: 사유가 PAUSES일 때. 속도는 같은 틱에 0이다.
- HOLD → FOLLOW: 10 s 안에 컨트롤러 사유가 사라질 때(같은 대상·세대).
- HOLD → DISARMED: 10 s 초과(`pause_timeout`) 또는 대상·세대 불일치.
- FOLLOW·HOLD → FAULT·REACQUIRING·DISARMED: 즉시. 통신, 카메라·관측 만료, LiDAR 공급 장애, 대상 손실, 장애물·경로 미관측, 운영자 STOP이 모두 여기에 해당한다.

**요청한 초기 정책과의 대응**
- bearing 이탈 → HOLD: 구현됨.
- 거리 유지 정지 → HOLD: **미구현**. 대상 거리 추정이 없어(`target_distance_valid=false`) `distance_hold` 사유가 생기지 않는다.
- 통신 실패, 대상 손실, 카메라·관측 만료, LiDAR 공급 장애, 운영자 STOP → STOP + DISARM: 구현됨.
- 장애물·미관측 복구 후 자동 재개: 비활성. Mock과 Shadow에서만 계산한다.

## 5. 변형 정의(Shadow, 같은 입력)

| 변형 | AI intent | 로봇 로컬 커버리지 | 권한 |
|---|---|---|---|
| A | 배포(gate) | 6° 각도 | legacy |
| B | LiDAR 없는 intent(diagnostic과 같은 함수) | 6° 각도 | — |
| C | 배포(gate) | `c0.10+body0.03` | — |
| D | A의 후보 | A | pause_hold |
| E | LiDAR 없는 intent | `c0.10+body0.03` | pause_hold |

- 권한은 모의 운영자로 계산한다. 첫 이동 후보에서 start하고, 해제 후 다음 이동 후보에서 다시 start한다(`simulated_operator=true`).
- 로컬 장애물 검사(1.0/1.1 m)는 모든 변형에 공통이다.

## 6. 절차(모바일 모니터)

- 시나리오: `v1_static_shadow`(90 s) → `v2_dynamic_shadow`(160 s) → `v3_obstacle_rotation`(255 s) → `v4_stability_5min`(300 s).
- 수집: 원본 LaserScan과 intensities, TF(`raw-live2`), 카메라 관측과 대상 상태(AI 샘플러, 실험 기록), A–E 후보와 속도, STOP 사유, HOLD/DISARM(로봇 로그), 네트워크(Pinky·Windows 로거). 모두 같은 60분 창에서 기록한다.
- 지표: `live_metrics.py`. 시나리오·단계별로 계산하고, 단계 양끝 2 s는 제외한다. 전체와 네트워크 정상 구간을 따로 보고한다.

## 7. 결과 (2026-12-06 02:35:10–02:41:40 KST, 390 s)

**수행 범위**
- 대상 T5(세대 0)를 02:35:07에 잠갔다. 모니터 시나리오 Start는 누르지 않아 단계 표시가 없다.
- 구간은 데이터로 추정했다(대상 상태, bearing, front, odometry):
  - 정지: 02:35:10–02:37:40, 150 s, 약 2 m.
  - 사람 이동: 02:37:40–02:39:20, 100 s, bearing −8~+4°.
  - 접근·근접: 02:39:20–02:41:40, 140 s. 0.9 m에서 0.14–0.4 m까지 접근했고 대상은 대부분 LOST였다.
- **수행하지 않은 것**: 장애물 유형별 시험(상자·막대·검은 물체·가장자리·낮은 물체), 로봇 회전(odometry yaw 0° 고정), 5분 안정성, 몸체 측량.
- 수집량: 로봇 결정 13,711줄, 원본 스캔 12,270개(02:22–02:42, intensities·TF 포함), AI 샘플 1,559개, Pinky·Windows 네트워크 기록.
- 네트워크 정상 구간: 로봇 통신 장애가 있거나 Windows→Pinky ping이 2회 이상 연속 손실된 시점 ±2 s를 제외했다. 전체 시간의 82%가 남는다.
- Windows ping 손실은 4.2%, gateway 손실은 2.1%로, Windows 쪽 Wi-Fi가 주원인이다.

**FOLLOW 후보 비율(실측, 로봇 결정 줄 기준)**

| 구간 | A | B | C | D(권한) | E |
|---|---|---|---|---|---|
| 정지 150 s | 24.7% | 46.9% | 42.4% | 24.7% | **92.4%** |
| 정지, 네트워크 정상 | 25.0% | 47.4% | 43.2% | 25.0% | 92.9% |
| 사람 이동 100 s | 11.0% | 19.8% | 16.4% | 11.0% | 34.5% (권한 유지 58.8%, HOLD 24%) |
| 접근·근접 140 s | 1.9% | 3.8% | 2.8% | 1.9% | 6.5% (대부분 target_lost) |
| 전체 390 s | 13.2% | 24.8% | 21.8% | 13.2% | 47.3% |
| 전체, 네트워크 정상 | 15.2% | 28.7% | 25.3% | 15.2% | 54.5% |

- 이전 추정(0–160 s 재생)은 A 25.9, B 50.3, C 45.8, D 25.9, E 99.3%였다. 정지 구간 실측은 A·B·C와 거의 같다.
- E 실측은 92.4%로 추정보다 7%p 낮다.
  - E의 나머지는 LiDAR가 아니다. bearing hold 325줄, 카메라 만료 63줄, 통신 19줄이다.
  - E에서 LiDAR 사유로 정지한 경우는 정지 구간에 없었다.
- B와 C는 단독으로는 절반에 그친다. A의 정지는 AI LiDAR gate(`insufficient_lidar_coverage`, `stale_lidar`)와 로봇 6° 규칙(`local_path_unobserved`)이 따로 만든다. 그래서 둘 다 제거한 E에서만 크게 오른다.
- D는 A와 같다. A의 정지는 대부분 장애물 계열(`local_path_unobserved`)이어서 pause_hold에서도 disarm된다. pause_hold는 커버리지 깜빡임이 사라진 E에서만 효과가 있다.

**연속성과 전이(전체)**

| 지표 | A | B | C | E |
|---|---|---|---|---|
| 최장 연속 FOLLOW | 0.7 s | 0.9 s | 0.8 s | **25.9 s** |
| FOLLOW↔STOP 전이 | 806 | 949 | 1,046 | 161 |
| 모의 권한 해제(재start 필요) | 448 (A), 448 (D) | — | — | 102 (E) |
| 로컬 LiDAR 유효(각 규칙) | 55.9% | 55.9% | 94.4% | 94.4% |
| 카메라+LiDAR 동시 유효 | 53.8% | 53.8% | 91.0% | 91.0% |

- 정지 구간만 보면 로컬 LiDAR 유효는 6° 규칙 50.6%, path 규칙 100%다. 카메라 유효는 98.4%다.

**안전(실측)**
- 어떤 변형도 front ≤ 1.0 m에서 FOLLOW를 내지 않았다(4개 변형 모두 0줄).
- 대상 추적 중 front ≤ 1.0 m는 501줄이었다. 모든 변형이 STOP했다(`local_obstacle_detected`, A·B는 일부 `local_path_unobserved`, 카메라 만료).
- E만 FOLLOW이고 A는 STOP인 경우가 4,790줄 있었다.
  - A 사유: `local_path_unobserved` 3,180, `insufficient_lidar_coverage` 1,224, `stale_lidar` 377, `local_forward_hysteresis` 9.
  - 이때 corridor 미관측은 최대 0.069 m, 몸체 폭 미관측은 최대 0.029 m였다.
  - front는 최소 1.075 m, p05 1.81 m였다.
  - front < 1.1 m인 14줄은 A가 커버리지 실패로 들어간 히스테리시스 상태였던 시점이다. 1.0 m 안 장애물 정지는 공통이다.
- 통신 장애 1,091줄(2.4%): 모든 Shadow 후보가 STOP이었고, 모의 권한은 모두 FAULT였다.
- 카메라 무효 1,461줄, 대상 비추적 5,746줄: 모든 변형이 STOP이었다. E 권한은 REACQUIRING 또는 FAULT였다.
- 무허가 재개: A·D·E 모두 0이다.
- 장애물 HOLD 뒤 FOLLOW 복귀: 0이다(자동 재개 비활성).

**같은 원본 스캔의 기존·신규 커버리지(실측 12,270 스캔)**

| 구간 | 스캔 | 장애물 | 6° 규칙 | `c0.10+body0.03` | 신규만 허용 | 그중 장애물/ front<1.1 |
|---|---|---|---|---|---|---|
| 잠금 전(로봇 앞 약 0.25 m 물체) | 7,819 | 98.4% | 92.2% | 1.7% | 59 | 4 / 5 |
| 정지 | 1,501 | 0% | 50.4% | 100% | 744 | 0 / 0 |
| 사람 이동 | 1,001 | 0% | 51.5% | 98.0% | 474 | 0 / 0 |
| 접근·근접 | 1,403 | 81.9% | 63.6% | 17.6% | 54 | 2 / 6 |

- 신규만 허용한 스캔의 몸체 폭 미관측은 최대 0.029 m였다.
- 신규만 허용한 스캔 중 장애물이 있던 6개는 공통 장애물 검사로 정지한다.
- 근접 물체가 있을 때는 신규 규칙이 더 엄격했다(기존만 허용 7,135, 700, 24 스캔).
- 오프라인 `coverage_shadow`는 front에서 관측 길이를 자르지 않는다. 그래서 물체 뒤를 미관측으로 센다. 로봇 Shadow 컨트롤러는 자른다.

**합성 시험(실제 아님: 이번 스캔 21개를 편집)**
- 경로 중앙의 무반환 3–5 cm 물체(0.6, 1.0 m): 기존 규칙 2/21 허용, 신규 0/21. 이것은 기존 규칙도 놓치는 경우다.
- corridor 가장자리(y 0.17–0.20 m)의 무반환 3–8 cm 물체: 신규 3–5/21 허용, 기존 0–2/21. 이것이 **신규 규칙이 더 위험하게 허용하는 유형**이다(PF-23 그대로).
- 상자, 막대, corridor 안쪽 옆 상자: 두 규칙 모두 장애물 검사로 정지.

**§4 진단 모드 연속성(AI LiDAR 없는 intent)**
- 카메라 유효(AI): 96.5%. 무효 54샘플에서 vision intent는 `camera_unavailable` STOP이었다.
- 로봇 시계 표본: RTT p50 47, p95 85 ms. 표본 나이 p95 285 ms, 최대 299.9 ms(한도 300 ms에 근접).
- bearing: 추적 중 99.9% 유효. 카메라→base 변환이 계속 유효했다.
- logical target ID는 5로 유지됐고, tracker ID는 5 → 187 → 188로 바뀌었다(PF-14 동작). 이 중 복구 1회.
- lock generation은 0이었다. 로봇은 전 구간 (5, 0)에 묶였다.
- 관측 유효성: 대상 비추적 443샘플에서 vision intent는 `target_lost` STOP이었다.
- 통신 장애 시 STOP: 위 안전 항목 참고(1,091줄 전부 STOP·FAULT).
- gate intent가 STOP이고 vision intent가 FORWARD·HOLD·ROTATE인 샘플은 600/1,559(38%)였다. 이것이 AI LiDAR gate 비용이다.

**지연(전체 구간)**
- 로봇→AI follow-input: p50 25.9, p95 64.0, 최대 205 ms. AI 내부 처리는 2.7 ms.
- 폴링 간격: p50 51, p95 83, 최대 236 ms. 300 ms 초과 0회.
- 촬영→로봇 판단: p50 134, p95 209, 최대 466 ms.

**판정**
- 실측으로 확인된 것:
  - 정지 상태에서 E의 FOLLOW 후보는 92.4%로, A의 3.7배다.
  - 최장 연속 FOLLOW는 0.7 s에서 25.9 s로 늘었다.
  - 1 m 안 장애물 허용 0, 무허가 재개 0, 통신·카메라·대상 손실 시 전부 STOP이었다.
- FOLLOW 증가는 안전 증거가 아니다. 다음은 아직 실측되지 않았다:
  - 신규 규칙이 더 허용하는 가장자리 무반환 좁은 물체(합성에서만 확인);
  - 낮은 물체(스캔 면 125 mm 아래);
  - 로봇 회전;
  - 5분 연속 동작;
  - 실제 footprint.
- 따라서 E는 실제 제어에 적용하지 않는다. 남은 항목은 `v3_obstacle_rotation`, `v4_stability_5min`과 §2 측량이다.

**정리**
- 이번 검증에서 만든 프로세스를 종료했다: robot_node(`pkg2`), lock watcher, 스캔·네트워크 기록기, AI 샘플러, t4 AI(18868), t4 publisher.
- 운영 AI 18766, `~/person_following`, Pinky 카메라·bridge·ROS는 그대로다.
- 데이터는 컨테이너 `/tmp/fms-dev/unified-ai-t4/results/live-validation/`과 Pinky `/tmp/pf-live-20261205/`에 남겼다.
