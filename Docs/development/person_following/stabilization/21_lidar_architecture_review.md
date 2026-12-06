# LiDAR 역할·안전 판단 구조 검토 (2026-12-06)

- **기준 코드**: `TA-PP/unified-ai` `6beef5d`(Pinky 배포본은 `5ea0fb2`와 동일하고 검증용 사본만 2파일이 다름).
- **로그**: `dry-steady1.jsonl`(robot 10,074건), `ai-steady1.jsonl`, `cov-steady1.jsonl`(45 s probe).
- **분석 도구**: `counterfactual.py`. Offline 분석이며 제어에 반영하지 않았다.

## Task 1. AI Server와 Pinky의 LiDAR 역할 (코드 기준)

| 항목 | 코드 경로 | 결론 |
|---|---|---|
| AI에 LiDAR를 보낸 최초 목적 | `c0d7131` 기준선의 `sensor_fusion/fusion.py`, `lidar.py`, `scan.py`(BridgeScans), `vision_safety.py`, `diagnostics.py`, `confidence_sweep.py` | 이유는 세 가지다. ① Camera-LiDAR 투영으로 대상 거리를 측정하고 시각 진단에 쓴다. ② 로봇 시계 표본(`robot_clock_ns`)을 얻는다. ③ 카메라→base 회전(TF)을 얻는다. 거리 기반 legacy 제어(`control.py controls`)의 입력이었다. 설계 문서에 별도 근거는 없다 |
| Camera-LiDAR Fusion 사용 여부 | `pipeline.py` `self.fusion.evaluate(...)` → `distance_m`, `fusion_reason`, `lidar_overlay`. `vision_safety.snapshot`은 `target_distance_m=None, target_distance_valid=False`를 반환 | **실행은 되지만 로봇 결정에는 쓰이지 않는다.** 모니터·진단과 legacy `control_status` 입력으로만 쓰인다 |
| legacy `control_status` | `control.py controls()` → `control_state/control_status/control_stop_reason`(ALIGN/REDUCE_DISTANCE/HOLD). `session.py` 380행에서 계산 | follow-input 필드에 포함되지 않는다. robot·API `following` 검사에서도 참조하지 않는다. **UI·진단 전용**이다 |
| vision_safety 생성·전달 | `session.py` 105–107(fusion이 있을 때 생성) → 388–392 `snapshot(...)` → 404–416 follow-input의 `following_intent`, `decision_reason`, `lidar_valid`, `camera_valid`, ages, `track_id` → robot `InputPoller` | AI가 LiDAR까지 포함한 intent(FORWARD/HOLD/ROTATE/STOP)를 만들어 보낸다 |
| 로컬 path_safety 역할 | `controller.receive_scan` → `path_geometry`(로컬 스캔, 같은 함수와 같은 임계값) → `coverage`, `front`, 히스테리시스 `blocked`, 360° `rotation_clear` | 로봇이 자기 스캔으로 같은 판단을 독립적으로 다시 계산한다 |
| 두 판단의 독립성 | AI: Pinky bridge가 보낸 **같은 `/mate1/scan`**의 사본을 같은 `path_geometry` 계열 식(`vision_safety.scan_geometry`)과 같은 `control.yaml` 값으로 계산 | **센서·알고리즘·임계값이 모두 같다.** 차이는 AI 사본이 더 오래됐고(나이 p50 235 ms vs 150 ms) 다른 스캔 시점을 본다는 것뿐이다. 독립적인 안전 정보가 아니다 |
| 중복 판단 | 위 두 경로가 AND로 결합된다 | 중복이다. 5분 기록에서 `C_ai_lidar_only` 20.3%: 로컬은 통과했는데 AI는 같은 커버리지를 다른 스캔에서 실패로 판정했다. 깜빡이는 신호를 서로 다른 두 시점에서 샘플링해 AND하면 가용률이 곱해진다(0.5 × 0.5 ≈ 0.26 = 관측 FOLLOW 25.9%) |
| AI LiDAR가 주는 추가 기능 | `fusion`(거리, 오버레이, rival), `vision_safety.rotation`(bridge TF로 계산한 카메라→base 회전. 없으면 bearing이 None), `buffer.ages`(bridge의 로봇 시계 표본. AI `camera_valid`가 여기에 의존) | 안전 판단 외에 **bearing 회전과 카메라 나이 계산**이 bridge에 의존한다. 이것이 실제 의존성이다 |
| AI `stale_lidar`가 추종을 막는 경로 | `vision_safety.snapshot`: `fresh_scan` = `ages(scan.stamp)` 상한 ≤ min(`max_scan_age_ms`, `lidar_timeout_ms`=300) → 거짓이면 `valid=False`, `safety_reason="stale_lidar"` → `intent="STOP"`, `reason=safety_reason` → follow-input `following_intent=STOP`, `decision_reason=stale_lidar` → `controller._decide` 184–186 → `Decision("stale_lidar")` | 로컬 검사(카메라·대상·로컬 LiDAR·장애물·bearing)를 모두 통과해도 이 줄에서 막힌다 |
| 로컬은 정상인데 AI 때문에 STOP하는 조건 | AI의 `stale_lidar`, `lidar_unavailable`, `insufficient_lidar_coverage`(다른 스캔), `obstacle_in_forward_path`/`forward_hysteresis`(AI 자체 히스테리시스 상태), `base_transform_unavailable`. 간접 경로: bridge 시계 표본이 없으면 AI `camera_valid=False` → `camera_unavailable` → 로봇 `camera_stale_or_invalid` | 5분 기록에서 직접 경로 1,429건(AI coverage 1,166 + stale 263, 0–160 s) |

**STOP 이후 재개 정책 (중요 발견)**
- `robot_node.py` 352–357: armed 상태에서 `proposed.reason`이 None이 아니면 **어떤 사유든** disarm한다(`hold`, 커버리지 깜빡임, `stale_lidar` 포함).
- `STOP_LATCH` 집합은 odometry 사유의 우선순위(329)에만 쓰인다. 이름과 달리 latch 범위를 정하지 않는다.
- 따라서 실제 운용에서는 첫 일시적 STOP 하나로 운영자 재허가가 필요하다. 이번 기록 기준으로 한 번 허가했을 때 연속 이동은 최대 약 1.1 s다.
- 이는 배포본 그대로의 동작이다(PF-10 편입분). 설계 의도는 문서에 없다.

## Task 2. 역할 분리 후보

**AI Server**
- Detection, Tracking, Re-ID, 논리 Target Lock(PF-14), bearing, 관측 유효성(`camera_valid`, `target_visible`, `bearing_valid`), capture timestamp, 서명, sequence, Target Lost.
- LiDAR 수신은 모니터·진단으로만 유지한다.

**Pinky**
- AI 관측 수신, 로컬 LiDAR, Odometry, TF, Follow Controller, 속도 후보, 장애물 안전, Watchdog, 운영자 허가, 모터.

| AI 측 기능 | 분리 후 처리 | 비고 |
|---|---|---|
| LiDAR 기반 intent STOP(`stale_lidar`, coverage, obstacle, hysteresis) | **제거 후보** (진단 표시만) | 로봇에 같은 판단이 더 신선한 데이터로 이미 있다 |
| bearing용 카메라→base 회전 | **유지, 단 런타임 bridge 의존 제거** | 정적 extrinsic(`mate1_calibration.yaml`, LiDAR 장착 TF)으로 고정 |
| AI `camera_valid`의 로봇 시계 표본 | **유지** | 로봇 시계 채널이 필요하다. bridge 대신 시계 전용 경량 endpoint를 두거나, bridge를 진단·시계용으로 유지 |
| 카메라 나이 최종 판단 | 로봇 쪽 유지 | 이미 Pinky 시계로 정확히 계산한다(`wall − capture_ns`). AI 쪽 판정은 관측 유효성 표시로 유지 |
| Fusion 거리, legacy `control_status` | 진단 유지 또는 제거 | 현재 로봇 제어에 쓰이지 않으므로 제거해도 제어 영향은 없다 |

**거리 제어에 미치는 영향**
- 현재 로봇은 작업자 거리를 제어하지 않는다. 정면 경로의 최근접 물체(작업자 포함)가 1.0 m 이하이면 정지하고, 1.1 m 이상이면 재개한다. 그래서 작업자 몸이 사실상 정지 기준이 되고 있다.
- 지시대로 전방 장애물 거리를 작업자 거리로 쓰지 않으려면, 거리 제어에 **대상 거리 측정이 따로 필요**하다.

**대상 거리 측정 대안**
- (a) **로봇 측 대상 거리 (권장)**: AI가 bearing과 bbox 각폭을 보낸다. Pinky가 자기 최신 스캔에서 그 각도 범위의 군집 거리를 찾는다. 신선하고 AI LiDAR가 필요 없다.
  - 장애물 판단과 분리한다. 대상 거리는 목표 거리 유지에만 쓰고, 정지는 계속 경로 장애물 판단을 따른다.
- (b) 단안 bbox 높이 추정: 정확도가 낮아 보조로만 쓴다.
- Fusion을 AI에서 없애면 모니터의 거리, 오버레이, rival 진단만 사라진다.

**로컬에서 유지하거나 보완할 것**
- 유지: 스캔 신선도(300 ms), TF 유효성, 경로 장애물 정지와 히스테리시스, 360° 회전 여유, odometry, watchdog.
- 보완:
  - 공급 유효성과 공간 관측성의 사유 분리(Task 5-2).
  - 대상 거리 측정(위 a).
  - AI 관측 계약의 sequence 단조성 검사. 현재는 시각과 서명만 본다.

## Task 3. 기존 로그 반사실 분석 (Offline)

**변형 정의**
- **A**: 기록된 실제 후보.
- **B**: 로봇 검사 순서를 그대로 재현하되 AI LiDAR 유래 STOP만 무시한 후보.
  - 유지한 로봇 검사: 링크, 명령 나이, 소스, 잠금, 재생, 카메라, 대상, 로컬 LiDAR 유효, 로컬 히스테리시스(로그의 coverage와 front로 재시뮬레이션), bearing.
  - AI intent는 컨트롤러가 이미 교차 검사하는 bearing 규칙(|b| ≤ 5°면 FORWARD)으로 대체했다.

| 0–160 s (링크 정상) | A 기존 | B 로컬 중심 |
|---|---|---|
| FOLLOW 후보 비율 | 25.9% | 50.3% |
| Joint valid | 25.9% | 50.3% |
| 최장 연속 FOLLOW | 1.06 s | 1.18 s |
| FOLLOW↔STOP 전환 | 685 | 817 |
| STOP 비율 | 로컬 LiDAR 49.3%, AI coverage 19.9%, AI stale 4.5%, odom 0.3%, camera 0.2% | 로컬 LiDAR 49.3%, odom 0.3%, camera 0.2% |

| 0–300 s 전체 | A | B |
|---|---|---|
| FOLLOW 후보 비율 | 21.0% | 41.3% |
| 최장 연속 FOLLOW | 1.06 s | 1.18 s |
| 전환 | 982 | 1,192 |
| STOP 지속 | 로컬 118.6 s, 통신 64.1 s, AI coverage 44.6 s, AI stale 10.5 s, camera 2.5 s | 로컬 118.6 s, 통신 64.1 s, camera 2.5 s |

**범주별 비율 (전체 기록 대비, 0–300 s)**

| 범주 | 비율 |
|---|---|
| F 링크·카메라·odom | 16.1% |
| C AI LiDAR만 | 20.3% (AI coverage 1,166, stale 263 — 0–160 s 건수) |
| D 로컬 coverage만 | 16.3% |
| E 둘 다 | 26.3% |
| FOLLOW | 21.0% |

- 로컬 실패는 전부 coverage였다. 장애물·히스테리시스로 인한 실패는 0이었다.

**해석**
- AI LiDAR를 빼면 후보가 약 2배가 된다. 그래도 로컬 coverage 깜빡임 때문에 최장 연속은 1.2 s에 그치고 전환은 오히려 늘어난다.
- 따라서 **AI LiDAR 제거만으로는 운용 가능한 상태가 되지 않는다.** 근본 원인은 coverage 판정 구조(Task 4)와 "모든 STOP이 disarm"인 재개 정책이다.
- B가 더 많이 따른다는 사실 자체가 안전하다는 근거는 아니다. B에서 무시한 AI 판단은 같은 센서의 더 오래된 사본이었으므로 잃는 독립 정보는 없다. 다만 AI 쪽 구현이 로봇 쪽 버그를 잡는 "소프트웨어 이중화" 가치는 사라진다(두 구현은 같은 식이다).

## Task 4. Coverage 근본 원인

**6.0° 기준의 출처**
- 기준선 `c0d7131`의 AI `vision_safety.py`와 `control.yaml`에서 처음 등장한다. 이후 로봇 `path_safety.py`로 같은 식이 복사됐다.
- 참조 저장소, 결과, 문서 어디에도 설계·실험 근거가 없다.
- 추정: 6°는 재개 거리 1.1 m에서 약 0.115 m 폭이다. "약 0.1 m 물체를 놓치지 않는 각 간격"으로 정한 값으로 보인다. 근거 미확인.

**센서·드라이버 사실** (Pinky `sllidar_ros2/src/sllidar_node.cpp`, 실행 파라미터, bridge 실측)

| 항목 | 값 |
|---|---|
| 드라이버 설정 | `angle_compensate: true`, `scan_mode: DenseBoost` |
| angle_increment | 0.008739 rad = 0.5007°, 720 bin |
| range_min / range_max | 0.05 m / 40.0 m (드라이버가 scan mode의 max_distance를 그대로 넣은 값. 실내 유효 거리와 다름) |
| frame | `rplidar_link`. base 기준 x = −0.017 m, z = 0.097 m, yaw 180° |

**+Inf / −Inf / NaN의 의미**
- +Inf: 드라이버가 `dist == 0`이면 `+inf`를 넣는다(236–247행). angle compensation에서는 360×2 bin을 0으로 초기화한 뒤 거리가 0이 아닌 측정만 채운다(378–390행).
  - 따라서 **inf = 그 0.5° bin에 유효 측정이 하나도 없음**이다. 무반사(저반사·유리·경사면), 사거리 밖 열린 공간, 단순 빈 bin을 구분하지 않는다.
- −Inf, NaN: 이 드라이버는 만들지 않는다. 실측에서도 0이었다.
- intensities에 quality가 있지만 bridge는 전달하지 않는다. 로봇 로컬 메시지에는 있다.

**판정 식과 검사 범위**
- base 기준 방위로 ±90° 섹터 안의 유효 beam(유한, range_min ≤ r ≤ range_max)을 정렬한다. 경계 −90°와 +90°를 포함한 인접 간격 최대값이 6° 이하일 것을 요구한다.
- 추가 조건: `range_max` ≥ 1.1 m, 섹터 안에 `range_min` 미만 유한값 없음.
- 즉 **전방 반구 전체**의 관측 공백을 본다. 경로와의 관계는 고려하지 않는다.

**Footprint와 이동 영역**

| 항목 | 값 |
|---|---|
| 본체 | 110 × 120 mm |
| Nav2 footprint | ±0.06 m 정사각형, padding 0.01 |
| 회전 중심 | `base_link` 원점(바퀴축 x = 0) |
| 회전 반경 | 본체 반대각 약 0.081 m (사용자 지시값 0.09 m) |
| 전진 corridor | x > 0, \|y\| ≤ 0.20 m (본체 반폭 0.055 m + 여유 0.145 m) |
| 정지/재개 | 1.0 / 1.1 m |
| 회전 검사 | 360° 최소 거리 > 반경 (별도 경로) |

**이번 공백(+15°~+22°)과 경로의 관계** (LiDAR 원점 x = −0.017 기준 기하 계산)
- 이 광선들은 corridor 가장자리(y = 0.20)를 x = 0.48–0.73 m에서 벗어난다. 그 너머는 경로 밖이다(공백 가장자리 반사는 1.7 m와 1.2 m로 경로 밖).
- 본체 폭(\|y\| ≤ 0.055)과 겹치는 부분은 x ≤ 0.12–0.19 m의 아주 가까운 쐐기뿐이다.
- 따라서 공백 대부분은 **corridor의 측면 여유 띠와 경로 밖**에 있다. 그런데도 반구 전체 기준이라 전진 전체가 막혔다.
- 다만 경로와 일부 겹치는 미관측 쐐기가 있다. 그곳에 저반사 물체가 있으면 실제로 놓칠 수 있다. 완전히 무시해도 되는 공백은 아니다.

**상황 구분**

| 상황 | 현재 처리 | 바람직한 처리 |
|---|---|---|
| 센서 공급 장애(스캔 없음·지연·TF 없음) | `local_lidar_invalid` | 별도 사유(공급)로 STOP |
| 실제 측정 실패, 저반사, 열린 공간 | 모두 inf라서 구분 불가, 반구 gap에 합산 | 경로 안이면 미관측으로 STOP. 경로 밖이면 전진 판단에서 제외 |
| 경로 내 장애물(유한 반사) | `front` ≤ 1.0이면 STOP | 유지 |
| 경로 밖 반사 공백 | 전진 STOP (이번 사례) | 전진에는 무관. 회전 반경 안이면 회전만 STOP |

**ROS 2 기존 기능 비교**
- Nav2 Obstacle Layer(Pinky 설정: `inf_is_valid` 미지정 = false, `obstacle_max_range` 2.5, `raytrace_max_range` 3.0): inf는 표시도 비우기도 하지 않는다. 미관측 공간은 이전 상태로 남는다.
- Jazzy Collision Monitor: 정지·감속 polygon 안의 유효 점 수로 판단한다. 데이터가 오래되면(`source_timeout`) 정지한다. coverage는 요구하지 않는다(미관측 = 자유 공간). Pinky에서는 실행 중이 아니다.
- 비교: `path_safety`의 corridor 최근접 거리 정지는 Collision Monitor의 stop polygon과 같은 역할이다. coverage 요구는 ROS 기본 도구보다 **더 보수적인 추가 규칙**이다.
- 재사용 후보: Collision Monitor를 모터 직전 속도 필터로 둘 수 있다. 다만 전용 모터 경로(`exclusive_path`)와 명령 체인을 바꾸므로 별도 승인 대상이다. 지금은 참고만 한다.

## Task 5. 개선 후보 (모두 미적용, 승인 필요)

### 5-1. AI LiDAR를 차단 경로에서 진단으로 전환

- **기존 구조**: AI intent에 LiDAR STOP이 포함되고, 로봇이 이를 AND로 결합한다.
- **기존 구조의 한계**: 같은 센서의 더 오래된 사본이다. 서로 다른 스캔 시점을 AND하면 가용률이 곱해진다. AI 나이 p95 304 ms가 300 ms 제한에 구조적으로 걸린다. 링크 지연이 바로 STOP이 된다.
- **수정 구조**:
  - AI intent는 시각 정보만으로 정한다(FORWARD/HOLD/ROTATE, 또는 카메라·대상·bearing 사유의 STOP).
  - AI LiDAR 상태는 진단 필드로만 남긴다.
  - bearing 회전은 정적 extrinsic으로 계산한다.
  - 로봇 시계 표본 채널은 유지한다.
- **예상 장점**: Offline 기준 FOLLOW 25.9% → 50.3%. stale 계열 STOP 제거.
- **예상 위험**: AI 쪽 구현이 로봇 버그를 잡아 주던 이중화 가치가 사라진다. 로봇 path_safety 회귀 테스트로 보완한다.
- **추가로 필요한 정보**: 정적 extrinsic의 일치 검증(현재 TF 대비).
- **실제 장애물을 놓칠 가능성**: 증가하지 않는다. 로봇이 같은 판단을 더 신선한 데이터로 한다.
- **검증 방법**:
  - 단위 테스트: AI LiDAR가 없거나 오래돼도 로봇은 로컬 장애물·coverage·stale에서 STOP한다.
  - Dry Run 결함 주입: bridge 중단 시 로봇 결정 불변, 로컬 스캔 중단 시 STOP.
  - 장애물 정지 시간 비교.

### 5-2. 공급 유효성과 공간 관측성의 사유 분리 (기준 불변)

- **수정 구조**: `local_lidar_invalid`를 다음으로 나눈다.
  - `local_scan_stale`(공급: 신선도)
  - `local_tf_unavailable`(공급: TF)
  - `path_unobserved`(공간: coverage)
- **개선 근거**: 진단과 재개 정책(5-4)의 전제다.
- **예상 장점**: 장애 원인을 운영자와 모니터가 바로 구분한다.
- **예상 위험**: 없음. STOP 결과는 동일하다.
- **추가로 필요한 정보**: 없음.
- **실제 장애물을 놓칠 가능성**: 변화 없음.
- **검증 방법**: 기존 테스트, 사유 매핑 테스트.

### 5-3. 경로 중심 관측성 검사 (반구 각도 → 이동 영역 공간 기준)

- **기존 구조**: ±90° 전체의 최대 각 간격 ≤ 6°.
- **기존 구조의 한계**: 경로 밖 공백도 전진을 막는다(이번 46% 실패). 반대로 같은 6°라도 거리에 따라 놓치는 물체 폭이 달라진다(0.5 m에서 0.05 m, 1.1 m에서 0.115 m).
- **수정 구조**:
  - 전진 검사 영역 = 본체 폭과 측면 여유(현 corridor ±0.20), 길이 = 재개 거리 1.1 m(+ 응답 지연 × 속도 여유).
  - 이 polygon을 지나는 각 광선에 대해, 유효 반사가 polygon 출구 너머이면 그 구간을 "관측된 빈 공간"으로 본다. 반사가 polygon 안이면 장애물이다(기존 front 판단). inf이면 "미관측"이다.
  - polygon 안 미관측 영역의 최대 폭이 `w_min`을 넘으면 `path_unobserved`로 STOP한다.
    - `w_min`은 현행 6°가 1.1 m에서 의미하는 0.115 m보다 크지 않게 정한다(예: 0.10 m).
  - 회전은 기존 360° 검사와 반경 조건을 유지한다.
  - inf를 자유 공간으로 처리하지 않는다. 경로 밖 공백만 전진 판단에서 제외한다.
- **개선 근거**: 충돌 가능성은 이동 영역 안에서만 생긴다. 공간 폭 기준은 거리와 무관하게 "놓칠 수 있는 최대 물체 폭"을 일정하게 보장한다.
- **예상 장점**: 이번 공백(경로 안 미관측 폭 약 0.07 m, 대부분 경로 밖)에서는 통과가 예상된다. 정확한 효과는 원본 스캔 shadow 평가로 확인해야 한다.
- **예상 위험**:
  - `w_min`보다 좁은 저반사 물체를 놓친다. 현행 기준도 근거리에서는 같은 위험이 있다.
  - 측면에서 경로로 들어오는 저반사 물체는 경로에 들어온 뒤에야 미관측으로 STOP한다. 현행은 반구 전체를 보므로 더 일찍 막는다.
  - 기준 변경에 해당하므로 승인이 필요하다.
- **추가로 필요한 정보**:
  - 실측 원본 스캔(현 위치, 반사체, 로봇 방향 변경).
  - 다양한 폭과 색의 장애물 시험셋.
  - intensities(quality) 활용 가능성.
- **실제 장애물을 놓칠 가능성**: 위 예상 위험과 같다.
- **검증 방법**:
  - 같은 원본 스캔에 현행과 후보를 shadow로 병렬 평가한다.
  - 현행이 본체 경로 안 장애물로 STOP한 모든 경우에 후보도 STOP해야 한다(불일치 0 요구).
  - 경로 안팎에 물체를 배치해 Dry Run 정지 시간을 확인한다.
  - 이후 최종 5분 시험을 한다.

### 5-4. 일시 정지와 latch의 구분 (재허가 정책, 승인 필요)

- **기존 구조**: armed 중 어떤 STOP 사유든 즉시 disarm한다. 재개에는 운영자 재허가가 필요하다.
- **기존 구조의 한계**: `hold`(대상 5–10° 편차)나 관측성 깜빡임 하나로도 추종이 끝난다. 실사용에서는 수 초 이상 연속 추종이 불가능하다.
- **수정 구조**:
  - **latch 사유**: 통신, 명령 만료, 카메라 만료, 대상 상실·불일치, 공급 장애, odometry. 지금처럼 disarm하고 재허가를 요구한다.
  - **pause 사유**: `hold`, `local_obstacle_or_hysteresis`, `path_unobserved`. 속도는 0으로 유지한다. 같은 허가 안에서 조건이 회복되면 재개하되, 다음을 모두 만족해야 한다.
    - 허가 후 경과 시간 상한(예: 운영자 lease)이 남아 있다.
    - 링크, 카메라, 대상이 계속 신선하다.
  - pause가 일정 시간 이상 지속되면 latch로 전환한다.
- **예상 장점**: 장애물 앞 정지와 대기, 작업자 측면 이동 후 재정렬 같은 정상 동작을 운영자 개입 없이 처리한다.
- **예상 위험**: 사람이 다시 앞을 비운 순간 자동 출발한다. 감속, 최소 정지 시간, 재개 전 연속 관측 N 프레임 조건이 필요하다.
- **추가로 필요한 정보**: 현장 운용 시나리오와 재개 허용 조건에 대한 운영자 합의.
- **실제 장애물을 놓칠 가능성**: 장애물 판단 자체는 바뀌지 않는다. 위험은 자동 재출발 시점에 있다.
- **검증 방법**:
  - 상태 기계 단위 테스트(latch 사유는 항상 disarm, pause는 lease 안에서만 재개).
  - Dry Run 후보 로그 검증.
  - 운영자 재허가 계약(PF-17/19/20) 회귀 테스트.

### 5-5. inf 유형 구분 (조사 항목)

- angle compensation의 빈 bin과 dist = 0 측정은 같은 inf로 합쳐진다.
- 로컬 메시지의 intensities(quality)와 `angle_compensate=false` 시의 원시 각도 분포를 읽기 전용으로 비교해 구분 가능성을 확인한다. 드라이버 설정 변경은 승인 대상이다.
- 구분이 가능해도 미관측을 자유 공간으로 바꾸지는 않는다. 진단 정확도를 높이는 데만 쓴다.

**과거 스캔 재사용(시간 누적)**: 금지 원칙에 따라 후보에서 제외한다.

## Task 6. 다음 실측 (승인 범위: 읽기 전용)

- **스캔 확보**: 현 위치에서 원본 스캔(ranges와 intensities)을 각 30–60 s 확보한다. 조건은 세 가지다: 현 상태, 반사체를 +15–22° 방향 1.2–1.5 m에 배치, 로봇 방향 변경.
- **사용처**: 5-3 shadow 평가와 inf 변화 비교에 쓴다. 기록은 로봇 로컬 토픽 직접 구독이 바람직하다(bridge는 intensities를 보내지 않음).
- **PF-14 시험**: 현재 통합 코드로 진행한다. 운영자 재허가는 모터 출력이 없으면 robot이 ready가 되지 않으므로, 실기에서는 `ready=false` 유지와 사유만 확인한다. 재허가 동작은 로컬 테스트(`test_follow_contract`, `test_target_identity`) 결과로 구분해 기록한다.
- **네트워크(Task 7)**: 유선 연결 전까지 장시간 네트워크 시험은 하지 않는다.
