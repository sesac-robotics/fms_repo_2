# Stage E-2 실기 Detection 분석 (1인 Partially Verified, 2인 Blocked)

수정본 런타임 `/tmp/fms-dev/pf-live-e2`(작업트리 `5d6709e` + 미커밋 안정화), 설정 SHA-256 control.yaml `fc0e955e…`, config.yaml `f5c167f9…`(운영과 동일 계열 Pico 480 / 0.15, Deep OC-SORT high 0.30·low 0.10·new 0.70). 독립 AI `127.0.0.1:18866`, 카메라 Pinky `camera_stream_app`(640×480, ~35 fps, 서명) → SSH 터널. 모터 명령 없음. 기존 Threshold·NMS 실험은 반복하지 않았다.

## 녹화

| ID | 내용 | 프레임 |
|---|---|---|
| s00_current_scene | 0.45 m 근접, 상반신 일부(사용자) 10 s | 346 raw |
| 20261205T052455Z_single_person_basic | 모바일 모니터 시나리오 150 s: 빈 장면 → 1.5–2 m 정지 → 좌우 → 3 m↔0.8 m → 가장자리 절반 → 이탈 → 재진입. **Target 잠금은 수행되지 않음** | 5,317 raw / 3,457 처리 |

위치: 컨테이너 `/tmp/fms-dev/pf-live-e2/{recordings,experiments,analysis}`(카메라 영상 포함, 저장소 외부).

## 결과 (1인)

| 지표 | s00 근접 | single_person_basic |
|---|---|---|
| 채택 박스(≥0.15) / 프레임 | 771 / 346 (2.2) | 6,064 / 3,348 (1.8) |
| 채택 박스 중 <0.35 | 46% | 57% |
| 같은 사람 겹침 박스 프레임 | 87% (IoU 중앙 0.83, IoA 0.98) | IoU≥0.5: 근접 단계 80/396, 재진입 53/1,032 |
| 화면 표시(≥0.35) 중복 프레임 | 65/346 | 43/3,348 (1.3%) |
| Public Track | 1 | 연속 단일 ID: T6 17.6–99.8 s(좌우·원근·절반 노출 유지). 재진입 T7(112.5–133.4), T8(137.3–) — 동시 다중 Track 0 프레임 |
| 빈 장면 오검출 | — | 241박스/15 s, 모두 <0.35(최대 0.19, 화면 우측 모니터·케이블). 표시·Track 없음 |
| 처리 | detection P50 11.7 ms | processing P50 19.5 ms, AI 처리 ~22 fps(최신 프레임 우선) |

## 원인

1. **Detector 단계 중복(재현됨).** DEIMv2-Pico는 NMS 없이 class-aware TopK를 출력한다. 근접·화면 가장자리·부분 노출에서 같은 사람에 대해 낮은 점수(0.15–0.35)의 조각·확장 query가 여러 개 남는다. 운영 임계값 0.15가 이를 통과시킨다. 예: 72.5 s 프레임에서 한 사람에게 8개 박스(0.56 T6 1개 + 0.16–0.30 7개).
2. **Tracker는 영향 없음.** 신규 Track 0.70 조건으로 저신뢰 중복은 새 ID를 만들지 않았다. 동일 객체 다중 Track 0.
3. **표시 계층 이중 그리기.** `pipeline.draw`와 `monitor.js`가 대상 Detection을 초록 `T#`로 그린 뒤 같은 좌표에 `TARGET`을 다시 그린다. 선택 모드의 후보 박스와 `LAST SEEN`(이전 프레임)도 겹친다. 모델 중복과 별개로 “박스가 겹쳐 보이는” 원인이다.
4. **중복이 소비되는 경로.** 저신뢰 박스는 표시에서는 숨겨지지만 Tracker 2단계 입력, Re-ID crop(트리거 시 모든 채택 박스), `fusion_rivals`에 그대로 들어간다. `fusion_rivals`는 Track 없는 박스도 대상과 IoU<0.95이면 rival로 보고, 대상 박스 안 LiDAR 클러스터가 rival 안에 있으면 `overlapping_person_boxes`로 거리 융합을 실패시킨다. 오프라인 규칙 재계산: 같은 사람 rival 프레임 s00 87%, single_person_basic 130/2,541(5.1%, ≥0.35에서는 33). 실제 잠금 상태의 `fusion_reason`으로는 아직 확인하지 않았다(**Not Verified**).

## 지연·신선도 (PF-11, 실측)

| 구간 | P50 | P95 | P99 |
|---|---|---|---|
| 캡처→AI 수신(Wi-Fi+SSH 터널+MJPEG) | 72 ms | 112 ms | — |
| AI 수신 대기 `camera_receive_age` | 43 | 93 | 99 |
| AI 캡처 나이 `camera_capture_age` | 115 | 183 | 281 |
| `scan_age` (한도 300) | 229 | 345 | 474 |
| robot clock RTT / sample age | 48 / 137 | 84 / 282 | 154 / 297 |

로봇 컨트롤러는 여기에 폴링 주기(≤50 ms)와 HTTP 왕복을 더해 300 ms로 판정한다. 12월 4일 기록의 `camera_stale_or_invalid` 11–15%와 일치하는 구조다. 이번 녹화에서 거리 융합 사유는 `stale_lidar` 약 10%, `robot_clock_sample_unavailable` 최대 22%(좌우 이동 단계), `sensor_timestamp_mismatch`·`stale_camera` 소수였다. Windows 시계가 NTP 대비 +2.36 s(PF-13)라 `system_clocks_verified: false`가 유지되고, 모든 융합이 브리지 기반 robot clock 표본에 의존한다. 안전 한도는 변경하지 않는다.

## 잠금 상태 실측 (1인, 2회)

| 실험 | 조건 | 잠금 |
|---|---|---|
| `20261205T054610Z_single_person_basic` | 수정 전: 카메라·브리지 단일 SSH 터널, 원본 브리지(PF-15) | T3 |
| `20261205T061013Z_single_person_basic` | 수정 후: 카메라/브리지 터널 분리(브리지 터널 자동 재시작) + 임시 timeout launcher | T6 (21.7 s) |

AI 코드·설정·임계값은 두 실험에서 동일하다. 바뀐 것은 전송 경로와 브리지 실행 방식뿐이다.

| 지표 (전체 telemetry) | 수정 전 (n=3,247) | 수정 후 (n=3,979) |
|---|---|---|
| `camera_capture_age` P50 / P95 / P99 | 115.8 / 204.1 / 329.7 ms | 79.9 / 132.8 / 204.5 ms |
| 접근 단계(3) capture age P95 | 327.9 ms | 126.9 ms |
| `robot_clock_sample_unavailable` | 724 (22.3%) | 326 (8.2%) |
| 접근 단계(3) robot clock 실패 | 223/272 (82%) | 82/488 (17%) |
| `stale_lidar` | 494 (15.2%) | 151 (3.8%) |
| 거리 융합 유효(`fusion_reason=None`) | 104 | 189 |
| 실험 완료 | 완료(중간 브리지 정지 1회는 다음 실험에서 발생) | 150 s 완료, 모바일 모니터 끊김 없음 |

단계별(수정 후) 주요 STOP 사유: 정지 대기(1) `ambiguous_lidar_clusters` 354/516, 좌우(2) `surface_extends_beyond_target` 245 · `ambiguous` 209 · robot clock 79 · `overlapping_person_boxes` 31 / 616, 접근(3) `ambiguous` 228 · `surface` 105 · robot clock 82 · `overlapping` 41 / 488, 가장자리(4) 유효 155(ALIGN 138) · `ambiguous` 138, 재진입(6) `ambiguous` 409 · `surface` 142 · robot clock 95 / 1,067.

해석 (**Partially Verified**, 1인·한 환경):
- 신선도·robot clock 실패는 전송 경로(PF-15·16)가 주원인이었다. 경로 수정만으로 크게 줄었다.
- 남은 STOP의 주원인은 Detection이 아니라 LiDAR 연관 단계다(`ambiguous_lidar_clusters`, `surface_extends_beyond_target`). 대상 박스 방위 안에 클러스터가 여럿이거나 표면이 박스 밖으로 이어지는 실내 배치(벽·가구 근접)에서 융합이 의도대로 거부한 것이다. 안전 측 동작이며 한도는 바꾸지 않았다.
- `overlapping_person_boxes`(저신뢰 중복이 rival로 계산)는 실제로 발생했다: 좌우·접근 단계 72/1,104 프레임(6.5%). 기존 오프라인 추정(5.1%)과 같은 수준이다. 단독 원인이 될 만큼 크지는 않다.

### 정정 (E-4 확인): 위 STOP 사유는 로봇 입력이 아니다

위 표의 `control_status`/`fusion_reason`은 거리 융합 기반 레거시 제어(`control.py`)의 값이다. 로봇이 받는 `/follow-input`은 `vision_safety`(카메라 bearing + LiDAR 경로)만 쓰고 거리 융합 결과를 쓰지 않는다(Phase 10/11 설계: 거리 융합이 무효여도 카메라·LiDAR가 각각 유효하면 전진 후보). 같은 녹화를 `vision_safety.following_intent` 기준으로 다시 집계한 결과(`061013Z`):

| 단계 | 프레임 | 주요 intent / 사유 |
|---|---|---|
| 1 정지(잠금 전후) | 536 | IDLE 257(잠금 전), STOP `insufficient_lidar_coverage` 220, FORWARD 58 |
| 2 좌우 | 644 | `insufficient_lidar_coverage` 430, `camera_unavailable` 80, FORWARD 53, ROTATE_RIGHT 41, HOLD 20 |
| 3 원근 | 502 | `insufficient_lidar_coverage` 294, FORWARD 89, `camera_unavailable` 87, `stale_lidar` 26 |
| 4 가장자리 | 417 | `insufficient_lidar_coverage` 336, ROTATE_LEFT 39, FORWARD 29 |
| 6 재진입 | 1,098 | `insufficient_lidar_coverage` 537, `target_lost` 326, `camera_unavailable` 100, FORWARD 62 |

로봇 경로의 주된 STOP은 LiDAR **커버리지** 판정(전방 ±90°에서 연속 무반사 간격 > `max_forward_gap_deg` 6.0°)이다. 실기 스캔 150개 중 95개(63%)가 실패했다. 실패 스캔의 최대 간격은 중앙값 6.0°, P90 6.5°, 최대 7.5°였고, 모두 base 기준 +14.5…+20° 방향의 `inf`(반사 없음) 구간에서 생겼다. 구간 양옆 거리는 2.76 m와 약 1.2 m로, 로봇 자기 구조가 아니라 실험 장소의 물체 경계·저반사 표면으로 보인다(**Partially Verified**, 한 위치). 한도 6.0°에 걸리는 경계 현상이며 장소에 따라 달라진다. 이 판정은 Pinky `path_safety.py`와 동일 함수(SHA-256 `b2271388…`)라 로봇 측 `local_lidar_invalid`도 같은 장면에서 발생한다. 한도는 바꾸지 않았다.

LiDAR 연관(`ambiguous_lidar_clusters`, `surface_extends_beyond_target`)과 `overlapping_person_boxes`는 로봇 추종 경로에 영향이 없다. 이 문서의 앞선 “LiDAR 연관 실패가 주원인” 해석은 레거시 거리 제어에만 해당한다.

## 수정 판단 (현재)

- Confidence 상향·NMS 추가는 하지 않는다(PF-02 결과, 원인이 표시·소비 경로에 있음).
- 표시 이중 그리기: 모바일 모니터에서 대상 박스를 한 번만 그리도록 해결(작업자 브랜치, 통합 전 QA 필요). 기존 `pipeline.draw`·`monitor.js`는 수정하지 않았다.
- `fusion_rivals`: 6.5% 개선 여지가 있지만 같은 사람 판정 규칙이 가려진 다른 사람을 rival에서 빼면 안전 판단이 약해진다. 2인 시험(현재 **Blocked**, 두 번째 인원 없음) 없이 변경하지 않는다.
- LiDAR 연관 실패: 원인 분석 대상(E-4). 클러스터 분리·표면 판정 한도 완화는 안전 기준 변경이므로 별도 승인 없이 하지 않는다.

## 남은 시험

2인 교차·다른 사람 등장·유사 복장(**Blocked**, 인원 부족). LiDAR 연관 실패 장면별 분석. 정면 1.1 m 이상 확보한 위치에서 Dry Run.
