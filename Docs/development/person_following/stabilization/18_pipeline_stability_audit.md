# End-to-End 파이프라인 안정성 감사 (2026-12-05)

회전·장애물 시나리오는 중단했다. 안전 기준(300 ms, 1.0/1.1 m, ±0.20 m, 6°)과 잠금 검사는 바꾸지 않았다. 모터 publisher는 없다.

## 1. STOP 사유 분류
로봇 판단은 `controller.py::_decide`의 순서대로 **첫 번째 실패만** 기록한다. 따라서 앞 단계가 실패하면 뒤 단계의 원인은 가려진다. 아래 빈도는 Dry Run 두 구간의 기록이다(재부팅으로 원본은 사라졌고 집계만 남음).
- `main`: 3,789줄, 잠금 14→15
- `auth`: 850줄, 잠금 16, 5 s 중계 차단 포함

### 1) 실제 시스템·데이터 공급 오류
| 사유 | 모듈 / 조건 | 빈도 (main / auth) | 판단 |
|---|---|---|---|
| `camera_stale_or_invalid` | 로봇 `camera_valid`: AI `camera_valid`, 서명 일치, `wall − capture_ns < 300 ms`(Pinky 같은 시계), `tick − (started − AI 상한 나이) < 300 ms`(단조 시계) | 2,496 (65.9%) / 660 (77.6%) | 가장 큰 원인. 2절 참조 |
| `stale_lidar` (AI) | `scan.match`: 로봇 시계 표본 기반 스캔 나이 상한 > 300 ms | 29 / 9 (로봇 기록). AI 자체 표본에서는 70% | 브리지 폴링 지연 |
| `robot_clock_sample_unavailable` (AI) | 최근 300 ms 안에 유효한 브리지 시계 표본 없음 | 모니터에서 관찰 | 브리지 폴링 실패·지연 |
| `communication_unavailable` / `command_timeout` | 폴링 실패 / 마지막 성공 요청이 300 ms 이전 | 0, 47 / 39, 9 | 터널·중계, 연결 생성 지연. auth의 39건은 의도한 차단 시험 |
| `camera_disconnected`, `lidar_unavailable` | AI 카메라·브리지 입력 없음 | 재부팅 2회 동안 전 구간 | **Pinky 비정상 전원 차단** (4절) |
| `odometry_stale_or_invalid` | 오도메트리 300 ms 초과 | 무잠금 측정에서 `odometry_valid` 1/3이 무효 | 미분석. 카메라 단계에서 가려짐 |

### 2) 정상적인 안전 정지
| 사유 | 조건 | 비고 |
|---|---|---|
| `local_lidar_invalid` | 로컬 스캔이 300 ms 안에 들어왔고 **커버리지 통과**일 것 | 이번 기록에서는 로컬 유효 여부와 커버리지 유효 여부가 150/150 일치했다. 즉 **전부 커버리지 실패**였고 스캔 누락은 0이었다. 이름 때문에 장애로 오인되기 쉽다 |
| `insufficient_lidar_coverage` | ±90° 무반사 간격 > 6° | 환경 의존(17번 문서). 사람이 정면에 서면 통과율이 약 50%로 떨어졌다. 어두운 옷이 반사하지 않을 가능성이 있으나 미검증 |
| `target_lost`, `target_unlocked`, `local_obstacle_or_hysteresis`, `obstacle_in_forward_path`, `forward_hysteresis`, `hold`, `bearing_invalid`, `inconsistent_intent`, `rotation_clearance_unavailable` | 대상·장애물·방위 조건 | 의도된 정지 |
| `target_lock_mismatch` | 로봇에 묶인 `(track, generation)`과 AI 잠금이 다름 | 812건, 전부 PF-14(재인식 후 ID 변경). 안전 측이지만 기능 결함 |

### 3) Dry Run·비활성 설정에 따른 정상 상태
`motion_disabled`(후보는 있으나 모터 출력이 없음, 113 / 40건), `rotation_disabled`, `control_released`, `operator_start_not_inherited`. 장애 목록에서 제외한다. 모터 출력 경로가 없으면 로봇은 허가(armed)될 수 없다(`robot_node.py:294`, `310`, `325`).

### 연쇄 관계
- 링크 실패가 생기면 `communication_unavailable` → `command_timeout` → `camera_stale_or_invalid` 순으로 이어진다. 하나의 사건으로 센다.
- 카메라 단계 실패는 `target_lost`, 로컬 LiDAR, 장애물 판단을 가린다. 그래서 `local_lidar_invalid`(커버리지)는 카메라가 유효할 때만 드러난다.

## 2. 시각 흐름 감사
| 구간 | 시계 | 측정값 |
|---|---|---|
| Pinky 촬영 → MJPEG 전송 직전 | Pinky realtime. 센서 시각에 boottime→realtime 오프셋을 더하고 불확실도 ≤ 2 ms를 검사 | 20 ms (같은 시계에서 측정), 34.5 fps, 8.4 Mbit/s |
| AI 추론 대기 / 처리 | AI 단조 시계 | 10.6 ms / 64.7 ms |
| AI의 카메라·스캔 나이 | 브리지 `robot_clock_ns` 표본 기반 **상한**: `(stamp − capture) + (now − started) + 1 ms` | 상한 오차 ≈ 표본 요청 왕복 시간(`robot_clock_rtt_ms` 약 107 ms) |
| 로봇 촬영 → 판단 | Pinky realtime (같은 시계, 정확) | P50 181, P90 256 ms |
| 로봇 HTTP (역방향 터널) | 로봇 단조 시계 | 새 연결 P50 94 / P90 123 ms, **연결 유지 P50 30 / P90 40 ms** |

- **시계 혼용 여부:** 모든 비교는 같은 시계 안에서 이뤄졌다(로봇 wall vs Pinky 촬영 시각, 단조 vs 단조, AI 단조 vs 표본 구간). 서로 다른 장치의 시계를 직접 비교하는 코드는 없었다. Windows 시계는 +2.36 s 어긋나 있어(PF-13) 쓰지 않는 것이 맞다.
- **`camera_stale_or_invalid`가 많은 이유:** 로봇에 도착하는 실제 나이(약 180 ms)에 보수 항목 두 개가 더해진다. 하나는 AI 상한 오차(시계 표본 왕복 시간)이고, 다른 하나는 요청 시작 이후 흐른 시간(로봇 HTTP 왕복 + 폴링 간격)이다. 이 둘이 300 ms를 넘긴다.
  - 정상 프레임을 잘못 무효화하는 버그는 아니다. 설계상 보수적인 경계가 **네트워크 왕복 시간에 비례해** 커진 결과다.
  - 지연 순서: 연결 생성 > Wi-Fi > 처리.

## 3. 근본 원인과 조치
| # | 원인 | 근거 | 조치 |
|---|---|---|---|
| R1 | Pinky 재시작 (오늘 3회: 11:08, 19:20, 20:17 KST) | 이전 부팅 로그가 종료 절차 없이 끊김(`last`: `crash`). | **사용자 정정(2026-12-05)**: 배터리 충전 문제로 사용자가 직접 전원을 껐다 켠 것. 별도의 자동 재시작 증거가 없으므로 하드웨어 전원 장애로 분류하지 않고 분석을 중단한다. 다음 시험 전 배터리 잔량 확보 |
| R2 | **요청마다 새 연결** (로봇 폴러 `robot_node.py:120`, AI 브리지 폴러, HTTP/1.0 브리지) | 같은 경로에서 새 연결 94 ms vs 유지 30 ms. Docker 프록시 연결 생성 3 s 시간 초과 85회/11분(16번 문서) | AI 브리지 폴러의 연결 재사용 구현(통합 AI, 테스트 4개). 브리지 HTTP/1.1과 로봇 폴러 연결 유지는 **Pinky 측 변경 승인 필요** |
| R3 | Windows도 Wi-Fi (공중 구간 2회) | Pinky → 공유기 평균 7.9 ms / 최대 18.7 ms. 재부팅 후 Windows → Pinky ping 9–36 ms | 유선 연결(사용자) |
| R4 | 커버리지: 환경 틈 + 정면 대상 | 자세에 따라 0–93% 통과. 사람이 서면 약 50% | 기준 유지. 시작 자세 선정. 대상의 무반사 여부는 측정 예정 |
| R5 | PF-14 잠금 ID 변경 | 812건 | 설계 결정 대기 |

## 4. 남은 일
- 정상 상태 5분 시험은 아직 수행하지 못했다. R2(연결 유지)가 배포되기 전에는 300 ms 이상 공백 0을 달성할 수 없다고 판단한다.
- 모니터 상태 분리(Task 8)는 진행 중.
