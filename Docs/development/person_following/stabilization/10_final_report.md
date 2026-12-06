# 기존 사람 추종 파이프라인 안정화 결과

**Offline Verified · Pinky Pro 연동 Blocked.** 비교 기준은 `5d6709e`이며 수정본은 `feature/person-following`의 로컬 작업트리다. 승인 영상 25개, 5,836프레임을 기존 RTX 4080 SUPER와 Torch 2.15.0+cu134 환경에서 기준본과 수정본으로 순차 실행했다. 두 실행의 탐지 좌표와 confidence, 공개 트랙, 대상 상태·ID·박스 및 이벤트가 프레임별로 일치했다. [독립 QA 및 재현 경로](09_independent_qa.md)

## 구조와 변경 효과

기존 영상 입력 → DEIMv2-Pico → Gated Deep OC-SORT ↔ OSNet → Target → 관측 → FastAPI 경로를 사용한다. 처리 경로에는 대상에 유효한 현재 트랙이 있는지 확인하는 단계와, 미리보기의 신선도를 확인하는 단계가 추가됐다. [기존 데이터 흐름](01_existing_architecture.md)

| 문제 | 수정과 검증 |
|---|---|
| PF-01 대상 초기화 | 현재 private track ID가 없는 seed는 잠금을 만들기 전에 거부한다. 유효한 ID 0과 수동 재선택을 유지한다. 합성 재현의 null-ID `TRACKING`이 수정 후 `UNINITIALIZED`로 바뀌었다. 실제 승인 영상에서는 6개 seed 모두 초기화됐다. [추적 검증](pf01-tracking-initialization.md) |
| PF-02 높은 IoU | 과거 캐시에서 IoU ≥ 0.90인 137쌍을 조사했다. 억제 규칙은 박스 135개를 제거했고 확인된 대상 박스 및 Re-ID 크롭도 제외했다. 양쪽 제안의 인물 라벨이 확보되기까지 좌표·크기·confidence 검사를 통과한 제안을 유지한다. [탐지 감사](04_detection_optimization.md) |
| PF-05~07 세션 | 만료된 관측에서 현재 정체성·선택 후보를 비우고 역사적 lock ID를 보존한다. 스레드 예외를 종료 상태로 기록하고, 재개방 실패에서 이전 소스를 한 번만 닫는다. [오류 재현과 회귀](06_runtime_stabilization.md) |
| PF-09 대상 선택 | `/latest`와 `POST /target`이 기존 수신 나이, 캡처 나이 및 카메라 epoch 판단을 공유한다. 신선한 요청은 200이고 두 종류의 오래된 요청은 200에서 409로 바뀌었다. API 경로·요청 필드는 그대로다. [HTTP/WS 재현](09_independent_qa.md#cpu-regressions-and-stale-selection) |
| PF-03·04·08 및 남은 경계 | 운영 디스크의 API·세션·안전 경로 차이, 누락된 dry-run 변환기, 합성 adaptive gallery의 잘못된 복구, 오프라인 seek 간 동일 프레임 번호 재사용은 남아 있다. [이슈 목록](02_issue_registry.md) |

## 실행 설정

- 탐지기는 Pico 480×480, 사람 confidence 0.15다. 모델의 class-aware TopK 결과에서 사람을 선택하고 좌표를 클리핑한다. 겹침 억제를 추가하지 않았다. [가중치와 설정 SHA-256](09_independent_qa.md#source-and-input-provenance)
- Deep OC-SORT는 high 0.30, low 0.10, 신규 0.70, buffer 60, match 0.90, score fusion 활성, delta 3, inertia 0.30을 사용한다. Hybrid Re-ID는 초기화, 상실, 교차, 모호한 연관 및 ID 변경에 반응하며 0.25초 이벤트 유지와 1초 주기 확인을 사용한다.
- OSNet x1.0의 lock 유지 유사도와 anchor 하한은 0.55다. 재인식에는 유사도 0.60, anchor 0.55, 경쟁 후보와의 차이 0.06, 같은 후보에 대한 확인 2회가 필요하다. 오프라인 adaptive gallery 용량은 5이며, 업데이트는 유사도와 anchor 0.86 이상, confidence 0.70 이상 및 기존 시간·경쟁 조건을 따른다. Fusion 라이브의 adaptive gallery 용량은 0이다. 저장 seed는 IoU 0.50과 후보 간 차이 0.10을 통과하고 현재 private track과 연결돼야 한다. 모델, 트래커 및 제어 임계값은 기존 설정을 사용했다.

## 정량 비교

| 지표 | 기준 | 수정 |
|---|---:|---:|
| 사람 박스가 있는 프레임 | 4,674 / 5,836 | 4,674 / 5,836 |
| 채택 박스 / 평균 confidence | 18,620 / 0.380 | 18,620 / 0.380 |
| IoU ≥ 0.90인 박스 쌍 / 해당 프레임 | 134 / 126 | 134 / 126 |
| 음성 영상 822프레임의 채택 박스 / 대상 출력 | 0 / 0 | 0 / 0 |
| 대상 표시 프레임 / ID 없는 대상 표시 | 1,969 / 0 | 1,969 / 0 |
| 상실 / 복구 이벤트 | 12 / 11 | 12 / 11 |
| 희소 대상 present 라벨과 IoU ≥ 0.50 | 52 / 62 | 52 / 62 |
| 희소 대상 absent 라벨의 대상 출력 | 0 / 21 | 0 / 21 |
| 오프라인 입출력 P50 / P95 / P99 | 13.36 / 26.03 / 29.81 ms | 13.50 / 26.43 / 30.83 ms |
| 처리량 / 프로세스 CPU | 66.26 FPS / 279.23% | 65.25 FPS / 279.94% |
| 샘플 RSS 피크 / Torch CUDA 할당 피크 | 1,951.22 / 202.52 MiB | 1,951.75 / 202.52 MiB |
| 장치 GPU P50 / P95, 장치 VRAM P50 | 38% / 40%, 3,561 MiB | 38% / 40%, 3,561 MiB |

박스가 있는 프레임 비율은 80.09%다. IoU 수치는 기하 겹침의 관측값이다. 모든 사람의 신원을 연결하는 연속 라벨 없이 ID Switch, 잘못된 대상 전환률 및 재인식 성공률은 산출할 수 없다. 과거 캐시의 채택 박스는 18,634개였다. 이번 GPU 기준과 수정본의 공통 결과는 18,620개이므로 과거 캐시와 실행 환경이 동일하다고 간주하지 않았다. 이번 두 실행의 비교 입력과 모델 설정은 해시로 일치했다.

수정본은 단일 순차 비교에서 처리량이 1.5% 낮고 오프라인 P99가 1.02 ms 높았다. 실행 순서 및 데스크톱과 공유하는 GPU 변동의 영향은 분리하지 않았다. 오프라인 지연은 캡처와 처리 시간을 더한 값이다. 실제 카메라 전송, HTTP 및 로봇 수신 시간은 실기 측정이 필요하다. CPU 100%는 논리 코어 하나이며 GPU·VRAM 표본은 장치 전체를 포함한다. [전체 측정 표와 타이밍 범위](09_independent_qa.md#offline-timing-and-resource-use)

모든 오프라인 프레임에서 제어 출력이 STOP이었다. 잘못된 작업자 추종, 실제 센서 정지, 오래된 명령 실행, 제어권 충돌의 P0 판정은 장비 검증 전까지 미확정이다. [실기 및 안전 상태](09_pinky_safety.md)

[비교 CSV](../../../../.agent-runs/pf-stabilization/offline-comparison.csv) · [비교 JSON](../../../../.agent-runs/pf-stabilization/offline-comparison.json) · [지연 그래프](../../../../.agent-runs/pf-stabilization/offline-latency.png)
