# Stage E-3 실기 Tracking · Re-ID · Target Lock

독립 AI `127.0.0.1:18866`(런타임 `/tmp/fms-dev/pf-live-e2`, 설정은 [E-2](12_live_detection_stabilization.md)와 동일). Deep OC-SORT, OSNet x1.0 Hybrid Re-ID, adaptive gallery 0(Fusion 라이브 설정). 잠금은 모바일 모니터 버튼(`select_track` → `POST /target`)으로 했다. 모터 명령 없음.

## 상태 요약

| 항목 | 상태 | 근거 |
|---|---|---|
| 버튼 기반 Target Lock | Verified | 완료된 실험 2회 모두 잠금 성공(T3, T6). 화면 탭 잠금 실패는 버튼 방식으로 대체. 탭 실패의 근본 원인은 확인하지 않았다 |
| 1인 동일 ID 유지(정지·좌우·원근·가장자리 절반) | Verified (1인, 1개 장소) | `061013Z`: T6가 21.7–96.9 s 동안 단일 ID, 단계 1–4 동안 동시 다중 Track 0 |
| 저신뢰 중복이 새 Track을 만드는가 | Verified: 만들지 않음 | 재진입 단계 det 최대 13개/프레임, IoU≥0.5 중복 116 프레임에도 public track은 대상 1개 |
| 이탈 시 LOST 전환 | Verified | 96.9 s LOST, 이탈 단계 STOP `target_unavailable` 305/360 |
| 재진입 후 Re-ID 복구 | Partially Verified | 113.3 s T13으로 복구, 119.4 s 재LOST, 125.6 s T14로 재복구. 같은 사람에게 오인식 없음. 재LOST 원인(가장자리·부분 노출 추정)은 확인하지 않았다 |
| 복구 시 잠금 ID 변경 → 로봇 측 불일치 | Open (PF-14) | 복구마다 `track_id`가 바뀐다(T3→T4, T6→T13→T14). 운영 `/follow-input` 계약에서는 `target_lock_mismatch` STOP. Dry Run에서 확인 예정 |
| 다른 사람으로의 오전환 방지, 2인 교차, 다른 사람 등장, 유사 복장 | **Blocked** | 두 번째 인원 없음(사용자 확인). Not Verified로 유지 |

## 상태 전이 (`20261205T061013Z_single_person_basic`)

| t (s) | track | 잠금 ID | target_state |
|---|---|---|---|
| 21.7 | 6 | 6 | TRACKING (잠금) |
| 96.9 | 6 | — | LOST |
| 97.1–97.2 | 6 | — | RECOVERY_CANDIDATE → LOST |
| 113.1 | 6 | — | RECOVERY_CANDIDATE |
| 113.3 | 13 | 13 | TRACKING |
| 119.4 | 13 | — | LOST |
| 125.4 | 13 | — | RECOVERY_CANDIDATE |
| 125.6 | 14 | 14 | TRACKING |

`identity_state`는 LOST 구간에서 LOST/TEMP_LOST로 게시되어 PF-05 수정이 실기에서도 유지됐다(이탈 단계 TRACKING 표시 0).

## 판단

- 1인 조건의 추적·복구 품질은 추종 시험을 막는 원인이 아니다. 현재 STOP의 대부분은 LiDAR 연관 단계에서 생긴다([E-2](12_live_detection_stabilization.md#잠금-상태-실측-1인-2회)).
- PF-14는 안전 측(STOP)으로 실패하지만, 재진입 후 추종을 다시 시작하지 못한다. 설계 후보는 두 가지다. (a) lock 고유 ID를 `/follow-input`에 싣는다. (b) Re-ID 복구 시 `lock_generation`과 로봇 측 lock을 함께 갱신한다. 어느 쪽이든 로봇 코드 변경이 필요하므로 Dry Run에서 실제 응답을 확인한 뒤 별도 승인을 요청한다.
- AI 출력 코드는 이번 단계에서 바꾸지 않았다. 따라서 25개 영상 GPU 회귀는 필요하지 않다.

원자료: 컨테이너 `/tmp/fms-dev/pf-live-e2/experiments/*single_person_basic`(카메라 영상 포함, 저장소 외부). 분석 도구: `tools/exp_analyze.py`, `exp_tracks.py`.
