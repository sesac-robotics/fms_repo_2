# Phase 7 Event-driven Person Re-ID

Phase 6의 DEIMv2-Pico(480, 0.15), 최적 Deep OC-SORT, OSNet x1.0과 Phase 5 Target Lock 설정을 사용한다. 호환 트래커는 서버에 설치된 Ultralytics 8.4.218이다. 독립 검증 영상 없이 기존 영상으로 설정을 탐색했으며, 결과는 탐색적이다.

## 실행

기존 모델, Phase 4 정답 사본, Phase 5 설정과 Phase 6 거리 프로필이 있는 `Servers/AI`에서 실행한다.

```bash
python experiments/reid/event_driven/run.py smoke
python experiments/reid/event_driven/run.py cache
python experiments/reid/event_driven/run.py tune
python experiments/reid/event_driven/run.py benchmark
python experiments/reid/event_driven/stability.py
python experiments/reid/event_driven/report.py
python experiments/reid/event_driven/compare_video.py
python experiments/reid/event_driven/package.py
```

첫 실측 회차에서 공유 Detector 지연의 급변을 확인했다. 이후 회차별 Detector 평균 최대/최소 비율 1.35를 재측정 기준으로 적용했다. 문제가 있는 회차는 모든 정책 결과를 한 묶음으로 보존하고 다시 측정한다.

각 명령은 `--output`으로 결과 경로를 지정할 수 있다. 벤치마크 기본값은 정책별 3회다. 각 반복은 새 프로세스에서 실행하며, 완료 표시와 설정이 일치하는 실행은 재개할 때 건너뛴다. 입력 해시와 측정 환경은 `experiment_manifest.json`에 기록된다. 집계만 다시 실행할 때는 `report.py`를 호출한다. `compare_video.py`는 FFmpeg의 H.264 인코더를 사용하며 추론을 재실행하지 않는다.

모니터를 실행할 환경에 FastAPI와 WebSocket을 지원하는 Uvicorn이 필요하다. 의존성이 없는 환경에서는 `python -m pip install fastapi "uvicorn[standard]"`로 준비할 수 있다. 서비스 기본값은 Every-frame이다. 실험에서 선택된 YAML을 적용하려면 `FOLLOW_CONFIG=results/reid/event_driven/final_config.yaml`를 지정한다.

```bash
FOLLOW_CONFIG=results/reid/event_driven/final_config.yaml \
  python -m uvicorn person_following.api:app --host 127.0.0.1 --port 8000
```

## 공개된 정책

| 설정 | 동작 |
| --- | --- |
| `tracking_only` | Motion-only. 같은 ID가 다시 나타나면 기존 Target의 motion 후보 로직으로 복귀할 수 있다. 실제 Re-ID 확인 횟수는 0이다. |
| `every_frame` | 검출 후보가 있는 모든 프레임에서 OSNet을 실행한다. 방식 비교의 기준이다. |
| `periodic_2`, `periodic_5` | 영상의 0 기반 프레임 번호를 각각 2, 5로 나눈 나머지가 0인 프레임에서 실행한다. 시드 등록과 후보가 있는 Lost/Recovery Candidate에는 간격 예외를 적용한다. |
| `event_driven` | 등록, 교차, motion 매칭 모호성, 잠긴 ID 연결 실패 예상, 복구 후보 및 이벤트 유지 구간에서 실행한다. |
| `hybrid` | Event-driven 조건에 마지막 실제 호출 이후의 미디어 시간 또는 스트림 경과 시간을 기준으로 재확인을 추가한다. |

시드는 고정 상자와 검출 상자의 IoU 및 차점 격차로 매칭한다. 모니터에서 이미 처리한 미리보기 프레임에 작업자를 수동 지정할 때는 그 프레임에서 Anchor만 생성하고 트래커를 다시 갱신하지 않는다. Motion 매칭에서 잠긴 ID가 유지되지 않으면 대상을 출력하기 전에 기존 Lost 및 Recovery Candidate 상태를 거치며 현재 프레임의 두 외형 관측이 필요하다. 검출 후보가 0개면 모든 정책에서 실호출 수가 0이다.

트래커는 Kalman 예측 후 첫 비용 행렬을 계산한다. 모호성은 IoU에 detection score를 반영하고 OCM 방향 비용을 더한 뒤, gate 여유·같은 행의 후보 격차·같은 열의 경쟁 트랙 격차·실제 motion assignment를 이용해 판정한다. 교차는 선택된 검출 또는 예측 상자를 기준으로 다른 사람과 비교한다. 중심 거리는 영상 대각선으로 나눈다. 이벤트 탐색은 설치 트래커의 비용 분포를 기록하고 개별 후보와 제한된 조합을 평가한다.

현재 프레임의 Crop만 트래커 외형 매칭과 Target Lock에 제공한다. 이전 트랙의 EMA와 Anchor는 과거의 비교 기준으로 사용한다. Re-ID를 건너뛴 프레임에는 새 유사도, 외형 확인 횟수 증가, Adaptive Gallery 갱신이 없다. UI의 캐시 점수에는 이전 관측임을 표시한다.

## 평가

영상 7개, 3,586프레임을 처리한다. 정확도 분모는 고정된 수동 검증 프레임 중 판정 가능한 표본이다. 유형별 정답 상자는 0.50 IoU를 사용한다. Negative는 전체 822프레임에서 출력 여부를 확인하고, 동적 영상의 검증 분모와 별도로 보고한다. 잘못된 대상 수의 전체 집계에는 Negative의 활성화도 포함된다.

재등장 시점은 Phase 5의 수동 부재 및 존재 확인으로 경계를 정하고, 2초 허용시간에서 검증한다. 동일 트랙의 연속 출력으로 확인 가능한 복구와 복구 순간에 직접 확인된 복구는 개별 JSON에 근거를 남긴다. 교차 성공은 구간에서 오추종이 관측되지 않고 구간 끝부터의 첫 판정 가능한 대상 존재 프레임을 올바르게 유지한 경우다.

캐시 탐색의 `reid_calls`는 정책이 요청한 배치 수다. 최종 속도 비교에서는 실모델 forward hook으로 호출 수를 세고, 12회 공통 초기화 후 영상 읽기부터 Target Information 계산까지 계측한다. MP4 재인코딩, 로그 저장, 네트워크, 브라우저 표시 비용은 별도다. GPU Allocated·Reserved는 PyTorch 지표이며, RSS는 프로세스 메모리 샘플이다.

모니터의 동일 프레임 비교는 Crossing과 Reappearance에서 왼쪽 Every-frame, 오른쪽 선택 후보를 하나의 영상으로 재생한다. 원본 영상, Crop, Embedding 및 비교 영상은 Confluence 문서 묶음에서 제외한다. 집계 PNG만 게시한다.
