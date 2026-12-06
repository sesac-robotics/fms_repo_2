# 오프라인 통합 회귀

## 사전 검증

- 승인 목록과 과거 탐지 프레임 인벤토리의 영상 키 25개가 일치했다. 정적 18개, 동적 6개, 음성 1개에 기준 프레임이 5,836개다. 검토 seed는 동적 영상 6개에 있으며, 희소 대상 라벨은 85개다. 실행 전에 영상별 SHA-256과 예상 프레임 수를 계산한다.
- 기존 Docker의 Python 3.12 환경에서 CUDA를 숨기고 Pico와 OSNet을 로드했다. 교차 영상의 처음 두 프레임에 seed를 공급하지 않았을 때 두 프레임 모두 사람 박스 5개, `UNINITIALIZED`, `STOP`을 반환했다.
- 검토된 동적 영상 6개에서는 저장 seed와 실제 추론으로 프레임 0과 1을 각각 실행했다. 기준 `/tmp/fms-dev/pf01-52c32d0e-baseline`과 후보 `/tmp/fms-dev/stab-reg-preflight-20261205114152063`의 12개 프레임에서 사람 박스 수, seed 상태, 추적 ID 및 이벤트가 일치했다. 두 버전에서 각 영상의 프레임 0이 ID 1로 초기화됐고 프레임 1도 같은 ID를 유지했다. 전 프레임에서 제어 입력은 무효였으며 STOP이었다.
- PF-09까지 포함한 통합 CPU 회귀는 45개 통과, 1개 건너뜀이었다. [세션 회귀](06_runtime_stabilization.md)

## 25개 영상 비교 조건

Orca QA가 기준 `5d6709e` 소스와 후보 소스를 서로 다른 새 `/tmp/fms-dev/<task>` 런타임으로 준비하고, 두 경로에서 동일한 수집 스크립트를 순차 실행한다. 기준은 순수한 Worktree 소스에서 준비한다. 후보에는 통합 승인된 로컬 변경만 사용한다. 같은 Torch 및 CUDA, Pico480/.15, OSNet, Deep OC-SORT, Hybrid 제어용 설정과 입력 해시를 사용한다. 이 실행 경로는 디코딩, 추론, 추적, 관측 생성 및 오프라인 제어 계약을 포함한다. 원격 API 전송 및 장비 이동은 측정 경로에 없다.

준비된 런타임을 작업 디렉터리로 사용한다. Python은 `-B` 및 AGENTS.md의 의존성 경로로 실행한다. 수집 스크립트는 Python 소켓 연결을 차단하며 공유 리소스에 대한 Python 파일 쓰기를 막는다. 기존 캐시를 오프라인으로 읽고 새 캐시와 결과는 해당 런타임 안에 만든다.

```sh
/usr/bin/python -B /workspace/fms_repo_2/Servers/AI/experiments/person_following/stabilization_regression.py --preflight
/usr/bin/python -B /workspace/fms_repo_2/Servers/AI/experiments/person_following/stabilization_regression.py
```

완료 시 `results/stabilization/frames.jsonl`과 `complete.json`을 생성한다. 프레임 JSONL에는 채택 박스와 confidence, 추적 결과, 대상 상태 및 단계별 시간이 들어간다. 요약에는 처리량, P50/P95/P99 오프라인 지연, 프로세스 CPU, 표본 RSS 피크, Torch CUDA 메모리 피크가 포함된다. 장치 GPU 사용률과 장치 전체 VRAM은 별도 표본이 필요하다. 첫 워밍업을 측정에서 제외하고, 총 처리량 측정에는 JSONL 쓰기 시간이 포함된다.

희소 라벨에서는 기존 IoU 규칙으로 기준 박스 일치를 비교할 수 있다. 타인 오추종, ID Switch, 전체 정밀도·재현율은 해당 영상·구간의 정답 범위가 확보된 경우에만 해석한다. 과거 캐시는 영상과 프레임 인벤토리에 쓰이며 비교 실행은 현재 모델과 트래커를 실행한다.

기준 `5d6709e`의 `stab-qa` Worktree에서 `gpt-6.2-sol` high가 기준·후보 GPU 수집을 순차 실행했다. 두 실행은 각각 25개 영상을 끝까지 읽고 5,836프레임을 기록했다. 기준과 수정본의 탐지·공개 트랙·대상 출력·희소 라벨 점수가 일치했다. [원시 아티팩트와 독립 QA](09_independent_qa.md) · [통합 결과](10_final_report.md)
