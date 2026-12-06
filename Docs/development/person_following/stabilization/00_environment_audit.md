# 환경 및 배포 기준 확인

| 항목 | 확인 결과 |
|---|---|
| Windows 저장소 | `<WORKSPACE>/fms_repo_2` |
| 작업 기준 | `feature/person-following`, `5d6709e00957f82a202fabc7991e39141be48806`, 시작 시 깨끗한 작업 디렉터리 |
| 운영 AI | `strawberry-ai` PID 163907, `/usr/bin/python3.12`, Uvicorn loopback 18766 |
| 운영 소스 | `/tmp/phase12-worker-ai` |
| 운영 설정 | 위 복사본의 `person_following/control.yaml` 및 장비용 터널 소스 설정 |
| 원본 자료 | `/root/fms_repo_2/Servers/AI`, 과거 실험과 모델 경로로 읽기 전용 사용 |
| 실제 설정 | DEIMv2-Pico 480, person confidence 0.15, CUDA 0, OSNet x1.0, Hybrid Re-ID |
| 실제 트래커 설정 | Deep OC-SORT, high 0.30, low 0.10, new 0.70, buffer 60, match 0.90 |
| Pinky | 사용자가 사설 주소 `<PINKY_IP>`을 확인했다. Windows에서 SSH 22번 포트에 접속 시간이 초과됐다. |

운영 프로세스의 작업 경로와 환경에서 설정 파일 위치를 확인했다. 운영 복사본과 공유 소스의 같은 상대 경로를 비교할 때 CRLF만 정규화했다. 차이는 `api.py`, `session.py`, `monitor.html`, `monitor.js`, `sensor_fusion/mjpeg.py`, `sensor_fusion/vision_safety.py`, 장비용 터널 설정에서 확인됐다. `sensor_fusion/path_safety.py`는 운영 복사본에만 있다. 실행 중 프로세스의 실제 메모리 상태까지 확인한 것은 아니므로 디스크 파일의 차이로 해석한다.

로컬의 기본 `config.yaml`은 every-frame Re-ID를 지정한다. 운영 설정은 `control.yaml` 위에 적용되는 Hybrid 설정을 참조하므로 기본 설정으로 한 오프라인 실험을 운영과 직접 등치할 수 없다. `Target`이 들어 있는 `experiments/reid/target_tracking/pipeline.py`는 양쪽에서 정규화 SHA-256 `dc34db3438bfa4d9dd73802be105a751eda7b8a45343a37e87e17bdeecae11b1`로 일치했다.

Windows Ethernet의 출발 주소는 `<AI_HOST_IP>`다. 로봇 서브넷의 별도 경로를 찾지 못했고, Windows는 기본 게이트웨이 `<GATEWAY_IP>`을 선택했다. SSH는 인증 단계에 도달하지 않았다. 현재 로컬 사용자 프로필에서 SSH 호스트 키 기록도 찾지 못했다. 연결이 가능해지면 기존에 신뢰하는 로봇 호스트 키를 확인해야 한다. 운영 설정에 남아 있는 `host.docker.internal:15012`(카메라)와 `:15092`(센서 브리지)도 `strawberry-ai`에서 두 포트 모두 연결을 거절했다. 장비의 실제 배포, 카메라 및 센서는 네트워크 접근이 복구될 때까지 확인할 수 없다.

Stage A의 Orca 독립 Worktree는 `stab-pipeline`과 `stab-experiments`다. CLI가 제공하는 모델 목록에서 두 워커 모두 `gpt-6-sol`을 사용했다. Pipeline Audit는 medium, Experiment Analysis는 low다. 워커 실행은 두 곳으로 제한했다. 공개된 출처의 토큰 계측은 이 감사에서 확인하지 못했다.

Stage B는 `stab-detection`과 `stab-tracking` 두 워크트리를 사용한다. 첫 실행은 이전 계정의 사용량 한도에서 중단됐다. 새 관리 계정이 Windows 실행용으로 활성화된 뒤, 이전 시도 두 건의 종료를 확인하고 같은 작업과 워크트리에서 재시도했다. 모델은 두 작업 모두 `gpt-6.2-sol`이며, 탐지는 medium, 추적은 high를 유지했다. 재시도 Dispatch는 각각 `ctx_fb2cabbacb67`과 `ctx_095ab545ea9b`다.

Stage C 재현 이후 운영 AI의 루프백 `GET /health`가 HTTP 200과 `status=running`을 반환했고 PID 163907이 확인됐다. 이 응답은 프로세스 접근성의 확인이며 장비나 추론 상태는 검사하지 않는다.
