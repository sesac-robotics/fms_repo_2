# 세션 오류 재현과 수정

`Session.snapshot`을 만료된 RGB/LiDAR 관측과 가짜 상태로 실행했다. 기준 소스와 운영 디스크 복사본 모두 `stale=True`, `target_state=LOST`, `identity_state=TRACKING`, `control_status=STOP`을 반환했다. 기존 정지 판단은 이미 적용됐으나 화면 표시와 이벤트 로그는 만료된 관측을 추적 중으로 설명할 수 있었다.

로컬 `Session.snapshot`은 만료된 관측의 현재 트랙 필드와 선택 후보를 비우고 정체성을 `LOST` 또는 `UNSELECTED`로 내보낸다. `locked_track_id`는 마지막으로 잠긴 대상 ID라는 기존 의미를 유지한다. 추적 상태와 갤러리를 초기화하지 않아 명시적 reset과 기존 재인식이 그대로 작동할 수 있다. 최신 관측의 제어 기준과 임계값을 조정할 필요가 없었다.

`Session.run`의 가짜 파이프라인에 `KeyError`를 주입하면 기준과 운영 디스크 파일 모두 소스를 닫고도 `error=None`, `play=True`, `end=False`를 남겼다. 제한된 예외 목록을 벗어난 오류가 스레드를 종료시켰기 때문이다. 수정본은 스레드 경계에서 예외 유형을 세션 오류로 기록하고, 대기 중인 동작을 비우며, 이전 관측을 만료시킨다. 실패한 세션에 seek을 보내 죽은 작업 스레드를 다시 활성 상태로 보이게 하는 대신 새 세션을 요구한다. 일반 파일 EOF에서 seek 하는 동작은 계속 허용된다. 재개방 전에는 지역 소스 소유권을 먼저 해제해 다음 open이 실패하더라도 닫힌 소스를 또 닫지 않는다.

재현은 모델·카메라·하드웨어를 시작하지 않았다. 공유 소스 디렉터리에서 컨테이너 Python에 CUDA를 숨기고 두 테스트를 실행했다.

```sh
/usr/bin/python -B -m unittest discover -s experiments/person_following/control_interface -p 'test_*.py'
/usr/bin/python -B -m unittest discover -s experiments/sensor_fusion -p test_fusion.py
```

동일한 신규 세션 회귀 3개를 `git show 5d6709e:Servers/AI/person_following/session.py`의 모듈에도 실행했다. 오래된 정체성 표시와 소스 중복 종료가 assertion 2개를 실패시켰고, 주입한 `KeyError`는 처리되지 않고 전파됐다. 수정본에서 첫 명령 7개(기존 공간 4개, 세션 회귀 3개)가 모두 통과했다. 둘째 명령은 24개 통과와 1개 건너뜀이었다. 원래 누락된 변환 모듈 때문에 전체 테스트가 시작되지 않았으며, 지금은 해당 테스트만 사유를 기록하고 건너뛴다. 센서 퓨전 관측 자체는 정상이라도 ROS 전용 예제 Watchdog이 MJPEG/LiDAR 입력을 거절한다는 기존 계약을 테스트했다. ROS 시간 초과는 기존 공간 테스트가 계속 다룬다.

실제 운용 프로세스에 예외를 주입하지 않았다. 운영 `session.py` 전체가 공유 소스와 일치하지 않으므로, 이 변경을 운용 복사본에 적용하기 전에 배포 차이 검토가 필요하다. 실제 장비의 영상 수신·교착·재연결이나 모터의 안전 정지는 이 회귀 결과로 검증되지 않았다.

PF-01의 추적 수정과 위 세션 수정을 함께 복사한 `/tmp/fms-dev/stab-coord-20261205113941518`에서 기존 Docker Python과 의존성 경로를 사용했다. CUDA를 숨기고 Python 소켓 연결과 DNS를 차단한 상태에서 Target 초기화 7개, 기존 추적 계약 5개, 공간·세션 7개, 센서 25개를 실행했다. 43개가 통과했고 누락된 변환 모듈을 검사하는 센서 테스트 1개가 건너뛰었다.

Orca의 독립 런타임 검증은 기준 `5d6709e`에서 생성한 `stab-runtime` Worktree에 할당했다. Dispatch `ctx_fca0ecb5d0b5`는 `gpt-6.2-sol` high로 시작했다.

후속 PF-09 수정에서는 상태 스냅샷에 쓰던 카메라 수신·캡처 시각 및 epoch 검사를 대상 선택에도 재사용했다. 요청이 기존 샘플에 대해 승인되기 전에 검사를 적용한다. 공간·세션 테스트 9개가 통과했다. `/tmp/fms-dev/stab-preview-20261205114810523-session`에서 Stage C의 HTTP/WS 프로브를 다시 실행한 결과, 같은 프레임의 신선한 요청은 HTTP 200이었고 만료된 요청과 이전 epoch 요청은 HTTP 409였다. 연결이 끊겼을 때 WebSocket은 동일 revision에서 `LOST` 및 `STOP`을 보냈다. 오프라인 영상은 같은 샘플이 유지되는 동안 일시정지 후 수동 선택이 가능하다. 프레임 번호가 재사용되는 오프라인 seek 사이의 요청 식별자는 기존 API에 없다. [Stage C 재현](07_integration_runtime.md)

같은 런타임에서 추적 초기화 7개, 추적 계약 5개, 공간·세션 9개, 센서 25개를 다시 실행했다. 45개가 통과했고 기존 변환 모듈 의존 테스트 1개가 건너뛰었다. 이 런타임은 공유 소스에 이미 있던 장비별 설정을 사용했으며, Stage C의 별도 Worktree에는 그 설정이 없었다.
