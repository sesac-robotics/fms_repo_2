# Pinky Pro 연동과 안전 검증 범위

| 범위 | 상태와 근거 |
|---|---|
| 오프라인 분석과 GPU 회귀 | **Offline Verified**. 25개 영상의 양쪽 5,836프레임에서 제어 관측이 STOP이고 입력은 무효였다. |
| 운영 AI 프로세스와 API | **부분 확인**. `strawberry-ai`의 기존 PID 163907과 루프백 18766의 `GET /health` 200을 비교 후에도 확인했다. 별도 로컬 FastAPI/WS 검증은 대상 선택 응답과 카메라 연결이 끊겼을 때의 STOP을 포함한다. |
| 카메라와 센서 | **오프라인만 확인**. 합성 MJPEG reconnect의 시퀀스 초기화, epoch 증가 및 오래된 캡처 거부가 통과했다. 운영 카메라·센서 터널 포트는 앞선 점검에서 연결을 거절했다. 독립 환경의 projection·calibration·scan-sync 연결 테스트는 장비 로컬 `mate1.yaml` 부재로 정지했다. |
| Pinky와 ROS2 | **Blocked**. 지정 IP `<PINKY_IP>`의 TCP/22가 재확인에서도 시간 초과됐다. Windows는 출발 주소 `<AI_HOST_IP>`와 기본 경로 `<GATEWAY_IP>`를 선택했다. ROS2 노드, 네임스페이스, 센서 토픽, TF 및 제어권은 장비에서 조회하지 못했다. |
| Follow Controller | **프로토콜 오프라인 확인**. 운영 디스크 스테이징 복사본은 이전 lock generation과 operator sequence를 HTTP 409로 거부했다. 실제 로봇 응답·명령 만료·Watchdog 동작은 미검증이다. 별도 dry-run 변환 모듈 부재로 해당 테스트 1개를 건너뛰었다. |
| 모터·실제 주행 및 최종 P0 | **Pending User Approval / Not Verified**. 실제 주행, 모터 명령 및 제어권 변경은 별도 승인과 정상적인 읽기 전용 장비 연결이 필요하다. |

합성 장애에서는 만료된 수신·캡처와 이전 epoch를 거부하고, 연결 단절 시 이전 lock은 역사적 값으로 남기면서 대상 상태를 LOST로 내보냈다. 운영 디스크 스테이징 복사본의 추가 제어 경로와 실제 장비 전 구간의 전송·시간 정합은 별도의 검증 대상이다. [운영 환경 점검](00_environment_audit.md) · [합성 연결·제어 실험](07_integration_runtime.md) · [독립 QA](09_independent_qa.md)

TCP 접속이 복구되면 신뢰할 수 있는 장비 호스트 키를 먼저 확인한다. 읽기 전용 실기 단계는 운영 카메라 및 ROS2 토픽·TF 인벤토리, 프레임과 LiDAR의 시각 기준, 기존 안전 노드와 명령 소유권 확인 순서로 진행한다. 연결·인증·시각 정합을 확인한 뒤 기존 관측 인터페이스의 dry run 여부를 판단한다. 실기 전체 안전 판정은 이 절차와 별도 승인된 제어 검증 뒤에만 기록한다.
