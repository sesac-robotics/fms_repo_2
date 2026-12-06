# Phase 8 작업자 추종 공간 정보

Pinky Pro Controller가 작업자의 상대 방향, 거리, 목표 거리와의 오차, 추적 상태 및 각 관측의 유효성을 받을 수 있도록 기존 AI Server의 FastAPI와 WebSocket을 확장했다. 기존 Phase 7 최종 Hybrid 설정 파일을 기본으로 읽으며, Phase 8 설정은 공간 정보에만 적용한다.

## 실행 및 검증

ZIP을 기존 AI Server 프로젝트 루트에 푼다. 이미 준비된 DEIMv2-Pico·OSNet 가중치, 기존 의존성, 승인 영상, Phase 4 초기화 및 Phase 6 거리 프로필이 필요하다.

```bash
FOLLOW_CONFIG=person_following/control.yaml python -m uvicorn person_following.api:app --host 127.0.0.1 --port 8000
FOLLOW_CONFIG=person_following/control.yaml python experiments/person_following/control_interface/validate_videos.py
python experiments/person_following/control_interface/test_spatial.py
python experiments/person_following/control_interface/report.py
```

모니터는 FastAPI와 WebSocket 지원 Uvicorn을 사용한다. 분석 재생성에는 Matplotlib과 jsonschema가 필요하다. 모니터에서 승인 영상을 선택하고 저장된 최초 대상을 사용해 세션을 연다. 목표 추종 거리 입력은 세션에 적용된다. 상실 이벤트 버튼을 누르면 최초 프레임부터 재생해 해당 프레임의 상태를 복원한다.

- [인터페이스 명세](INTERFACE.md)
- [Target Information JSON Schema](../../../person_following/target_information.schema.json)
- [실측 영상 결과](../../../results/person_following/control_interface/summary.csv)

기본 목표 거리 1.0m, 거리 허용폭 0.15m, 각도 허용폭 8°, ROS 이미지 나이 0.50초와 LiDAR 나이 0.25초는 변경 가능한 초기값이다. 현장 적용값은 제어 담당자와 좌표계 및 지연을 확인한 뒤 결정한다.
