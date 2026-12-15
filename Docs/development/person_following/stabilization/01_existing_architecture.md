# 기존 사람 추종 시스템

```mermaid
flowchart LR
    Camera["오프라인 영상 · 라이브 카메라 · ROS2"] --> Source["Video / LatestVideo / RosVideo / FusionVideo"]
    Source --> Session["Session worker · 최신 관측과 미리보기"]
    Session --> Following["Following.process"]
    Following --> Detector["DEIMv2-Pico · 원본 좌표의 사람 박스"]
    Detector --> Tracker["Gated Deep OC-SORT"]
    Tracker <--> Encoder["AppearanceGate · OSNet 임베딩"]
    Tracker --> Target["Target · 최초 지정, 유지, 상실, 재인식"]
    Target --> Geometry["방향 및 거리 관측"]
    Sensor["LiDAR · TF · 시간 정합"] --> Geometry
    Geometry --> Snapshot["Session.snapshot · 유효 기간 검사"]
    Snapshot --> API["FastAPI · latest / WebSocket / preview"]
    API --> Consumer["Follow Controller 인터페이스"]
```

| 경계 | 코드와 데이터 |
|---|---|
| 프레임 취득 | `video.py`의 `Video`는 파일을 순차 디코딩한다. `LatestVideo`는 한 슬롯을 교체한다. `RosVideo`와 `FusionVideo`는 별도 ROS 또는 카메라/LiDAR 정합 경로를 제공한다. |
| 세션 | `api.Service`는 모델을 공유하고 세션 목록을 관리한다. `Session.run`의 세션별 스레드는 `pipeline_lock` 아래서 프레임을 처리한다. 관측과 이미지는 `condition`으로 보호한다. 모델 추론 직렬화는 `Models.lock`이 담당한다. |
| 탐지 | `detector.Detector.frame`이 DEIMv2 어댑터 결과를 받고 `io_data.valid_detections`가 화면 경계와 유효 좌표를 검사한다. 이후 단계의 `detection_index`는 이 프레임의 검출을 참조한다. |
| 추적과 대상 확인 | `Following.process`가 초기 후보를 준비한 후 `GatedDeepOCSORT.frame_with_gate`에 프레임과 박스를 준다. `AppearanceGate`가 조건을 보고 OSNet 호출 여부를 정한다. `Target.step`은 트랙·임베딩을 사용해 현재 잠금 증거와 복구 후보를 계산한다. |
| 거리와 방향 | `Following.information`, `sensor_fusion.Fusion`, `control.controls`가 대상 증거·신선도·거리와 방향 유효성을 조합한다. LiDAR 전방 여유 거리는 사람까지 거리의 대체값으로 사용하지 않는다. |
| 전달과 만료 | `Session.snapshot`이 읽는 시점의 나이와 센서 유효성을 다시 평가한다. `api.py`의 조회·WebSocket은 관측 및 이미지와 때에 따라 STOP 의도를 전달한다. |

로컬의 `ObservationWatchdog`는 ROS용 관측을 검사하는 명령 발행 없는 예제다. 실제 Pinky에서 사용하는 ROS2 네임스페이스, Nav2·모터 제어권, Watchdog과 장애물 검사 위치는 장비 확인 전까지 미검증이다. 실제 운영 디스크 복사본에는 로컬에 없는 안전 모듈도 있으므로 이 다이어그램은 확인한 AI 코드 및 인터페이스를 나타낸다.
