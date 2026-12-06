# Phase 9 Target Information

`POST /api/sessions`에 설정의 `source_id`와 일치하는 `robot_id`를 등록한다. 기존 명령, 최초 대상 지정, 목표 거리 설정 API를 사용한다. `GET /api/sessions/{id}/latest`와 `/api/sessions/{id}/ws`는 기존 JSON envelope의 `telemetry`에 결과를 담는다. 첫 관측 전에는 `telemetry: null`, envelope의 `control_state: STOP`을 반환한다. 스키마 경로는 `/api/target-information/schema`다. Monitor의 WS는 원본 JPEG에 투영과 BBox를 캔버스에서 표시한다.

| 필드 | 의미 |
|---|---|
| `bbox`, `normalized_center_error` | 원본 영상의 xyxy와 화면 중심 오차. 기존 Detector 결과의 원본 이미지 좌표를 사용한다. 내부 추론 크기 480은 보정 해상도와 별개다. |
| `camera_bearing_deg` | 왜곡 보정 후 카메라 기준 방향각. 영상 오른쪽 양수. |
| `bearing_deg`, `bearing_reference` | `mjpeg_lidar` 모드에서는 로봇 기준 `atan2(y,x)` 방향각. 왼쪽 양수. 기존 소스는 `camera_optical_right_positive`를 사용한다. |
| `target_x_m`, `target_y_m`, `target_frame_id` | 기준 프레임의 측정 표면 좌표. mate1은 `base_link`를 사용한다. |
| `distance_m`, `desired_distance_m`, `distance_error_m` | `hypot(x,y)`, 목표 거리 기본 1 m, 현재 거리에서 목표 거리의 차이. |
| `camera_frame_id`, `camera_capture_ns`, `camera_clock_domain`, `camera_receive_ns` | 장치 프레임 번호, 촬영 시각과 시계 기준, AI 서버 수신 시각. ns 시각은 정확도를 위해 JSON 문자열이다. Track timeline의 `timestamp`는 수신 monotonic 기준 경과 시간이다. |
| `scan_header_ns`, `scan_receive_ns`, `scan_bridge_receive_ns`, `scan_frame_id`, `scan_time_s`, `time_increment_s` | 최초 광선의 ROS 시각, 수신 시각, 브리지 수신 시각(사용 시), 원본 프레임 ID와 scan timing. |
| `sensor_sync_valid`, `sync_difference_ms`, `fusion_reason` | 신선한 쌍의 시계 일치 여부, 촬영 시각 − 스캔 대표 시각(ms), 실패 원인. 스캔–카메라 쌍이 유효해도 TF와 연관성에 따라 거리는 실패할 수 있다. |
| `lidar_point_count`, `lidar_overlay` | 유효 군집의 점 개수. 각 시각화 점은 [scan_index, u, v, label]. 0 전체, 1 후보, 2 제외, 3 선택. |
| `distance_valid`, `distance_method`, `distance_invalid_reason` | 유효 시 거리 방식 `camera_lidar_fusion`. 융합 실패 시 거리, 거리 방식, 로봇 좌표와 로봇 bearing은 null. 오프라인은 기존 BBox 거리 디버그와 STOP. |
| `last_seen`, `lost_direction`, `last_valid_robot_observation` | 마지막 카메라 관측, 카메라 기준 LEFT/RIGHT/UNKNOWN, 마지막 유효 로봇 관측. 세 값은 추종 상실 이후에도 별도의 이력을 가진다. |
| `control_state`, `control_status`, `control_input_valid` | 새 모드의 준비 상태 STOP/FOLLOW_READY, 기존 상태 STOP/ALIGN/REDUCE_DISTANCE/HOLD, 입력 유효성. 정지 또는 상실 시에 과거 좌표를 명령에 사용하지 않는다. |
| `timing`, `processing_latency_ms`, `sensor_pipeline_latency_ms` | Detector, Tracker, Re-ID, Projection, Association, Timestamp Matching 지연. 센서 파이프라인 지연은 JPEG 디코딩, 매칭 대기와 추론·융합 계산의 합이다. |
| `camera_input_fps`, `lidar_frequency_hz` | 각각 수신 프레임 간격과 LaserScan 헤더 간격의 지수 이동 평균. 출력 FPS는 envelope의 `display_fps`. |

`max_sync_difference_ms` 100, 카메라·Scan 만료 300 ms, Scan Buffer 24, 매칭 대기 75 ms는 현장 초기값이다. 동기 검증은 같은 시스템 시간 기준에서만 활성화된다. 같은 스캔을 여러 프레임에서 사용하는 경우 고유 스캔 확인 횟수는 증가하지 않는다. `distance_error_m`는 제어 판단용 관측이다.

`FollowCommand` Dry-run은 실제 설치된 메시지 클래스에서 필드를 읽고, 확인된 Field Map에 있는 값만 직렬화한다. 실행 결과가 `FOLLOW_READY`여도 이 서비스에는 모터용 ROS Publisher가 없다.
