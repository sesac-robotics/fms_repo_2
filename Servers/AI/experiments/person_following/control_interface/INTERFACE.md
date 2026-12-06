# Target Information과 Pinky Pro Controller

## 연결

기존 `POST /api/sessions`에서 영상·로봇을 선택한다. `GET /api/sessions/{key}/latest` 및 WebSocket `/api/sessions/{key}/ws`의 `telemetry`가 관측이다. 세션 시작 전 값은 `null`이다. 기존 로컬 인증과 WebSocket 토큰을 사용한다. Controller 구현에 필요한 필드의 자료형과 조건은 `GET /api/target-information/schema`에서 받을 수 있다. `POST /api/sessions/{key}/settings`는 양의 `desired_distance_m`을 받아 세션에 반영한다. 재시작 기본값은 `person_following/control.yaml`에 둔다.

## 좌표와 값

| 필드 | 의미 |
| --- | --- |
| `robot_id`, `frame_index` | 세션의 로봇 식별자와 증가하는 프레임 번호 |
| `timestamp`, `capture_utc` | 영상에서는 미디어 경과 초와 `capture_utc=null`. ROS2에서는 Image header의 epoch 초와 ISO 8601 시각 |
| `bbox`, `center_x`, `center_y` | 원본 영상 픽셀 좌표. 상자는 `[left,top,right,bottom]`, x는 오른쪽, y는 아래쪽 |
| `normalized_center_error`, `image_region` | `(center_x - width/2)/(width/2)`. 오른쪽이 양수, 왼쪽이 음수, 절댓값 0.15 이하가 CENTER |
| `bearing_deg`, `bearing_valid` | 왜곡 보정한 카메라 광학 좌표의 수평 각도. 오른쪽이 양수. 해당 해상도의 보정값이 없으면 각도는 `null` |
| `distance_m`, `distance_valid`, `distance_method` | ROS2의 `camera_lidar_fusion`은 로봇 베이스 원점에서 표적 군집까지 수평 거리 중앙값. 영상의 `bbox_area_exploratory`는 기존 Static 회귀 추정값 |
| `desired_distance_m`, `distance_error_m` | 목표 거리와 `distance_m - desired_distance_m`. 거리가 유효할 때 계산하며, 양수는 더 멀고 음수는 더 가까움 |
| `alignment_needed`, `distance_reduction_needed` | 방향 오차와 거리 오차의 허용폭을 각각 넘는지 표시. 영상에서는 CENTER 구간을 방향 표시의 기준으로 사용 |
| `data_age_ms`, `distance_age_ms` | AI Server에서 계산한 이미지와 스캔의 경과 밀리초. 미디어 재생에서는 각각 `null`. LiDAR 경과 시간은 스캔 첫 빔부터 계산 |
| `lost_direction`, `loss_reason`, `last_seen` | 시야 경계 쪽의 최근 수평 움직임으로 구한 카메라 기준 추정과 마지막 관측. 마지막 유효 거리는 `last_seen.last_valid_distance`에 시각 및 측정 방식과 함께 보관 |

카메라 오른쪽이 양수인 방향각과 ROS2 베이스의 반시계 방향이 양수인 yaw는 서로 다른 좌표를 사용한다. Controller는 확인한 카메라 장착 방향과 프레임 변환을 적용해 `angular.z`의 부호와 오차를 정한다. 광축을 정면으로 맞춘 카메라에서 오른쪽 오차는 음의 yaw를 뜻한다.

## 상태와 정지 조건

| 상태 | 현재 위치 및 거리 | Controller 입력 |
| --- | --- | --- |
| TRACKING | 현재 선택된 대상의 관측만 사용. 거리나 각도 계산 실패 시 해당 값은 `null` | 신선한 ROS2 영상, 보정 각도, 유효한 융합 거리를 모두 확인 |
| LOST / RECOVERY_CANDIDATE / UNINITIALIZED | 현재 위치와 거리, 각도와 거리 오차는 `null`. 이전 관측은 `last_seen`에서 확인 | STOP |
| 스트림 오류 / 오래된 관측 | 오래된 스캔은 거리와 오차를 무효화. 이미지 자체가 오래되면 현재 관측을 비움 | STOP |

`ALIGN`은 방향 정렬이 필요함을, `REDUCE_DISTANCE`는 정렬 후 양의 거리 오차가 허용폭을 넘음을, `HOLD`는 두 상태에 해당하지 않음을 뜻한다. 가까워진 경우 후진 여부는 주행 담당자가 별도로 설계한다. `control_input_valid`는 관측 제공 가능 여부이며 공간의 통행 가능 여부는 Controller가 판단한다. Controller는 장애물·충돌 검사와 속도 한계를 적용해 최종 `linear.x` 및 `angular.z`를 결정한다. 연결 끊김, 대상 상실, 센서 이상, 프레임 갱신 중단에는 Controller의 독립 watchdog이 정지를 유지해야 한다. `controller_guard.py` 예제는 관측 상태만 반환한다. 새 연결마다 watchdog을 초기화한다.

## ROS2 접속과 최소 현장 확인

도킹 기록에서는 `/scan`과 `rplidar_link`를 관측했다. 팀 저장소의 실물 bringup은 `sllidar_ros2`를 포함하고 URDF는 `base_link → rplidar_mount → rplidar_link`와 카메라 장착 링크를 정의한다. Gazebo 브리지의 `camera/camera_info`는 시뮬레이션 설정이다. 이번 GPU 컨테이너에는 ROS2 CLI와 Pinky 실물 그래프가 없었으며, 로봇별 카메라 Image·CameraInfo 발행, 광학 TF 및 타임스탬프는 현장 확인이 남아 있다.

1. 고정된 Pinky 한 대에서 `ros2 topic list -t`와 `ros2 topic info --verbose <확인한 토픽>`으로 Image, CameraInfo, LaserScan의 발행 노드와 타입을 확인한다. `ros2 topic echo <토픽> --once --field header`로 세 센서의 프레임과 시각을 확인한다. CameraInfo의 해상도, K와 D가 같은 raw 영상에 대응하는지 확인한다.
2. `ros2 run tf2_ros tf2_echo <camera_optical_frame> <scan_frame>` 및 `ros2 run tf2_ros tf2_echo <base_frame> <scan_frame>`로 두 변환을 확인한다. 센서 및 AI 서버 시계를 맞추고, 스캔 시작·끝과 이미지 시각의 최대 차이가 기본 80ms 이내인지 기록한다.
3. `person_following/ros_streams.example.yaml`의 값을 확인한 이름으로 채운다. `FOLLOW_STREAM_CONFIG`로 해당 파일을 지정한 뒤 Phase 8 모니터를 연다. 정지 상태에서 알려진 위치의 정면·좌·우 표적, 다른 사람이나 장애물이 겹치는 장면, 센서 연결 중단을 각각 확인한다. 명확한 단일 표적에서만 거리 유효성이 올라오고, 모호하거나 오래된 입력에서는 STOP이 유지되는지 본다.

융합 구현은 유효 범위의 연속 빔을 분리하고 TF와 왜곡 모델을 사용해 영상에 투영한다. 대상 상자의 안쪽 하단과 일치하는 단일 군집만 통과시키고, 다른 검출 상자와 겹치거나 거리 연속성이 깨지면 무효화한다. 유효 거리에는 서로 다른 스캔 두 개가 필요하다. 스캔 중 개인별 빔의 운동 보정과 장착 오차는 현장 검증 범위에 포함한다.

- [제조사 실물 bringup](https://github.com/pinklab-art/pinky_pro/blob/main/pinky_bringup/launch/bringup_robot.launch.xml)
- [실물 도킹 센서 기록](https://porygon.atlassian.net/wiki/spaces/PORYGON/pages/8945678)
- [ROS2 LaserScan 정의](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/LaserScan.msg)
- [ROS2 CameraInfo 정의](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/CameraInfo.msg)
