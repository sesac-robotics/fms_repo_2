# vision — YOLO11n-seg 좁은 길 주행

카메라 영상에서 바닥(통로, 클래스 `path` 하나)을 세그멘테이션 → 통로 중심과의 오차로 PD 조향 → `/cmd_vel`.
흰 판 벽 사이 **폭 22.5cm** 통로를 따라가고, 통로 위 장애물(지름 7cm 병)은 마스크의 '빈 곳'으로 찾아 틈이 로봇 폭(11cm)+여유보다 넓으면 비켜 가고 아니면 멈춥니다(BLOCKED).

모든 명령은 이 폴더(`cd vision`)에서 실행합니다.

## 파일

| 파일 | 내용 |
| --- | --- |
| `path_follow_core.py` | 판단 로직 (numpy·cv2만): 마스크 → 오차, PD 제어, 정지 판단, 장애물 회피(AVOID → PASS), 오버레이. **12-16 won5 판** (v3-r3 + 틈 폭 재기 보강, 옵션 끄면 v3-r3 과 같은 판단) |
| `path_follow_node.py` | PC 추론 주행 노드 (ultralytics .pt). PAUSED로 시작, Space로 주행 |
| `onnx_seg.py` | ONNX 추론 + 마스크 후처리 (onnxruntime만, 로봇용 — `to_robot/`에도 같은 파일) |
| `to_robot/` | 로봇에 올릴 것 전부: `path_follow_core.py`, `path_follow_onboard.py`(로봇 온보드 노드), `onnx_seg.py`, `path_v4.onnx` + 12-16 won5 모듈 (아래) |
| `to_robot/` won5 모듈 (12-16, 수정 없이 복사) | `camera_stability` 판단 안정화 · `floor_view` 윗부분 가리기 · `shadow_fill` · `wall_shadow` 그림자 · `lidar_guard` 라이다 명령 거부 (+ `lidar_pass_tracker`, `scan_geom`) · `aisle_drive` 비켜 가기 (+ `aisle_center`, `aisle_fusion`) |
| `offline_compare.py` | 12-16: 예전 판단(v3-r3) vs 새 판단을 같은 사진·ONNX 로 비교, 바뀐 사진만 `changed_sheet.jpg` |
| `pc_monitor.py` | 온보드 주행을 PC에서 보기 + Space로 주행 허가(하트비트). `--record` |
| `offline_test.py` | 찍어둔 사진으로 판단 확인 → `offline_result/`에 오버레이 + `contact_sheet.jpg` |
| `onnx_check.py` | ONNX 결과가 .pt와 같은 판단을 하는지 비교 |
| `snap_images.py` | 학습 사진 촬영 (미리보기 창에서 키 입력으로 한 장씩, `--no-gui` 가능) |
| `train_yolo.py` | 학습 (`--dataset`, `--name`) |
| `yolo11n-seg.pt` | 학습 시작용 사전학습 모델 (학습 결과 아님, 저장소엔 없음 — 자동 다운로드) |
| `old/` | 예전 버전 (path_follow_core v2·v3-r1·v3-r2·**v3-r3**, offline_test_v1, train_seg, capture_images, rotate_existing) |

## 데이터와 모델

| 데이터셋 | 내용 | 모델 |
| --- | --- | --- |
| `dataset/path_seg` | 넓은 길 46장 | `runs/segment/path_v1` (조기 종료로 실패), `path_v2` |
| `dataset/path_seg_v2` | + 좁은 길 | `path_v3` |
| **`dataset/path_seg_v3`** | + 장애물(병) 사진, 165장 (위 사진 모두 포함) | **`path_v4` (현재)** — mask mAP50 0.995 / mAP50-95 0.983 |

- 저장소에는 **현재 것만** 올립니다: `dataset/path_seg_v3`, `runs/segment/path_v4`(best.pt, best.onnx, 학습 곡선). 옛 데이터셋·모델(v1~v3), 검증 기록(`val*`), `last.pt`, 주행 영상, 오프라인 결과 이미지는 `.gitignore`로 뺐습니다
- 원본 사진: `dataset/raw`(넓은 길 50), `raw_narrow`(좁은 길 50), `raw_v4`(장애물 70). **이미 180° 회전된 상태**라 오프라인 시험은 `--rotate 0`(기본)
- 라벨: Roboflow [`sesac-ya4ua/narrow-road-test`](https://universe.roboflow.com/sesac-ya4ua/narrow-road-test) (CC BY 4.0), YOLO seg 형식. 새 사진을 더할 땐 Roboflow 프로젝트에 추가 → 새 버전으로 내려받아 `path_seg_v4` 등으로
- `yolo11n-seg.pt`(사전학습)는 저장소에 없고, 처음 학습할 때 ultralytics가 자동으로 받습니다

## 사용법

### 1. 사진 모으기 → 라벨 → 학습
```bash
python3 snap_images.py --out dataset/raw_new --topic /camera/image_raw --raw --rotate 180   # Space/s = 저장, q = 끝
# Roboflow에서 라벨 → YOLOv11 형식으로 받아 dataset/path_seg_vN/ 에 풀기
python3 train_yolo.py --dataset dataset/path_seg_v3 --name path_v5   # --name 은 기존 결과와 겹치지 않게 (덮어씀)
```

### 2. 오프라인 확인
```bash
python3 offline_test.py --model runs/segment/path_v4/weights/best.pt --images dataset/raw_v4 --out offline_result_v4
```

### 3. ONNX로 바꾸고 확인 (로봇용, 입력 320)
```bash
yolo export model=runs/segment/path_v4/weights/best.pt format=onnx imgsz=320
python3 onnx_check.py --pt runs/segment/path_v4/weights/best.pt --onnx runs/segment/path_v4/weights/best.onnx
```
ONNX는 `--conf 0.7` 기준(벽만 보이는 장면 오인 방지). PC CPU 약 15~50ms, 로봇 약 105~140ms(~7fps).

### 4-a. PC 추론 주행 (로봇은 카메라·라이다만)
```bash
python3 path_follow_node.py --scan-front-deg 180 --robot-half-width 0.05 --v-max 0.04 --max-time 8 --record
```
`--model` 기본값은 `runs/segment/path_v4/weights/best.pt`.

### 4-b. 로봇 온보드 주행 (권장)
```bash
# PC → 로봇: to_robot/ 안의 4개를 로봇 ~/path_follow/ 로
scp to_robot/* <로봇>:~/path_follow/

# 로봇 터미널
ros2 launch pinky_bringup bringup_robot.launch.xml
ros2 launch pinky_aruco_parking picamera2.launch.xml        # 카메라 (mono8, 640x480)
cd ~/path_follow && python3 path_follow_onboard.py --model path_v4.onnx --scan-front-deg 180 --robot-half-width 0.05

# PC: 같은 ROS_DOMAIN_ID 로 맞춘 뒤 보기 + Space 로 주행 (창 닫거나 끊기면 1초 안에 로봇이 멈춤)
python3 pc_monitor.py --record
```
오케스트레이터(`../operator`)로 돌릴 때는 `--max-time` 없이 띄우고 pc_monitor에서 Space를 누르지 않습니다(하트비트를 오케스트레이터가 보냄).

### 4-c. 라이다 거부 · 비켜 가기 (12-16, 오케스트레이터 obstacle_avoid 용)
```bash
# 로봇 (to_robot/ 전부를 ~/path_follow/ 로). 하트비트 없으면 2Hz 로 쉼 → 계속 켜 둠
python3 path_follow_onboard.py --model path_v4.onnx --scan-front-deg 180 --robot-half-width 0.055 \
  --lidar-guard --avoid-planner --no-camera-contacts --corridor-cm 35 \
  --topic /mate4/camera/image_raw --scan-topic /mate4/scan --odom-topic /mate4/odom --cmd-topic /mate4/cmd_vel
```
- `--lidar-guard`: 카메라 명령을 0.6초 굴려 차체(바구니 포함) 외곽이 라이다 점과 1cm 안이면 완화·거부. 오도메트리 없으면 멈춤
- `--avoid-planner`: 빈 길 가운데 → 장애물 옆 틈 가운데 → 지나면 가운데 복귀 → 상태 `DONE` 으로 스스로 섬 (`--avoid-max-m` 넘으면 `LIMIT`). 통로 24~45cm 용
- `--no-camera-contacts`: aisle_drive 카메라 투영이 won5 카메라 값이라, 우리 picamera 로 확인 전엔 라이다만으로 비켜 감
- 새 기본값: 윗부분 가리기 0.40 · 마스크 정리 · 그림자 메우기 · 판단 안정화 켬 (`--hide-top 0`, `--no-clean`, `--no-shadow-fill`, `--no-camera-stability` 로 끔). `--known-width` 는 22.5cm 사진에서 AVOID 25장이 BLOCKED 로 바뀌어 기본 끔

## 상태와 안전

- 상태: `GO`(주행) / `AVOID`·`PASS`(장애물 비켜 가기) / `NUDGE`(라이다 정면 띠 모서리에 걸림 → 제자리 회전) / `BLOCKED`(지나갈 틈 없음) / `NO_PATH`(통로 없음, 통로 끝 카펫) / `OBSTACLE`(라이다 정면 띠에 물체)
- 정지: 통로 없음·너무 좁음·정면 장애물·영상 0.5초 끊김·하트비트 1초 끊김·종료(q, Ctrl+C)
- 라이다 정면 띠는 `--robot-half-width`(m)로 폭 지정 — 로봇 폭에 맞게 0.05 권장(기본 0.03은 옆벽 오인 방지용으로 좁게 잡은 값)
- 기하 한계: 22.5cm 통로 가운데에 7cm 병이 있으면 틈이 양쪽 7.75cm라 **지나갈 수 없음(BLOCKED)**. 병이 벽 쪽(벽에서 약 6.5cm 이내)일 때만 반대쪽으로 통과

## 남은 과제

- 장애물 회피 v3-r3 실주행 반복 검증 (병 벽 쪽 → AVOID→PASS→GO, 병 가운데 → BLOCKED)
- `pc_monitor --record` 영상은 실제보다 약 6배 길게 재생됨(저장 fps 5)
