# 사람 모드 (`./run.sh person`)

사람(키 1.7 m)을 로봇 카메라로 직접 찾아 따라간다. 맵과 Nav2 없이 LiDAR VFH로 장애물을 피한다.
**혼자 실험용이다. FMS 연동에는 쓰지 않는다** (연동은 [사진 모드](../photo/README.md)만).

**이 폴더(`person/`)만으로 실행·개발할 수 있다.** 전체 안내는 [../README.md](../README.md), 동작 명세는 [`SPEC_person.md`](SPEC_person.md), 공통 동작은 [`SPEC_common.md`](SPEC_common.md).

## 동작 흐름

```text
Picamera2 → YOLO26n(NCNN) → fsm.step → /cmd_vel → pinky_bringup
            /scan, /odom ↗
```
- WAIT → FOLLOW(박스 크기·위치로 전진·회전) → PURSUE(사라진 지점까지 VFH로 이동) → SEARCH(떠난 쪽으로 최대 360° 회전)
- 다시 찾을 때 옷 색으로 같은 사람인지 확인한다.
- 쓰는 모듈: `main.py`, `config.py`, `fsm.py`, `vision.py`, `sensors.py`, **`vfh.py`**, `fms_link.py`(가짜 FM 장면 시험용), `recorder.py`, `viewer.py`, `ncnn_adapter.py`

## 실행 방법

1. **[노트북] 회귀 시험:** `bash tests/run_tests.sh` (전부 ok여야 함)
2. **[노트북 → Pinky] 복사:** 이 폴더와 모델 폴더 `yolo26n_ncnn_model/`을 Pinky에 복사한다.
3. **[Pinky] 최초 1회:** `bash setup.sh`
4. **[Pinky] bringup** (터미널 하나에서만):
   ```bash
   export ROS_DOMAIN_ID=12
   ros2 launch pinky_bringup bringup_robot.launch.xml
   ```
   Nav2는 켜지 않는다.
5. **[Pinky] 무주행 → 주행:**
   ```bash
   ./run.sh person --view 8080            # dry run (안 움직임)
   ./run.sh person --drive --view 8080    # 주행
   ```
- **비상 정지:** `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist {}`
  - bringup에는 `cmd_vel` 타임아웃이 없어서, 프로그램이 강제로 죽으면 마지막 속도가 남는다.

## 주요 옵션 (기본값)

모든 값은 `--옵션-이름 값`으로 바꿀 수 있다. 전체 목록과 뜻: `config.py` `OPTIONS`, `SPEC_common.md` H.

| 옵션 | 기본값 | 뜻 |
|---|---|---|
| `--drive` | 꺼짐 | 켜야 `/cmd_vel`을 낸다 (없으면 dry run). FMS 연동(`--fms N`)은 사진 모드만 쓴다 |
| `--view` | 0 | 브라우저 화면 포트 (예: 8080) |
| `--max-lin` / `--max-ang` | 0.08 m/s / 0.3 rad/s | 속도 상한. 0.10 m/s, 0.5 rad/s를 넘으면 실행 거부 |
| `--stop-height` | 0.75 | 박스 높이가 화면의 이 비율이면 멈춤 (정지 거리) |
| `--person-height` | 1.7 m | 거리 계산용 사람 키 |
| `--stop-dist` / `--hard-stop` | 0.35 / 0.15 m | 정면 장애물이 이 안이면 전진 멈춤 (PURSUE 중에는 `hard-stop` 안에서만) |
| `--vfh-look` / `--vfh-margin` | 1.0 / 0.07 m | VFH가 보는 거리, 몸 여유 |
| `--pursue-timeout` | 15 s | PURSUE 기한에 더하는 여유 |
| `--search-deg` | 360° | SEARCH 최대 회전 |
| `--seconds` | 0 | 0이 아니면 그 시간 뒤 종료 |

사진 모드 전용 옵션(`--team-nav2`, `--pursue-max-lin`, `--pursue-hold`, `--yield-wait`, `--depth-reason`)은 이 폴더에 없다. `--fms N`은 코드에 남아 있고 가짜 FM 서버 장면 4개로 시험하지만, 실제 연동에는 쓰지 않는다.

## 검증 상태

| 항목 | 결과 |
|---|---|
| 노트북 가짜 세계 (사람 장면: `person_corner`, `person_near`, `trap`, `fuzz` 짝수 15개) | ✅ 통과 |
| 같은 장면을 가짜 FM 서버로 (`fms+person_corner`, `fms+person_near`, `fms+trap`, `fms+fuzz:2`) | ✅ 통과 |
| 이전 버전 바닥 추종 (`approach.py`, mate5, 12-10) | ✅ 20초 |
| 이 폴더 코드 로봇 dry run / 실주행 | ❌ 미실시 |

## 알려진 문제와 제한사항

- **사람 전신이 보이려면 3.5~4 m가 필요하다.** 축소 농장 맵에는 사람이 들어갈 수 없어 실험용으로만 남겼다. 카메라 각도가 쉽게 바뀌고, 바뀌면 다리만 보인다.
- **처음 잠금:** 처음 대상을 잡을 때는 옷 색 비교가 없어서, 사람처럼 보이는 다른 그림도 잠길 수 있다.
- **LiDAR에 안 보이는 것은 못 피한다.** LiDAR는 바닥에서 12.5 cm 높이만 본다. 낭떠러지, 낮은 턱은 안 보이고 다른 Pinky는 실제보다 작게 보인다. 대책 검토: `SPEC_exceptions.md`
- **VFH 한계:** 맵이 없어서 지금 LiDAR에 보이는 장애물만 피한다. 동작 상세는 `SPEC_person.md` E.
- **보정값:** 카메라 위치 `camera_x` 3.5 cm와 카메라 높이 6.5 cm는 위키 값이고, 실측하지 않았다.
