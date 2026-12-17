# extras: 지금 안 쓰는 것

실행(`run.sh`, `main.py`), 배포, 회귀 시험 어디에서도 이 폴더를 쓰지 않는다.
지우지 않고 모아 둔 것이다. 더 이상 필요 없으면 이 폴더를 통째로 지우면 된다.

| 파일 | 원래 무엇 | 왜 안 쓰나 |
|---|---|---|
| `nav_slam.launch.py`, `nav_slam.yaml`, `slam_params.yaml` | 사람 모드: 맵을 만들면서(SLAM) Nav2로 이동하는 실험 | slam_toolbox가 죽고 CPU가 370~394%/400이라 보류 (`SPEC_person.md` 8) |
| `nav_mapless.launch.py`, `nav_mapless.yaml` | 사람 모드: 맵 없이 odom만으로 Nav2 이동하는 실험 | 장애물을 못 피함, 원인 미확인 (`SPEC_person.md` 8). Nav2는 사진 모드 전용이 됨 |
| `usage.py` | Pinky CPU·메모리·온도 기록 도구 | 추종 실행과 무관. 부하를 잴 때만 따로 실행 |
| `SPEC_fms_split.md` | FMS 연동 코드를 어떻게 나눌지 정리한 설계 메모 (12-15) | 이미 구현 끝남 (`fms_link.py`). 기록용 |

## 다시 쓸 때

- 실행 파일은 자기 옆의 설정 파일을 찾으므로 이 폴더 안에서 그대로 실행된다.
  - `ros2 launch extras/nav_slam.launch.py`
  - `ros2 launch extras/nav_mapless.launch.py`
  - `./venv/bin/python extras/usage.py --seconds 180` → `extras/logs/usage_*.csv`
