# 사진 카드 추종 회귀 시험

팀 `main`의 사진 추종 코드를 가상 카메라·LiDAR·FM 메시지·Nav2로 실행한다. **실제 로봇, ROS 설치, 카메라, 지도, 모델 파일은 필요 없다.** 사람 추종 v2는 시험 대상이 아니다.

## 실행

저장소 루트에서 Python 3.12로 실행한다.

```bash
python3 -m venv Servers/AI/experiments/person_following_v3/photo/.venv
Servers/AI/experiments/person_following_v3/photo/.venv/bin/python -m pip install -r Servers/AI/experiments/person_following_v3/photo/requirements.txt
Servers/AI/experiments/person_following_v3/photo/.venv/bin/python Servers/AI/experiments/person_following_v3/photo/run_tests.py
```

## 확인 범위

| 시험 | 확인하는 것 |
|---|---|
| 회귀 장면 23개 | 기존 기준값과 관측·상태 전환·속도 명령·종료 로그가 같은지 비교 |
| 추종 옵션 20개 | 설정과 입력 검증, 추종 옵션에 따른 동작 |
| Nav2 인계 14개 | 직접 제어와 Nav2 사이 명령 소유권, 명령 만료·취소 |
| FM 명령 검사 18개 | START·UPDATE·PAUSE·STOP, 갱신이 끊겼을 때 정지 |

`golden.sha256`는 기존 사진 추종 시험의 기준값이다. 비교가 어긋날 때는 자동 갱신하지 말고 어느 관측이나 명령이 달라졌는지 먼저 확인한다. 가상 Nav2는 실제 경로 계획과 충돌 회피를 검증하지 않는다. 실차 주행, 카메라 추론 품질, 실시간 ROS 통신은 이 시험으로 검증되지 않는다.

[추종 개요](../../../../../Hardware/Mate/person_following_v3/README.md) · [기존 구현·검증 PR #12](https://github.com/sesac-robotics/fms_repo_2/pull/12)

## 코드 검사

재배지 IO와 같은 Ruff 규칙(`E/F/W/I/B/UP`)과 Black 120자 기준을 쓴다. 저장소 루트에서 실행한다.

```bash
test_dir=Servers/AI/experiments/person_following_v3/photo
"$test_dir/.venv/bin/python" -m pip install -r "$test_dir/requirements-lint.txt"
"$test_dir/.venv/bin/python" -m ruff check "$test_dir"
"$test_dir/.venv/bin/python" -m black --check "$test_dir"
```

기존 로봇·AI 실행 파일에도 같은 기준을 점검했다. 기존 Ruff 41건과 Black 정리 대상은 이 변경에서 그대로 두고, 실행 로직을 서식 변경과 섞지 않았다.
