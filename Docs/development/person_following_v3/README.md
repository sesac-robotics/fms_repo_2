# Person Following V3 사진 카드 추종 · 검증 기록

사진 추종의 구현·검증 기록이다. [팀원 Person Following V2](https://github.com/sesac-robotics/fms_repo_2/tree/feature/person-following-v2)의 파일이나 동작은 변경하지 않았다.

## 먼저 볼 문서

| 문서 | 내용 |
|---|---|
| [Pinky 사진 추종 개요](../../../Hardware/Mate/person_following_v3/README.md) | 데이터 흐름, 로봇·FM·AI의 책임과 진입점 |
| [사진 모드 실행 안내](../../../Hardware/Mate/person_following_v3/photo/README.md) | 카메라 무주행 확인, FM·Nav2 연동 |
| [CPU 회귀 시험](../../../Servers/AI/experiments/person_following_v3/photo/README.md) | 의존성 설치와 실행 명령 |
| [구현 PR #12](https://github.com/sesac-robotics/fms_repo_2/pull/12) | 기존 시험 범위와 미확인 항목 |

## 검증 범위

- Python 3.12 새 가상환경에서 가상 장면 23/23, 옵션 20개, Nav2 인계 14개, FM 명령 검사 18개가 통과했다. 기존 23개 장면의 기준값은 바꾸지 않았다.
- 가상 카메라·LiDAR·FM·Nav2 입력이므로 실차 주행, ROS 전송 지연, 카메라 인식 품질, 벽 근처 회피를 검증한 것은 아니다.
- PR #12 이후 실차 전체 주행은 미확인이다. `SEARCH` 직접 회전은 Collision Monitor를 우회한다.
