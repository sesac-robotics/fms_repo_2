# Pinky Pro 사진 카드 추종

작업자가 든 사진 카드를 등록하면 Pinky Pro가 그 카드를 따라간다. 대상이 보일 때는 영상에서 얻은 방향·거리로 직접 조향하고, 시야에서 사라지면 마지막 관측 위치를 향한 경로를 팀 Nav2에 맡긴다. **사진 추종만 다루는 문서이며 기존 사람 추종 v2는 변경하지 않는다.**

[무주행 데모 따라 하기](photo/README.md#무주행-데모) · [구현 PR #12](https://github.com/sesac-robotics/fms_repo_2/pull/12) · [검증 결과](#현재-구현-및-검증-상태)

## 내 기여

사진 카드 추종을 팀 FM 미션에 연결했다. 로봇 영상 전송과 AI 서버의 카드 등록·추적, FM 명령을 받는 로봇 상태기계, 추종 모드 시작·종료와 Nav2 설정 적용·복원을 [PR #12](https://github.com/sesac-robotics/fms_repo_2/pull/12)에 묶었다.

| 설계 선택 | 이유 |
|---|---|
| `FOLLOW`: 거리·방향으로 직접 조향 | 움직이는 카드에 반응하는 동안 매 관측을 새 Nav2 목표로 보내지 않는다. 팀 혼합 모드의 직접 전진·조향은 Collision Monitor를 거친다. |
| `PURSUE`: 마지막 관측 위치까지 팀 Nav2 `FollowPath` | 카드 관측이 끊긴 뒤에도 마지막 위치까지의 이동은 기존 주행 스택에 맡긴다. 현재 팀 경로는 직선으로 만든다. |
| `SEARCH`: 양쪽 탐색 후 같은 대상 재인식 시 `FOLLOW` | 마지막 위치에서도 못 찾았을 때 탐색한다. 현재 직접 회전은 Collision Monitor를 우회하므로 실차 안전 검증 완료로 보지 않는다. |

## 전체 파이프라인

```text
Pinky 카메라 ─ UDP ─▶ FM ─▶ 공용 AI ─▶ 카드 추종 모델 서버
                           ◀─ found · 방향 · 거리 ───────┘
FM ─ FollowCommand ─▶ Pinky 추종 상태기계 ─▶ 직접 조향 / 팀 Nav2
```

## 디렉터리 구조

| 어디서 도나 | 무엇을 보나 | 어디부터 읽나 |
|---|---|---|
| Pinky Pro | 카메라 송신, 상태 전환, 속도·Nav2 명령 | [실행 안내](photo/README.md), [상태기계](photo/fsm.py) |
| FM·AI 서버 | 카드 등록·추적, 관측 전달 | [추종 모델 서버](../../../Servers/AI/follow/README.md), [FM 명령 수신부](photo/fms_link.py) |
| 로봇 미션 | 추종 전환·종료, Nav2 설정 적용·복원 | [farmmate_mission](../pinky_autonomy/farmmate_mission/README.md), [start_all.sh](../farmmate/start_all.sh) |
| 검증 코드 | ROS 없이 실행하는 가상 회귀 시험 | [Servers/AI/experiments/person_following_v3/photo](../../../Servers/AI/experiments/person_following_v3/photo/README.md) |
| 개발 기록 | 검증 방법·결과·한계 | [Docs/development/person_following_v3](../../../Docs/development/person_following_v3/README.md) |

## 실행 환경과 방법

- [CPU 회귀 검증](../../../Servers/AI/experiments/person_following_v3/photo/README.md): Python 3.12에서 실행한다. ROS·로봇·모델은 필요 없다.
- [Pinky Pi 무주행 카메라 시험](photo/README.md#무주행-데모): ROS 환경, Picamera2, 검출 모델이 필요하다.
- [FM·팀 Nav2 연동](photo/README.md#fm팀-nav2-연동): 준비 사항과 실행 명령은 사진 모드 안내에 모아 뒀다.

## 현재 구현 및 검증 상태

| 항목 | 기록된 결과 |
|---|---|
| 사진 추종 회귀 23개 · 옵션 20개 | PR #12 기준 통과 |
| FM·Nav2 모의 연동, 미션 전환·설정 복원 | PR #12 기준 통과 |
| `farmmate_mission` 빌드, 변경된 Python·쉘 구문 검사 | PR #12 기준 통과 |
| `main` 병합 후 실차 전체 주행, 벽 근처 `SEARCH` | 미검증 |

[테스트 실행 방법](../../../Servers/AI/experiments/person_following_v3/photo/README.md): Python만으로 가상 입력을 넣어 사진 추종 회귀 장면 23개와 옵션·Nav2 인계·FM 명령을 확인한다. 테스트는 배포 폴더 밖에 있고 실제 로봇이나 ROS를 쓰지 않는다. 기존 결과는 [PR #12](https://github.com/sesac-robotics/fms_repo_2/pull/12)와 [팀 주행 기록](https://porygon.atlassian.net/wiki/spaces/PORYGON/pages/22347889)에 남겼다.

## 알려진 제한사항과 다음 검증

`person_following_v3/photo`는 기존 실행·배포 경로다. `run.sh`, Python 모듈명, ROS 토픽 및 명령행 옵션은 그대로 사용한다.
