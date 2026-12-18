# 사진 카드 추종

이 폴더는 FM과 팀 Nav2를 사용하는 사진 카드 추종 코드다. 실제 연동 흐름은 카메라 → FM → FM AI → `follow_cmd` → 로봇 추종 제어다.

- `photo/`: 카메라 송신, 추종 제어, FM·Nav2 연동, 설정 및 회귀 시험.
- `Servers/AI/follow/`: 추종 AI 서버는 저장소 루트의 `Servers/AI/follow/`에 있다.
- 미션 노드와 실행 스크립트: `Hardware/Mate/pinky_autonomy/farmmate_mission/`, `Hardware/Mate/farmmate/start_all.sh`.
- FM 연동 설명: `Docs/FMS_follow_proposal.md`.

팀 실행 시 `mate.env`의 `FOLLOW=true`로 추종을 활성화하고, 추종 카메라와 같은 카메라를 쓰는 비전 노드는 `VISION=0`으로 실행한다. FM 호스트는 환경에 맞게 `FM_HOST`로 지정한다. 비전 장애물 회피를 켠 설정에서는 비전 노드 가동 여부를 별도로 확인해야 한다. 설치 및 상세 옵션은 [photo/README.md](photo/README.md)를 참조한다.

현재 시험 코드에서 FOLLOW는 충돌 감시를 거치지만 SEARCH 직접 회전은 충돌 감시를 우회한다. PURSUE는 팀 Nav2 `FollowPath`에 직선 경로를 전달한다. 실제 현장에서 회전 및 벽 근처 동작을 확인해야 한다.

로봇 없이 사진 모드 회귀 시험:

```bash
cd photo
bash tests/run_tests.sh
```

사람 모드와 별도 SLAM·맵 없는 Nav2 실험 코드는 이 브랜치에 포함하지 않는다. 이전 커밋 이력에는 보존되어 있다.
