# 사진 카드 추종

Pinky 카메라 → FM(UDP 5000) → FM AI → FM `/mateN/follow_cmd` → 추종 제어. 추종 상태는 `/mateN/follow_status`로 보고한다.

## 실행

팀 FM과 로봇의 ROS 도메인을 맞추고, `farmmate_msgs`, `farmmate_mission`을 빌드한다. 로봇 `mate.env`에서 `FOLLOW=true`, `FM_HOST=<FM 주소>`를 설정한다. `start_all.sh`는 FM 등록 요청 때 `cam_udp.py`, 추종 START 때 `run.sh`를 실행한다. 카메라를 비전 노드와 공유하므로 추종 시험에는 `VISION=0`을 쓴다. 현재 공통 설정은 `obstacle_avoid: true`이므로 비전 노드가 없을 때 장애물 우회가 동작하지 않을 수 있다.

```bash
# mate2: 팀 Nav2·미션 실행. FM START를 받으면 실제 주행
~/fms_repo_2/farmmate/start_all.sh

# 수동 실행 예시 (팀 Nav2와 FM 사용)
cd ~/fms_repo_2/person_following_v3/photo
python3 cam_udp.py 2 --to <FM주소>
# 다른 터미널: FM START 후 주행
./run.sh --fms 2 --ns /mate2 --team-nav2 1
# 무주행 확인은 --dry-run 추가
```

추종 AI 서버 설정과 실행은 저장소의 `Servers/AI/follow/README.md`를 참조한다. 단독 카메라 인식 실행은 `./run.sh --view 8080`, 실제 주행은 `--drive` 옵션을 사용한다. 단독 Nav2 실행에는 `nav_map.launch.py`, 지도 및 환경 설정이 필요하다.

## 동작과 설정

- WAIT → FOLLOW: 카드 인식값으로 직접 조향한다.
- PURSUE: 마지막 관측 지점까지 직선 경로를 만들어 팀 Nav2 `FollowPath`에 전달한다. 추종 목표 도착 허용 값은 3cm다.
- SEARCH: 마지막 지점에서 카드를 못 찾으면 양쪽 90°를 탐색하고, 재인식하면 FOLLOW로 전환한다. 제한 시간은 25초다.
- STOP·PAUSE 또는 FM 갱신 끊김 시 정지한다. 추종 전용 Nav2 설정은 `nav2_follow.yaml`이며 미션 노드가 적용·복원한다.
- FOLLOW 직접 조향은 Collision Monitor를 사용한다. **현재 시험 코드의 SEARCH 직접 회전은 이 감시를 우회한다.**

## 기록

`cam_udp.py --trace-file <새 파일>`과 `trace_follow.py`는 FM 추적 기능이 활성화된 환경에서 지연을 조사할 때 쓴다. 이 도구의 전송 시각은 촬영 시작 시각과 다르다. 추종 시험 코드는 별도 보관한다.

단독 실행은 기본 무주행이며, FM 연동은 `--dry-run`이 없고 FM START를 받으면 실제 주행한다. 자세한 옵션은 `./run.sh --help`로 확인한다.
