# farmmate — 로봇(Pinky) 위에서 도는 우리 것

Pinky 원본(`Hardware/Mate/pinky_*`, 로봇의 `~/pinky_pro`)은 고치지 않고, 그 위에 이 폴더를 로봇의 `~/mateN/` 으로 넣어 빌드한다.
2026-12-07 로봇 mate2 `~/mate2/` 에서 실제로 돌고 있는 것과 같은 코드 (src 파일 md5 일치).

```
Hardware/Mate/farmmate/          → 로봇 ~/mateN/
├─ mate.env.example   로봇마다 다른 값 견본 → 로봇에서 mate.env 로 (git 에 안 넣음)
├─ build.sh           처음 한 번 / 코드 바뀌면:  ./build.sh
├─ start.sh           켜기:  ./start.sh  (끄기 Ctrl+C)   ·   ./start.sh slam  지도 만들기
├─ stop.sh            다른 창에서 끄기 (모터 토크 풀고 정상 종료)
├─ bt/                회전(Spin) 없는 Nav2 BT (바구니 달린 로봇만, bt/README.md)
└─ src/
   ├─ farmmate_bringup/     scripts/start_mate (켜는 순서) · launch/mate_bringup.launch.xml (원본 bringup 에 /mateN 이름표)
   ├─ farmmate_navigation/  launch/ Nav2 · SLAM, maps/farm, scripts/make_mate_nav2_params (Pinky 원본 Nav2 설정 → /mateN 용)
   └─ farmmate_robot/       보고 노드: 배터리(MB) · 위치(MP) · 이벤트(ME) → 관제
메시지 farmmate_msgs  = src/farmmate_msgs (관제도 이것을 빌드)
```

## 켜면 일어나는 일 (`./start.sh`)
1. `mate.env` 읽음 (예: mate2 · 도메인 10 · 지도 farm · 시작 위치 C2) → `~/pinky_pro` 원본 + `~/mateN` 불러옴
2. 원래 Pinky bringup 이 이미 켜져 있으면 멈춤 (모터 · 라이다를 서로 잡지 않게)
3. ① **bringup** Pinky 원본 그대로 + 이름표 `/mateN` → `/mate2/scan` · `/mate2/odom` · `/mate2/cmd_vel` · `/mate2/tf`
4. ② **Nav2** Pinky 원본 `nav2_params.yaml` 을 켤 때마다 읽어 `/tmp/nav2_mateN.yaml` 로 바꾸고 START_POSE 를 넣음 → 켜자마자 위치를 앎. 90초 안에 주행 노드가 안 켜지면 한 번 다시 켬
5. ③ **보고 노드** 배터리 · 위치 · 이벤트를 관제로

끌 때: Ctrl+C 또는 `./stop.sh` → 모두 Ctrl+C(SIGINT) → 10초 → TERM → 5초 → KILL. `kill`/`pkill` 로 바로 죽이면 모터가 잠긴다.

## 관제와 주고받는 것 (ROS_DOMAIN_ID=10, 이름표로 구분)
| 방향 | 내용 |
|---|---|
| 관제 → 로봇 | 노드 순서 경로 (Nav2 `/mateN/navigate_through_poses`) · 도킹 `/mateN/dock` (`farmmate_msgs/Dock`, 로봇 쪽 서버는 아직 없음) |
| 로봇 → 관제 | 배터리 `BatteryStatus` · 위치 `RobotPose` · 이벤트 `RobotEvent` |

## 넣기 · 켜기
넣기: 로봇에서 배포 브랜치 `deploy/mate` 를 clone → `./build.sh` (`Docs/robot_deploy.md` 2장).  켜기: 로봇에서 `~/mate2/start.sh`
