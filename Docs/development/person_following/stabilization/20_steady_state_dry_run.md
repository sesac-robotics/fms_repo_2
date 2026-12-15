# 정상 상태 Dry Run (2026-12-06 00:32–00:38 KST)

## 구성
- **Pinky** `/tmp/pf-live-20261205/pkg`: 설치본과 다른 파일은 `robot_node.py`(`18cc7442`)와 `bridge.py`(`7a578977`, Nagle 수정 `6beef5d` 포함) 두 개뿐이다. `~/person_following`은 변경하지 않았다.
- **AI 18868**: `/tmp/fms-dev/unified-ai-t3`, `TA-PP/unified-ai` `6beef5d`.
- **robot_node**: `--enable-motion` 없이 실행했다(motor publisher 없음, armed 0, 발행 0). Target 9, generation 0.
- **기록**: robot `dry-steady1.jsonl`(10,074건, 300 s), AI `ai-steady1.jsonl`(`/latest` 4 Hz, 1,200건). 분석은 `steady_stats.py`.
- **조건**: 사람이 정면 약 1.8 m에 정지해 있었다. 전 구간이 전진 후보가 나와야 하는 구간이다.

## 결과

| 지표 | 0–160 s (링크 정상) | 0–300 s 전체 | 이전 기준선 |
|---|---|---|---|
| poll 성공 | 100% (오류 0, 연결 1개 유지) | 93.5% (TimeoutError 323) | 94.9% (12.4분) |
| 300 ms 초과 관측 공백 | **0** (최대 143.5 ms) | 13 (최대 35.9 s) | 102 (최대 5.5 s) |
| API 지연 p50/p95/p99 | 22.5 / 40.7 / 58.7 ms | 22.7 / 42.1 / 69.6 ms | 새 연결 p50 94 ms |
| Clock RTT p50/p95/p99 (AI) | 39.5 / 56.5 / 78.7 ms | 41.7 / 63.6 / 123.2 ms | 약 107 ms |
| Camera age (로봇, capture→결정) p50/p95/p99 | 126.7 / 185.5 / 217.0 ms | 127.3 / 190.4 / 233.5 ms | 약 180 ms |
| Local LiDAR age p50/p95/p99 | 150.0 / 194.9 / 202.7 ms | 150.1 / 194.9 / 202.7 ms | — |
| AI LiDAR observation age p50/p95/p99 | 233.3 / 304.3 / 332.8 ms | 234.9 / 318.6 / 461.2 ms | — |
| Camera valid (로봇) | 99.8% | 84.4% | 22.4–34.1% |
| Local / AI LiDAR valid | 50.6% / 46.1% | 48.9% / 37.6% | — |
| Observation valid | 99.98% | 85.1% | — |
| Joint valid = FOLLOW 후보 비율 | 25.9% | 21.0% | 0% (커버리지) |
| 최장 연속 FOLLOW | 1.1 s | 1.1 s | — |
| FOLLOW↔STOP 전환 | 685 | 982 | — |
| `camera_stale_or_invalid` | 5회, 0.3 s | 32회, 2.47 s | 기록의 65.9% / 77.6% |
| `stale_lidar` | 139회, 7.25 s | 200회, 10.5 s | AI 자체 표본 70% |
| `communication_unavailable` | 0 | 13회, 64.1 s (단절 3회) | 0 / 39 |
| `local_lidar_invalid` + `insufficient_lidar_coverage` | 412+402회, 110 s | 602+584회, 163 s | 커버리지 실패 |

**LiDAR가 양쪽 모두 유효한 동안의 FOLLOW:** 1,530건 중 1,513건(98.9%)이 FOLLOW였다. 나머지는 odometry 9건, 로컬 LiDAR 8건이다.

결론: 링크가 정상인 동안 통신과 카메라 경로는 목표(300 ms 초과 공백 0)를 달성했다. 전진 후보를 막는 원인은 아래 세 가지다.

## 남은 원인
1. **LiDAR 커버리지(환경)**: 45초 probe에서 450 스캔 중 209개가 실패했다. 실패는 전부 base 기준 **+15°~+22°** 구간의 무반사(`inf`) 빈틈 때문이다.
   - 실패 시 빈틈은 p50 6.5°, 통과 시 5.0°이며 기준은 6.0°다.
   - 빈틈 양쪽 가장자리 거리는 1.7 m와 1.2 m다.
   - 사람이 없을 때도 같은 방향(+20°)에 빈틈이 있었다. 로봇 방향을 바꾸면 빈틈이 이동하고 통과율이 93%가 된다(문서 17).
   - 기준 완화는 하지 않는다. 환경(반사체 배치 또는 로봇 방향)으로 확인할 예정이다.
2. **Windows Wi-Fi 구간 단절**: 15:35:47–15:36:09 UTC(21.5 s), 15:36:29–15:37:05 UTC(35.9 s), 15:37:44 UTC 이후 8.9 s, 세 번 끊겼다. 같은 시간 AI 쪽 카메라와 LiDAR도 끊겼다.
   - 단절이 생긴 구간: Windows 쪽 무선 구간에서만 문제가 보였다.

     | 측정 | 결과 |
     |---|---|
     | Windows→AP ping | 6% 손실, avg 57 ms, max 310 ms |
     | Windows→Pinky ping | avg 133 ms, max 548 ms |
     | Pinky→AP ping | avg 9.6 ms, max 41 ms |
   - Pinky 쪽은 정상이었다. 커널·Wi-Fi 이벤트가 없고, 메모리·CPU 압박이 없으며, 로컬 scan·odom이 유효했다.
   - ssh 터널 프로세스는 모두 유지됐다(끊김이 아니라 정체).
   - Windows 유선(<AI_SUBNET>.x)은 로봇 LAN과 다른 망이다.
   - 로봇은 `communication_unavailable`로 STOP했고, 자동으로 재연결(324회)해 정상 사유로 돌아왔다. arming은 없었다.
3. **AI `stale_lidar`(구조적)**: 스캔 헤더 시각부터 Pinky 수신까지가 이미 약 150 ms다(10 Hz 스캔 시작 시각 기준). 여기에 링크 약 50 ms가 더해져 AI 측 나이 p95가 304 ms로 300 ms 제한에 걸친다. 제한 완화는 하지 않는다.

## 안전 확인
- **모터 출력**: armed 0, 발행 명령 0. `actual`은 전부 `motion_disabled`였다.
- **재시도와 watchdog**: 재시도가 있어도 단절 중 관측은 모두 STOP이었다. 오래된 응답을 재사용한 사례는 없었다. 단절 중 카메라 유효가 거짓이고, `communication_unavailable`이 64 s 지속됐다.
