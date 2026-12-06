# 29. 실환경 시험 중 프로세스·통신 상태 기록 (2026-12-06)

통신 구조 변경과 자동 재시작 기능은 만들지 않는다. 기록만 한다. 모터는 비활성 상태다(`--enable-motion` 없음, 모니터 서버에 모터 인터페이스 없음).

## 1. 14:22 모니터 서버·Relay 동시 종료 (사실)

- Windows `revrelay2.js`(PID 41844)와 모니터 `server.js`(PID 40160, robot-log ssh 40756)가 함께 종료됐다.
  - Relay 마지막 상태 기록은 14:22:51(`idle 32 paired 3267 refused 0 idle_drops 0`)이다.
  - stderr는 비어 있었다.
- Windows Application 로그에는 그 시각 앱 충돌 이벤트(Application Error)가 없다.
- Security 로그에는 프로세스 종료 감사(4689)가 켜져 있지 않아 기록이 없다. Exit Code는 남지 않았다.
- 같은 시각 Pinky `lock_watch`가 `poll failed TimeoutError`를 기록했고, 15:28:49 재기동 후 `poll recovered`였다. 그 사이에는 잠긴 타깃이 없어 robot_node가 돌지 않았다. 제어 판단에 미친 영향은 없다.
- 컨테이너 AI t4, publisher, revpool2, Pinky camera, bridge, lock_watch, ssh 터널(38984, 39060, 42432)은 살아 있었다.
- **추정 원인(미확정):** 두 프로세스는 에이전트의 PowerShell 도구 세션에서 `Start-Process -NoNewWindow`로 시작돼 그 콘솔에 묶여 있었다. 두 프로세스가 같은 초에 오류 출력 없이 끝났다. 따라서 충돌보다는 부모 콘솔·프로세스 트리 종료 쪽에 가깝다. 15:28 재기동부터는 `Win32_Process.Create`로 독립 실행했다. 이후에도 종료되면 아래 기록에 Exit Code가 남는다.

## 2. 운영 구조 영향 구분

| 구성 | 역할 | 실제 운영 구조에 있는가 | 종료 시 영향 |
|---|---|---|---|
| 모니터 `server.js` + publisher | 시험용 화면, 시나리오 | 없음(실험 도구) | 화면만 멈춤. Pinky 로그와 원본 스캔 기록은 계속된다. |
| Windows `revrelay2.js` + 컨테이너 `revpool2.py` + Pinky `ssh -R` 18769 | 통합 AI(컨테이너 `127.0.0.1:18868`)를 Pinky에서 부르기 위한 개발용 우회 | 없음. [16]: 컨테이너 포트 미게시, 재생성 금지 때문에 쓴 시험 경로다. 기존 18766 경로도 VS Code 포워딩 우회였다. | robot_node가 AI 입력을 못 받는다. 설계상 `communication_unavailable` 또는 `command_timeout` STOP이 나야 한다(통신 장애 시험에서 확인). |

- **결론:** 이번 종료는 임시 실험 환경 문제로 분류한다. robot_node는 `127.0.0.1:<port>`의 AI API만 부르고 모니터에 의존하지 않는다. Relay 자체도 운영 구조의 구성요소가 아니다.
- **운영에 남는 요구사항:** AI↔로봇 링크가 끊기면 제어가 STOP으로 떨어져야 한다는 점은 운영에도 그대로 해당한다. 운영 통신 경로는 아직 확정되지 않았다([16]).

## 3. 시험 중 기록 항목

| 항목 | 위치 | 주기 |
|---|---|---|
| Windows 프로세스 생존, 종료 시각, Exit Code(핸들 보유) | scratchpad `health-win.jsonl` (`health_win.ps1`) | 5 s |
| Relay 상태(idle, paired, refused, idle_drops), TCP 연결 수(18867 로봇, 18872 풀, 18871 publisher, 18870 화면) | 같은 파일 | 5 s |
| 컨테이너 AI t4, publisher, revpool2 생존(종료 시각은 감지 시각, Exit Code는 비자식 프로세스라 관측 불가) | 같은 파일 | 15 s |
| Pinky camera, bridge, lock_watch, robot_node, rec 생존과 종료 감지 시각(Exit Code 관측 불가), 18769/5000/5091 리스너 | Pinky `/tmp/pf-live-20261205/health.jsonl` (`health_pinky.py`) | 5 s |
| AI API 요청 성공률(robot_node 로그의 요청별 `http.status`, `http.error`) | 같은 파일(구간별), 시험 후 robot log 전체로 재계산 | 5 s |
| 원본 스캔(`raw-live3/<label>`) 파일 수·크기·갱신 나이, 제어 로그(`dry-current`) 크기·갱신 나이 | 같은 파일 | 5 s |

시험이 끝나면 이 기록으로 생존·종료·성공률을 집계해 이 문서에 추가한다.

## 4. 기록된 사건 (2026-12-06)

| 시각(Windows) | 사건 | 근거 |
|---|---|---|
| 15:28 | relay·모니터 재기동(세션과 분리 실행) | `health-win.jsonl` |
| 16:26:39–42 | ssh 터널 3개와 모니터 로그 수신 ssh 종료, Exit Code 모두 `0x000000FF`(ssh 연결 끊김) | 같은 파일. Pinky 전원 차단 시각과 맞는다. |
| 16:26 – 21:03 | Pinky 꺼짐. 충전기 분리 후 재부팅은 21:03:09. `/tmp`가 비워져 시험 파일과 Pinky 쪽 `health.jsonl`(15:33–16:26)이 사라졌다. | Pinky `uptime -s` |
| 15:28 – 21:24 | **Windows relay(9320)와 모니터(29092)는 종료 없이 유지**(Exit 이벤트 0). 컨테이너 AI t4·publisher·revpool 생존 1,325/1,325 표본. | `health-win.jsonl` |
| 21:04 | 기존 터널 반복 실행 루프가 `-L` 터널 두 개를 다시 열었다(37052, 17348). | 같은 파일 |
| 21:03:30 – | Pinky `127.0.0.1:18769`(역방향 터널)를 **끊긴 SSH 세션이 잡고 있다.** 해당 연결의 Windows 쪽 프로세스는 없다. 그래서 루프의 새 `ssh -R`은 `ExitOnForwardFailure`로 계속 실패한다. Pinky→AI 요청은 시간 초과다. | Pinky `ss -ltnpe`(session-1, 21:03:30), 연결 대조 |
| 21:23 | 모니터를 새 화면(RO 행 추가)으로 재시작(제가 한 정상 종료). 상태 기록기를 역할별 추적 방식으로 교체 | — |

- **14:22 종료 원인 판단 보강:** 세션과 분리해 다시 띄운 뒤에는 relay와 모니터가 6시간 동안 종료되지 않았다. 따라서 에이전트 셸 콘솔에 묶여 있던 것이 원인이었다는 추정을 뒷받침한다(직접 증거는 없음).
- **운영 구조와의 구분:** 이번 18769 점유는 개발용 역방향 터널 문제다(SSH 서버가 끊긴 클라이언트를 감지하지 못함). 운영 경로는 아직 미확정이라 해당 여부를 판단할 수 없다. 다만 robot_node는 이 상태에서 AI 입력을 받지 못하므로 `communication_unavailable`·`command_timeout` STOP으로 가야 한다. 통신 장애 시험 항목에 포함한다.
- 끊긴 세션 정리는 제가 만든 프로세스가 아니라서 승인을 받은 뒤에 한다.

## 5. 끊긴 SSH 세션 정리와 기록 보존 (2026-12-06 21:27–21:31, 승인 후)

**정리 전 재확인**
- 18769 리스너는 `session-1.scope` 소유였다(`ss -ltne`). 해당 세션 프로세스는 sshd 1449([priv])와 1705(`sshd: pinky`)다. 1705는 21:03:32 시작, 자식 없음(셸 없는 포워딩 전용).
- Pinky 22번 포트 연결 8개 중 7개는 Windows의 살아 있는 ssh 프로세스와 1:1로 대응했다.
- 대응이 없는 1개(peer 8515)는 재전송 타이머 8회, 송신 대기 6,348 B로 상대가 없는 연결이었다.
- 세션 대응: 5·10번 = `-L` 터널, 17·617번 = 로그 수신 tail, 46·59번 = 운용자 터미널, 701번 = 확인용 접속. 남는 세션은 1번뿐이었다.

**조치**
- `kill -TERM 1705`만 실행했다. 실행 전 cgroup이 session-1인지, 자식이 없는지 다시 확인했다. 다른 SSH, 운영 AI, ROS2, 로봇 프로세스는 건드리지 않았다.

**결과**
- session-1 종료, peer 8515 연결 소멸. 3 s 안에 기존 루프의 새 `ssh -R`(Windows 33788, Pinky session-723)이 18769를 다시 열었다.
- Pinky→AI `follow-input` 200 × 5(47–103 ms). 타깃 잠금 감시 21:27:10 `poll recovered`.

**파이프라인 확인(잠금 없는 Dry Run 15 s, label `chk-pipeline`)**
- robot_node 기록 622줄, 전부 Shadow 포함. 후보 A·B·C·E·R·RO가 모두 기록됐고, 잠금이 없으므로 모두 `target_unlocked` STOP이다.
- `rotation`에 R(gap 4.0°, 확보)과 RO(미관측 호 0.008 m, 확보)가 함께 기록됐다.
- AI 응답 200은 620/622. `actual_command` 비어 있지 않은 기록 0.
- 원본 LaserScan 12 s 기록(`raw/chk-pipeline/scans-000.npz`) 정상.
- `/mate1/cmd_vel` Publisher는 기존 시스템 노드(behavior_server, velocity_smoother, pinky_bringup)뿐이다. robot_node나 person_following Publisher는 없다. `/cmd_vel` Publisher는 0이다.

**재부팅 대비 기록 위치(운영 코드·배포 파일 변경 없음, 실험 스크립트만 변경)**

| 항목 | 위치 |
|---|---|
| 실행 코드(임시) | `/tmp/pf-live-20261205`(pkg 사본, dry_run2.sh, rec.sh, lock_watch3.py, health_pinky.py), `/tmp/pf-lidar-20261206/scan_recorder.py` |
| 제어 판단 로그 `dry-<label>.jsonl`, robot_node 콘솔 | Pinky `/home/pinky/pf-experiments/live-20261206/`(재부팅 후 유지). `/tmp/.../dry-current.jsonl`은 이 파일로의 링크다. |
| 원본 Scan | 같은 디렉토리 `raw/<label>/` |
| 상태 기록, 잠금 감시 로그 | 같은 디렉토리 `health.jsonl`, `lock_watch.log` |
| AI 서버 복사 1: 제어 로그 | 기존 경로(모니터 `robot-log` tail → publisher)로 시나리오 실행 중 컨테이너 `/tmp/fms-dev/unified-ai-t4/runs/<시각>_<시나리오>/robot.jsonl` |
| AI 서버 복사 2: 디렉토리 전체 | 각 시험 단계 후 `pull_pinky.sh`(ssh tar → 컨테이너 `results/live-20261206/pinky/`). 1회 확인: 2.0 MB, 11개 파일 |

**통신 장애 시험 준비**
- `comm_fail.ps1`은 시험용 relay(18867 소유 node)만 N초 일시정지했다가 재개한다.
- 3 s 사전 확인: 일시정지 → 재개 rc 0, 잠금 감시 `poll failed` → `poll recovered`, 이후 200 × 3.

## 6. 21:33–21:38 시험 무효: 카메라 서명 누락 (제 복구 오류)

- **현상:** 잠금 (14, 0) 기록 `dry-t14g0-213312.jsonl` 7,745줄 중 7,676줄이 `camera_stale_or_invalid`였다. TRACKING 6,412줄 중 6,408줄로, A·C·E·R·RO 모두 같았다.
- **원인:** 재부팅 후 카메라를 다시 띄울 때 `FOLLOW_ROBOT_PROFILE`·`FOLLOW_CAMERA_KEY_FILE` 환경변수를 빠뜨렸다(`~/person_following/README.md`에 명시된 실행 조건). AI 입력에 `camera_capture_signature`가 없어 robot_node(키 사용)가 모든 프레임을 거부했다. 안전 쪽으로 동작한 것이다.
- **조치:** 제 카메라 프로세스만 두 변수를 넣어 재시작했다(21:38, 로그 `$D/camera.log`). 서명이 있고 `camera_valid`가 True임을 3/3 확인했다. robot_node 최근 40줄은 `target_lost`(대상 재잠금 필요)이고 카메라 유효 39/40이다.
- 이 실행은 성능 평가에서 제외한다(무효 실행). 참고로 Pinky 시계는 컨테이너보다 약 3 s 늦다(NTP 동기화됨). 카메라 나이는 AI가 자체 시계로 계산해 93 ms로 정상이라 이번 원인은 아니다.

## 7. 통신 끊김 원인 분석 (21:39–22:00, 주행 전 확인)

사용자 지시: "통신 끊김이 계속 발생한다면 원인을 확인하고 안정적인 연결을 확보한 뒤 주행한다." 통신 구조는 바꾸지 않고 측정만 했다. 시각은 모두 각 장비 시계 기준이다. Pinky 시계는 Windows/컨테이너보다 약 3 s 늦다(통신 장애 시험의 정지 시작 시각으로 확인).

**측정 자료**
- robot_node 기록 `dry-t15g1-213929.jsonl`(21:39–22:00, 요청 단위로 중복 제거).
- Windows→Pinky ICMP 0.2 s 간격 `ping-win-pinky.log`(2,725회).
- 컨테이너 내부 AI 지연 `results/ai_probe.log`(5,701회).
- Windows `health-win.jsonl`(모니터 화면 접속 수).
- AI telemetry `runs/20261206T123936Z_v1_static_shadow/telemetry.jsonl`.

**HTTP 시간 초과(`communication_unavailable`): 공유 Wi-Fi 구간의 간헐적 지연**

| 구간 | 결과 |
|---|---|
| AI 서버 내부(컨테이너 loopback) | 5,701회 실패 0, 최대 12.6 ms. 서버는 원인이 아니다. |
| robot_node 30 s 구간 | 대부분 오류 0–2/약 590. 몰림 구간: 21:40:00(69), 21:44:30–21:45:00(79, 98), 21:46:00(38), 21:52–21:54(7, 2, 3), 21:58:20–21:59:07. 지속 30–60 s, 정상 구간은 수 분. |
| Windows→Pinky ICMP(터널·relay 미경유) | 100 ms 초과 22회, 200 ms 초과 7회. 같은 시각에 몰렸다: 21:52:18–21:54:19(최대 255 ms), 21:59:01–21:59:09 8회 연속 무응답 후 866 ms. |
| 같은 시각 robot_node | 21:58:58.3–21:59:07.0(Pinky 시계, 약 +3 s ↔ Windows 21:59:01–09) `communication_unavailable` 연속, 8.8 s. |
| 연결 이벤트 | Pinky 커널과 Windows WLAN AutoConfig 모두 해제·로밍 기록 없음(Pinky −61 dBm 5 GHz, power save off, Windows 84 %, 같은 AP ch 157). |
| 모니터 화면 가설 | 기각. 21:44:30–21:45:30(오류 177/1,128)과 21:58–21:59 구간에 UI 접속 0이었다. |

- 결론: ICMP와 HTTP가 같은 시각에 함께 지연·무응답된다. 원인은 relay, 터널, 모니터, AI가 아니라 Windows↔Pinky 공유 5 GHz 무선 구간이다(연결 해제 없는 수 초 단위 정체). Windows의 유선(<AI_SUBNET>.x)은 다른 망이라 대체 경로가 없다.
- 소프트웨어 구조 변경 없이 없앨 수 없다. 무선 환경(AP 위치·채널, 같은 AP의 다른 트래픽)을 바꾸는 일은 네트워크 변경이라 승인 대상이다.

**AI LiDAR `stale_lidar`: 통신 끊김과 별개인 상시 10–15 %**
- robot_node `upstream_lidar_valid=False`가 HTTP 오류와 무관하게 30 s마다 약 10 %(54–139/약 1,040)로 일정하다. v1 run AI telemetry: valid 1,740, `stale_lidar` 324, `lidar_unavailable` 115(총 2,179).
- 지연 분해(v1 run, 759 스캔):
  - 스캔 header → Pinky 브리지 수신: p50 101.5 ms, p90 103 ms. header가 스캔 시작 시각이라 한 바퀴 시간 그대로다. Pinky 내부는 안정적이다.
  - 판단 시점 `scan_age_ms`: p50 222, p90 312, p99 551 ms. 한도는 300 ms(`lidar_timeout_ms`·`max_scan_age_ms` 중 작은 값)다.
  - 한도 초과 298건: 마지막 스캔 수신 후 경과가 p50 125 ms, p90 216 ms다. 정상(≤ 250 ms) 구간은 p50 32 ms다. AI가 다음 스캔을 늦게 받은 경우다. AI는 브리지를 HTTP로 폴링한다(응답 후 35 ms 대기). 무선 지연이 더해지면 100 ms 스캔 + 폴링 + 추론 대기가 300 ms를 넘는다.
- 영향(현재 legacy 권한: 모든 STOP에서 해제): v1 dry run의 전진 후보 연속 구간 108개 중 98개가 `stale_lidar`로 끝났다. 평균 0.61 s, 최장 3.7 s, 1 s 이상 24개였다. 12-04 follow-continuous 종료 사유(`stale_lidar`)와 같다.
- 안전 한도(300 ms)와 `lidar_role: gate`는 바꾸지 않는다. 개선 후보(브리지 전송 방식·폴링 간격)는 통신 구조 변경이라 기록만 한다(PF-27).

**통신 장애 STOP 실측(무주행, 21:53)**
- `comm_fail.ps1 -Seconds 10`: Windows 21:53:14.135 relay 정지 → 21:53:24.157 재개.
- robot_node(Pinky 시계): 21:53:11.143 `camera_stale_or_invalid` → 21:53:11.148 `communication_unavailable`(TimeoutError) → 21:53:21.148 복귀(`target_lost`, 사람 없음). 지속 10.0 s, 그동안 armed False, `actual_command` 없음.

**기타**
- Pinky `health_pinky.py`가 21:37:45에 종료됐다. 카메라 재시작 중 비어 있던 pid 파일을 읽다 IndexError가 났다. 임시 스크립트만 고쳐(빈 pid 파일 = 미실행) 21:49 재시작했다. 21:37:45–21:49:33 사이 Pinky 상태 기록은 공백이다.
- 원인 분리용 Pinky→Windows ping은 Windows 방화벽이 ICMP 수신을 막아 응답이 없었다. 방화벽은 바꾸지 않았고 해당 ping은 종료했다.
