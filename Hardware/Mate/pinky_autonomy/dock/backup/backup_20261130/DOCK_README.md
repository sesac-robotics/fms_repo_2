# 후면 도킹 코드 (V자 스테이션 · 선반) — 2026-11-27 병합

| 하고 싶은 것 | 명령 |
| --- | --- |
| 선반 도킹 (확정값 기본) | `python3 dock.py --target shelf` |
| V자 도킹 | `python3 dock.py --target v` |
| 모의 실행 (로봇 안 움직임) | 위 명령 뒤에 `--dry-run` |
| 실시간 인식 확인·정확도 측정 | `python3 dock_live.py --target shelf` (`m` 키) |
| 저장한 스캔으로 인식 시험 | `python3 dock_offline.py --target shelf scans/*.csv --rotate` |
| 대상별 옵션·기본값 보기 | `python3 dock.py --target shelf --help` |

예전 명령(`sdock_dock.py`, `vdock_dock.py`, `*_live.py`, `*_offline.py`)도 그대로 되고, 같은 동작을 한다.
기록 파일도 예전 이름에 이어서 쌓인다: V = `vdock_runs.csv`, `vdock_trace/`, `vdock_meas.csv` / 선반 = `sdock_*`.

## 파일

| 파일 | 내용 |
| --- | --- |
| `dock.py` | 도킹 노드 (상태: IDLE → ROTATE/APPROACH → FINAL → DONE, 실패 시 BACKOFF 최대 2번) |
| `dock_live.py`, `dock_offline.py` | 실시간 확인, 오프라인 시험 |
| `dock_targets.py` | **대상별 기본값** (정지 거리, 겨냥점, 회전 이득, 옆 보정, 스캔 겹침 등) — 값 바꿀 때 여기만 |
| `dock_ctrl.py` | 제어 법칙 (접근·마지막 구간 명령 계산) |
| `vdock_core.py`, `sdock_core.py` | V 인식, 선반 인식 (numpy만) |
| `scan_geom.py` | 두 인식이 같이 쓰는 기하 함수 (점 변환, 덩어리, 직선 분할·피팅) |
| `dock_draw.py` | 화면 그리기, 스캔 CSV 읽기 |
| `vdock_ctrl.py`, `vdock_dock.py`, `sdock_dock.py` 등 | 예전 이름 호환용 (몇 줄짜리) |
| `backup_20261127/` | 병합 전 원본 9개 그대로 |

## 확정 설정 (dock_targets.py)

| | V | 선반 |
| --- | --- | --- |
| 정지 거리 `--d-stop` | 19.7cm (라이다–꼭짓점) | 6.3cm (라이다–앞면, 바구니가 선반 안) |
| 정렬 검사 `--d-gate` / 빠져나옴 `--d-backoff` | 33 / 50cm | 30 / 45cm |
| 겨냥점 `--look` / 회전 이득 `--k-w` | 8cm / 1.5 | 15cm / 1.0 |
| 옆 보정 `--lat-bias` | 0 | −0.7cm |
| 정지 중 스캔 겹침 `--stack` | 1 | 10 |
| 마지막 구간 최대 이동 | 20cm | (d_gate − d_stop) + 5cm |

공통: `--yaw-bias 2.9`(라이다 장착 치우침), 속도 상한 0.04m/s · 0.6rad/s.

## 병합 검증 (2026-11-27)

- 인식: 저장 스캔 10개 × 회전 4방향 × 설정 조합, 6170개 결과가 병합 전과 바이트 단위로 같음
- 도킹 노드: ROS 없이 폐루프 시뮬레이션(V 5개, 선반 6개 출발 조건) — 매 프레임 상태·명령(v, w)·추정값·주행 기록 파일이 모두 같음 (회차 요약의 시각 열만 다름)
- 실시간·오프라인 도구: 측정 결과·표 값·이미지 80장이 같음
