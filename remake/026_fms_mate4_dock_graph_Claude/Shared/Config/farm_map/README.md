# farm_map 지도

관제 기본 지도. `Deploy/start.sh` 가 이 폴더를 쓴다 (`MAP_DIR`). 로봇 Nav2 지도는 `Hardware/Mate/farmmate/src/farmmate_navigation/maps/farm_map.*` (같은 그림).

| 파일 | 누가 읽나 | 내용 |
|---|---|---|
| `course_graph.json` | FM 서버 | 노드 45개 · 길 · 구역(zones) · 대기 노드 · 지점 · 충전소 PAD_1 ~ 4 |
| `farm_data.js` | 화면 | 같은 지도를 화면에 그리는 값 (벽 · 지점) |
| `farm_map.pgm` · `farm_map.yaml` | 로봇 Nav2 | 지도 그림 (0.02 m) |
| `graph.json` | `to_fm.py` | 도면에서 만든 그래프 원본 |
| `make_map.py` | 사람 | 도면 치수(cm) → `farm_map.pgm/yaml` · `graph.json` |
| `to_fm.py` | 사람 | `graph.json` → `course_graph.json` · `farm_data.js` |

## 다시 만들기
치수를 고치면 (`make_map.py` 위쪽 숫자):
```bash
cd Shared/Config/farm_map
python3 make_map.py     # → farm_map.pgm · farm_map.yaml · graph.json
python3 to_fm.py        # → course_graph.json · farm_data.js
```
그림이 바뀌면 로봇 쪽 `maps/farm_map.*` 에도 복사한다.

## 좌표
지도 m, (0,0) = 바깥 벽 안쪽 왼쪽 아래, +x 오른쪽, +y 위. 크기 3.12 × 2.87 m.
충전소 PAD_1 (2.85, 2.35) · PAD_2 (2.85, 2.15) · PAD_3 (2.85, 1.95) · PAD_4 (2.85, 1.75), 왼쪽(π)을 봄.

## 도면에서 정한 가정
- 가로 300 cm (= 25 + 250 + 25). 세로가 도면 합과 5 cm 달라 창고 ~ 재배지 사이를 55 cm 로
- 충전소 칸 크기는 도면에 없음 → 칸 16 × 깊이 26 cm, 오른쪽 벽 위부터 4칸
- 창고 안은 아직 안 정해짐 → 출구 안쪽에 노드 하나씩
