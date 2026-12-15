# FarmMate 1cm 농장 지도 (`Shared/Config/farm1cm`)

`016_local_graph_final_Codex/app/mate_graph_click/`의 1cm 실측 지도(`farm.pgm`, `farm.yaml`, `286×250`셀, 해상도 `0.01m`, 원점 `(-1.352, -2.066, 0)`)와 그래프(`farm1cm_graph.json`, 노드 31개·간선 37개)를 FMS(`Servers/FM`, `Servers/Web`, `GUI`) 형식으로 재현 가능하게 변환한 지도 디렉토리입니다.

## 재생성 및 점검

```bash
python3 Shared/Config/farm1cm/to_fm_1cm.py
MAP_DIR="$(pwd)/Shared/Config/farm1cm" ./run.sh --self-test
```

## 생성 결과물

- `course_graph.json`: FM 서버용 그래프·구역 예약(`zones` 10개, 정원 1)·대기 노드(`H_M`, `H_G`, `M_A`, `M_I`, `M_B`)·형상별 간선 제한(`BASIC` vs `CARRIER_210`)·후진 주차(`MATE2_PARK → MATE2_PC → MATE2_START`)·점유 격자 SHA-256 해시 포함
- `farm_data.js`: Web/GUI SVG 도면(`toMm`/`fromMm` 변환, `map/farm.png` 오버레이, 18개 상자 랙, 구역 표시, 동일 노드 ID·좌표)
- `farm.png`: `farm.pgm`에서 생성한 1:1 픽셀 매칭 도면 이미지 (`Servers/Web`의 `/map/farm.png`로 서빙)
