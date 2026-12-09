# Strawberry Inference Module

- `strawberry_pipeline.py`: 딸기 검출·추적(BoT-SORT), 병해 2단계 분류, 딸기 밖 반점 묶기, 3단계 숙성도 분류(`미숙`/`반숙`/`완숙`/`미정`) 파이프라인
- `config_current.json`: 카메라별 모델 가중치 경로 및 판정 임계값 설정 (`STRAWBERRY_WEIGHTS_DIR` 기준 상대 경로)
- `botsort_gmc.yaml`: 딸기 추적용 BoT-SORT 설정

가중치 파일(`.pt`)은 저장소에 포함하지 않습니다. 서버 실행 전 `STRAWBERRY_WEIGHTS_DIR`을 가중치 기준 폴더로 지정하세요.
