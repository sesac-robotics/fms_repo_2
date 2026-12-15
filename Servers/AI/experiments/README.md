# experiments (Person Following V1 오프라인 평가·시험)

모델 선택, 튜닝, 오프라인 재생, 단위 시험 코드다. 운영 패키지는 [`../person_following`](../person_following/README.md)이다.

> **운영 코드가 import하는 실험 디렉토리 모듈(이동·삭제 금지)**
> - `detection/evaluate_deimv2.py`: DEIMv2 어댑터(`person_following/detector.py`가 사용)
> - `reid/target_tracking/io_data.py`, `pipeline.py`: 추적·대상 잠금 공용 로직(`settings.py`가 경로를 추가)
> - `reid/models/adapters.py`: OSNet 등 Re-ID 모델 로더

```text
experiments/
├── detection/            # DEIMv2·RT-DETR·YOLO 탐지 평가와 분석
├── tracking/             # 추적기 비교·하이퍼파라미터 튜닝 (configs/: 후보 설정 YAML)
├── reid/                 # Re-ID 데이터 준비·라벨링 도구·모델 비교
│   ├── event_driven/         # Re-ID 실행 정책(Hybrid) 비교
│   ├── recovery_optimization/# 대상 복구 임계값 최적화
│   ├── target_tracking/      # 대상 중심 추적 실험 (+ 운영 공용 모듈)
│   └── models/adapters.py    # 공식 가중치 로더 (checkpoints/, upstream/, deps/는 Git 제외)
├── sensor_fusion/        # 카메라–LiDAR 결합·브리지 단위 시험, 라이브 측정
└── person_following/
    ├── control_interface/    # follow-input 계약·세션 수명·대상 식별 단위 시험
    ├── robot_control/        # 컨트롤러·제어권·Shadow·모터 안전 단위 시험, 로그 재생·Shadow 보고 도구
    ├── lidar_audit/          # 기록 스캔 감사, RPLIDAR SDK 원시 캡처 도구
    ├── benchmark.py, calibrate.py, report.py, stabilization_regression.py   # 오프라인 실행·거리 보정·회귀
```

## 실행 원칙

- 데이터·결과·모델은 `Servers/AI/{data,results,models}`에 두며 Git에서 제외한다.
- 평가에 쓴 원본 영상과 대규모 결과는 저장소에 없다. 재현하려면 각 하위 README에 적힌 입력을 따로 준비해야 한다.
- `stabilization_regression.py`의 기본 이력 경로(`/root/fms_repo_2/...`)는 개발 컨테이너 기준이다.
- 단위 시험은 모델·GPU·로봇 없이 실행된다. 명령은 [person_following README](../person_following/README.md#시험-모델gpu로봇-불필요)를 본다.
- `test_motor_node_stub.py`와 `test_robot_node_stub.py`는 ROS와 vendor 드라이버 대역을 써서 실제 하드웨어 없이 실행된다.
- Confluence 게시 스크립트(`publish_comparison.py` 등)는 환경 변수의 계정 정보를 쓴다. 저장소에는 자격 증명이 없다.
