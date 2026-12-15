# 배포 준비

현재 검증 대상은 `feature/person-following`의 로컬 수정본이다. 운영 AI는 `/tmp/phase12-worker-ai`의 별도 배포본을 사용하며, 운영 API에는 lock generation, operator sequence, capture signature와 별도 안전 경로가 있다. [배포 차이](07_integration_runtime.md#baseline-and-deployment-comparison)

1. 읽기 전용 장비 확인이 가능해지면 운영 AI·Pinky의 실제 배포 리비전, 소스 해시, 설정 경로와 서비스 소유권을 기록한다. 장비별 보정 및 연결 값은 승인된 장비 로컬 경로에서 읽어 검증한다.
2. 운영 스냅샷의 별도 복사본에 추적과 세션 수정을 이식하고, 운영 전용 API·시그니처·안전 경로의 계약을 다시 검증한다. 로컬 전체 파일을 운영 복사본에 덮어쓰면 확인된 운영 전용 계약을 잃을 수 있다.
3. 동일한 영상과 구성으로 격리 회귀를 실행한다. 카메라 단절, 만료된 미리보기, 예외 종료, 이전 lock generation 거부, 제어 STOP을 실제 배포 형태의 복사본에서 확인한다.
4. 사용자에게 배포 대상, 영향, 관찰 지표와 검증된 롤백 아티팩트를 제시한다. 기존 AI 운영 변경, Pinky 파일 쓰기, 프로세스 재시작, 제어권 변경과 모터·주행 검증은 각각 승인된 범위에서 진행한다.

[실기 상태](09_pinky_safety.md) · [롤백 기준](rollback_guide.md)
