# Person Following V1 개발 문서

V1 사람 추종 개발 과정의 기록이다(2026-11 ~ 2026-12). 코드 안내는 다음 두 README에 있다.

- [Servers/AI/person_following/README.md](../../../Servers/AI/person_following/README.md)
- [Hardware/Mate/person_following/README.md](../../../Hardware/Mate/person_following/README.md)

## 먼저 볼 문서

| 문서 | 내용 |
|---|---|
| [stabilization/10_final_report.md](stabilization/10_final_report.md) | 오프라인 안정화 최종 보고 |
| [stabilization/02_issue_registry.md](stabilization/02_issue_registry.md) | 문제 목록(PF-xx)과 상태 |
| [stabilization/01_existing_architecture.md](stabilization/01_existing_architecture.md) | 기존 구조 분석 |
| [stabilization/22_architecture_safety_controller.md](stabilization/22_architecture_safety_controller.md) | 제어 구조 A–E와 안전 컨트롤러 |
| [stabilization/25_occlusion_coverage.md](stabilization/25_occlusion_coverage.md), [26_e_shadow_integration.md](stabilization/26_e_shadow_integration.md) | occlusion-aware 경로 규칙과 E Shadow |
| [stabilization/28_rotation_shadow_analysis.md](stabilization/28_rotation_shadow_analysis.md) | 회전 후보 R/RO 분석 |
| [stabilization/31_motion_test_plan.md](stabilization/31_motion_test_plan.md) | 실기 모터 시험 계획과 첫 구동 결과 |
| [stabilization/32_follow_policy_review.md](stabilization/32_follow_policy_review.md), [33_follow_policy_implementation.md](stabilization/33_follow_policy_implementation.md) | 제어권 정책(F, transient_pause), 모터 정지 경로와 Bus Watchdog |
| [stabilization/deployment_guide.md](stabilization/deployment_guide.md), [rollback_guide.md](stabilization/rollback_guide.md) | 배포·복구 절차 |

## 공개용 정리 내용

- **주소·경로 치환:** 네트워크 주소와 개인 PC 경로는 `<PINKY_IP>`, `<AI_HOST_IP>`, `<AI_SUBNET>`, `<GATEWAY_IP>`, `<WORKSPACE>`, `<USER_HOME>`으로 바꿨다.
- **빼낸 내용:**
  - 임시 sudoers 설정 명령
  - 에이전트 사용 내역 문서
  - LiDAR 감사의 원시 스캔 JSON과 히트맵 이미지(실험 산출물). 본문이 참조하는 그림 한 장만 남겼다.
- **열리지 않는 링크:** 일부 문서의 `tools/deepstream`, `tools/dev`, `.agent-runs/` 링크는 이 브랜치에 없다. DeepStream 실험과 개발 보조 도구는 V2 계열 브랜치에서 다룬다. `.agent-runs/`는 로컬 산출물이다.
- **기록 시점:** 문서 속 시각, PID, 세션 기록은 당시 기록이다.
