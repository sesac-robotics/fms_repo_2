# Servers

```
브라우저 ──HTTP──▶ Web 서버 :8000 ──HTTP──▶ FM 서버 :8100 ──ROS 2──▶ 로봇
```

| 폴더 | 내용 |
|---|---|
| [`FM/`](FM/README.md) | 관제 서버: 작업 할당 · 경로 · 교통 관제 · 로봇과 ROS 2 통신 |
| [`Web/`](Web/README.md) | Web 서버: 화면 파일 · 로그인 · `/api` 를 FM 에 중계 |
| `AI/` | AI 모델 추론. `AI/follow/` = 사진 카드 추종 모델 서버 (추종 노트북에서 9000번, 12-17) |

둘 다 `Servers/FM/fms.sh` 가 같이 켠다 (`ROS_DOMAIN_ID=10 Servers/FM/fms.sh 1 2`).
