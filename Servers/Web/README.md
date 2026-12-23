# Web 서버

브라우저와 관제 서버(FM) 사이의 **입구**입니다. 화면 파일을 보내고, 로그인을 확인한 요청만 FM에 전달합니다. FastAPI로 만들었고 코드는 `server.py` 하나입니다.

```mermaid
flowchart LR
    W[작업자 휴대폰] -- HTTP --> S[Web 서버 :8000]
    A[관리자 PC] -- HTTP --> S
    S -- HTTP --> F[FM 서버 :8100]
    S --- D[(web.db<br/>로그인 기록)]
```

FM 서버는 같은 PC에서만 접속할 수 있습니다. 그래서 휴대폰과 다른 PC는 반드시 Web 서버의 로그인 확인을 거칩니다. 화면은 [GUI 문서](../../GUI/README.md)에서 볼 수 있습니다.

## 하는 일

| 주소 | 권한 | 하는 일 |
|---|---|---|
| `/login`, `/login/admin`, `/logout`, `/me` | - | 로그인과 로그아웃, 내 정보 |
| `/api/config`, `/api/state` | 로그인 | 지도 설정, 로봇과 작업의 현재 상태 |
| `/api/tasks`, `/api/tasks/{id}/...` | 로그인 | 작업 요청, 취소, 상하차 완료, 추종 조작 |
| `/camera/{robot\|cctv}/{id}` | 로그인 | 카메라 영상(MJPEG) 중계 |
| `/api/robots/{id}/home` | 관리자 | 로봇을 충전소로 복귀 |
| `/api/farm/{id}/control` | 관리자 | 지붕, 에어컨, 히터 조작 |
| `/api/logs`, `/api/history` | 관리자 | 로그, 지난 작업 |
| `/api/cctv/...`, `/api/strawberry/...` | 관리자 | CCTV 탐지 기록, 딸기 검사 결과 |
| `/users` | 관리자 | 작업자 계정 |
| 그 밖의 주소 | - | 화면 파일 (`GUI/`) |

순찰 요청과 충전소 복귀 권한, 자기 작업인지는 FM 서버가 확인합니다.

## 구현에서 신경 쓴 점

- **요청한 사람을 속일 수 없게:** 브라우저가 보낸 사용자 정보는 쓰지 않고, 로그인 기록의 이름과 권한으로 덮어써서 FM에 보냅니다.
- **로그인 정보 보호:** 로그인 쿠키는 JavaScript로 읽을 수 없게(`HttpOnly`) 했습니다. DB에는 쿠키 값 대신 SHA-256 해시만 저장합니다.
- **다른 사이트에서 온 요청 차단:** 쿠키에 `SameSite=Lax`를 적용하고, 데이터를 바꾸는 요청은 JSON 형식만 받습니다.
- **정해진 파일만 공개:** 화면 폴더의 HTML과 js, css, fonts만 보냅니다. 서버 코드나 DB 파일은 받을 수 없습니다.
- **관제 서버가 꺼져도 알기 쉽게:** FM에 연결되지 않으면 이유를 담아 503으로 답하고, 카메라 자리에는 "영상 없음" 그림을 보냅니다.
- **영상은 저장하지 않고 바로 전달:** FM에서 받은 영상을 그대로 흘려보냅니다.

## 실행

보통은 [`Servers/FM/fms.sh`](../FM/README.md#실행)가 FM 서버와 함께 켭니다. 화면만 볼 때는 따로 켤 수 있습니다.

```bash
# 저장소 맨 위에서
python3 -m venv .venv
.venv/bin/pip install fastapi "uvicorn[standard]" httpx
cd Servers/Web
MAP_DIR=../FM/map ../../.venv/bin/python server.py
```

`http://localhost:8000/index.html`을 열면 로봇 없이 동작하는 모의 모드가 나옵니다.

| 환경 변수 | 기본값 | 뜻 |
|---|---|---|
| `WEB_HOST` | `127.0.0.1` | 접속을 받을 주소. 다른 기기에서도 쓰려면 `0.0.0.0` (`fms.sh`의 기본값) |
| `WEB_PORT` | `8000` | Web 서버 포트 |
| `FM_PORT` | `8100` | FM 서버 포트 |
| `ADMIN_KEY` | 개발용 키 | 관리자 로그인 키. **실제로 쓸 때는 꼭 바꿉니다.** |
| `WEB_DB` | `server.py` 옆 `web.db` | 로그인 기록 파일 |
| `MAP_DIR` | 없음 | 지도 폴더 |

## 한계

- 통신이 암호화되지 않은 HTTP이므로 믿을 수 있는 내부 네트워크에서만 사용해야 합니다.
- 로그인 시도 횟수를 제한하지 않습니다.

## 문제 해결

| 증상 | 확인할 것 |
|---|---|
| 다른 기기에서 안 열림 | `WEB_HOST=0.0.0.0`인지, 방화벽이 열려 있는지 (`sudo ufw allow 8000/tcp`) |
| 화면은 열리는데 503 오류가 남 | FM 서버가 켜져 있는지, `FM_PORT`가 같은지 |
| 관리자 로그인이 안 됨 | `ADMIN_KEY` 값 |
