# Web 서버

화면 파일을 보내고, 로그인 · 계정을 맡고, `/api` 요청을 FM 서버에 넘긴다.

| 파일 | 하는 일 |
|---|---|
| `server.py` | Web 서버 전부 |

## 실행

보통은 `Servers/FM/fms.sh` 가 FM 서버와 같이 켠다. 따로 켜려면:
```bash
cd Servers/Web && WEB_HOST=0.0.0.0 python3 server.py
```
| 환경 변수 | 기본값 | 뜻 |
|---|---|---|
| `WEB_HOST` | `127.0.0.1` | 접속 허용 범위 (fms.sh 는 `0.0.0.0`) |
| `WEB_PORT` | `8000` | 포트 |
| `FM_PORT` | `8100` | FM 서버 포트 |
| `ADMIN_KEY` | `farm-2026` | 관리자 로그인 키 |
| `WEB_DB` | `server.py` 옆 `web.db` | 로그인 기록(출입증) 파일 (fms.sh 는 `Servers/FM/run/web.db`) |
| `MAP_DIR` | 없음 | 지도 폴더 (`farm_data.js` · 지도 그림) |

## 구현

```
브라우저 ──HTTP──▶ Web :8000 ──HTTP──▶ FM :8100
```
| 주소 | 하는 일 |
|---|---|
| `/login` · `/login/admin` · `/logout` · `/me` | 여기서 답함 (작업자 확인은 FM `/users/login`) |
| `/users` | FM `/users` 로 (계정 = 관제 DB `UserInfo`) |
| `/api/history` | FM `/history` 로 (지난 작업, 관리자) |
| `/api/...` | 로그인 확인 → 사람 정보(user · user_name · role)를 붙여 FM 에 넘김 |
| `/camera/...` | 로그인 확인 → FM 영상(MJPEG) 중계 |
| 나머지 | 화면 파일: `GUI/Admin` · `GUI/User` 의 html, `GUI/common` 의 js · css · fonts. `MAP_DIR` 가 있으면 지도 파일은 거기서 |

- 로그인은 쿠키(`sid`)
- 계정은 관제 DB(`UserInfo`)에 있다. `web.db` 에는 로그인 기록(출입증)만 둔다
- `/camera/{robot|cctv}/{id}`: FM 의 MJPEG 영상을 그대로 흘려보냄. 영상이 없으면 "영상 없음" 그림

## 문제 해결

| 증상 | 해결 |
|---|---|
| 다른 기기에서 안 열림 | `WEB_HOST=0.0.0.0` 인지, 방화벽 `sudo ufw allow 8000/tcp` |
| 화면은 열리는데 `/api` 오류 (503) | FM 서버가 켜져 있는지, `FM_PORT` 가 같은지 |
| 관리자 로그인 실패 | `ADMIN_KEY` 확인 |
