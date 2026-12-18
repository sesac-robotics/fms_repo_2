> **최신 main 연동 안내 (2026-12-18)**
> 실제 관제는 main의 `Servers/FM/fms.sh`가 기본으로 8201 이벤트 수신기와 UDP 5000 영상 수신을 실행한다. CCTV PC는 `fms.local.sh`에 관제 주소·토큰을 넣고 `bash run_fms_cctv.sh`로 전송한다. 관제 DB는 최신 `FM.sql`의 CctvEvent 한 테이블에 사진까지 저장한다. 아래 노트북 임시 시험 화면은 별도 DB와 수신기를 사용한다.

# CCTV 영상·탐지 이벤트·DB 연결

구현 대상은 최신 `yoloe26_sector_stable.py` / `run_fms_cctv.sh`이다. 구형/시험용 다른 실행 파일에는 전송 기능을 추가하지 않았다. FMS 주소가 없으면 기존 `run_sector_stable.sh`는 로컬 CCTV로 실행된다. 지도 구역은 설치 위치를 받기 전이므로 DB에 `zone_id=null`로 저장한다.

## 연결 구조

- 영상: CCTV → UDP 5000 → 기존 `Servers/FM/camera.py` → FM 영상 API → 기존 Web MJPEG 중계.
- 탐지: CCTV → 로컬 SQLite 전송 대기열 → HTTP 8201 `/cctv/events` → 관제 PC `FM.db`의 **CctvEvent** 테이블.
- 새 이벤트 수신기는 `Servers/FM/cctv_events.py`이며 FM 옆에서 별도로 실행한다. Python 표준 라이브러리만 필요하고 ROS/AI 서버 없이도 실행된다. 기존 FM/Web의 실행 포트는 변경하지 않는다.

## 1. 관제 PC에서 이벤트 수신기 실행

이 브랜치를 받은 저장소 루트에서 실행한다. 기존 FMS는 평소대로 켜 두어야 영상이 수신된다. Agent/CCTV와 같은 시리얼 포트를 열지 않는다.

공유 토큰은 처음 한 번 `python3 -c 'import secrets; print(secrets.token_urlsafe(32))'`로 생성해서 CCTV PC에도 동일하게 설정한다. 아래 입력은 터미널에 표시되거나 명령 기록에 남지 않는다.

```bash
read -rsp 'CCTV 공유 토큰: ' CCTV_INGEST_TOKEN; echo
export CCTV_INGEST_TOKEN
python3 Servers/FM/cctv_events.py --host 0.0.0.0 --port 8201
```

DB 기본 경로는 이 저장소의 `Servers/FM/run/FM.db`이며, 기존 테이블은 보존하고 CctvEvent만 추가한다. 실제 관제가 다른 DB를 사용한다면 같은 경로를 지정한다:

```bash
python3 Servers/FM/cctv_events.py --host 0.0.0.0 --port 8201 --db /absolute/path/to/FM.db
```

`FM_DB` 환경 변수도 지원한다. Docker로 관제를 실행하는 경우 같은 호스트의 영속 DB 파일 경로를 사용해야 한다. **실행 중인 관제와 다른 저장소/DB 사본을 지정하면 다른 DB에 기록된다.** 동일 OS 사용자 또는 해당 DB에 쓰기 권한이 있는 사용자로 실행한다.

8201/TCP는 이벤트, 기존 CAM_PORT(기본 5000/UDP)는 영상이다. 관제 PC의 방화벽에서 CCTV PC 접속이 허용되어야 한다. Bearer 토큰은 영상 UDP에 적용되지 않으며 HTTP는 평문이다. 기본 구성은 신뢰할 수 있는 내부망용이고 외부망에서는 HTTPS 경유와 접근 제한을 적용한다.

## 2. CCTV PC 설정·실행

```bash
cd /path/to/micro_ros
cp fms.config.example.sh fms.local.sh
```

`fms.local.sh`의 FMS_HOST, CCTV_CAMERA_ID, CCTV_INGEST_TOKEN을 실제 값으로 채운다. 이 파일은 Git에서 제외된다. `CCTV_INGEST_URL`은 이벤트 서버의 기본 주소(예: `http://관제PC:8201`)이며 `/cctv/events`는 코드가 붙인다. 영상 호스트는 FMS_HOST, 영상 포트는 FMS_VIDEO_PORT이다.

micro-ROS Agent를 실행하고 상태를 확인한 다음:

```bash
bash run_fms_cctv.sh
```

이 명령은 기존 자동 스캔/추적과 같이 모터를 활성화한다. 전송 기능만 시험할 때는 아래 자동 테스트를 사용하면 모터·실물 카메라·모델을 열지 않는다. 카메라는 기존 프로세스에서 읽은 프레임을 재사용하고 별도로 열지 않는다.

## 저장 기준과 장애 처리

- 기존 선택 대상이 **3프레임 확인되어 새로 추적을 시작할 때** 이벤트 1건을 전송한다. 모든 프레임/모든 객체를 무제한 기록하는 방식은 아니다. 객체를 놓친 뒤 다시 획득하면 새 UUID로 새 이벤트가 생긴다.
- person / wild pig, 신뢰도, 탐지 시각(시간대 포함), 카메라 ID, 영상 픽셀 bbox/크기, PAN/TILT 명령각을 저장한다. 지도 실측 좌표는 포함하지 않는다.
- 로컬 JPEG/JSONL 저장은 유지한다. 새 탐지 순간의 모니터 프레임(JPEG)을 이벤트와 함께 업로드해 관제 DB의 CctvEvent에 저장한다 (노트북 임시 시험은 CctvSnapshot 사용). DB의 bbox는 영상 좌표다.
- 이벤트를 로컬 outbox(SQLite)에 먼저 보관하고, 서버의 DB 저장 응답을 확인한 뒤에만 대기열에서 지운다. 네트워크/인증/DB 오류는 최대 30초 간격으로 재시도한다. 프로그램 재시작 시 미전송 데이터를 다시 처리한다. 대기열/이벤트 폴더를 삭제하면 미전송 데이터도 사라진다.
- 서버는 `(camera_id, event_id)`로 중복을 방지한다. 동일 ID/다른 데이터는 409이며 원본 기록을 덮어쓰지 않는다. 잘못된 토큰/이벤트는 대기열에 남고 오류를 출력하므로 설정을 수정해야 한다. 대기열 크기 제한이나 자동 폐기는 없으므로 장기 장애 시 디스크 사용량을 확인한다.
- JPEG 인코딩/UDP와 HTTP 재시도는 별도 스레드에서 수행한다. 오래된 미전송 영상은 최신 프레임으로 교체한다. 영상은 실시간 UDP이므로 손실될 수 있고 재전송하지 않는다. 기본 2 FPS, JPEG 품질 70이다.
- 로컬 디스크/outbox 저장 실패는 오류를 출력한다. 이 경우 자동 전송을 보장할 수 없으므로 로컬 JSONL과 오류를 확인해야 한다. 서버 도착 시각(received_at)은 서버 시간, 탐지 시각(timestamp)은 CCTV PC 시간이다.

## 확인 방법

관제 PC에서 이벤트 수신기 상태:

```bash
curl --fail http://127.0.0.1:8201/health
```

DB 기록 확인(토큰을 출력하거나 URL에 넣지 않는다):

```bash
python3 - <<'PY'
import os, urllib.request
req = urllib.request.Request('http://127.0.0.1:8201/cctv/events?camera_id=1&limit=10',
    headers={'Authorization': 'Bearer '+os.environ['CCTV_INGEST_TOKEN']})
with urllib.request.urlopen(req, timeout=3) as response:
    print(response.read().decode())
PY
```

`GET /cctv/events`는 id 오름차순이며 `after`(마지막 받은 id), `limit`(1..500), `camera_id` 필터를 지원한다. 응답의 next_after로 다음 페이지를 조회한다. 조회와 등록 모두 토큰이 필요하다.

영상 수신은 **관제 PC에서** `curl http://127.0.0.1:8100/cameras`로 확인한다. JPEG는 `http://127.0.0.1:8100/camera/cctv/1/latest.jpg`, MJPEG는 `/camera/cctv/1`이다. 다른 PC에서는 기존 Web에 로그인한 뒤 `http://관제PC:8000/camera/cctv/1`로 본다. ID가 다르면 URL도 바꾼다. FM HTTP는 127.0.0.1에 바인딩되므로 외부에서 8100에 직접 접속하지 않는다.

현재 `/config`의 cctvs 목록과 GUI 카메라 선택/탐지 알림 화면은 자동 등록하지 않는다. 위 직접 URL/DB 조회로 먼저 확인한다. FMS가 느린 추론 때문에 프레임을 2초 이상 받지 못하면 기존 MJPEG 연결이 닫힐 수 있으며 다시 연결한다.

## 검증

저장소 루트에서:

```bash
python3 -m unittest discover -s tests -p test_cctv_fms.py -v
```

테스트는 임시 DB와 루프백 HTTP/UDP를 사용한다. OpenCV와 NumPy가 있는 Python 환경이 필요하다. 인증/입력 검증, 실제 HTTP DB 저장, 중복/충돌 방지, DB 재열기, 단절 후 재시작·재전송, 인증 실패 시 대기열 보존, 기존 FMS 수신기로 UDP JPEG 재조립을 확인한다. 실물 카메라/ESP32/서보/실제 관제 DB는 사용하지 않는다. 관제 주소가 아직 미정이므로 실제 PC 간 통합 검증은 별도 단계다. 기존 tilt 미해결·PIR 미검증 상태도 유지한다.


## 탐지 경고·캡처 저장 (2026-12-18)

최신 안정화 실행기는 모니터에 표시하는 박스·상태 자막이 포함된 프레임을 새 탐지 시 캡처한다. 기존 로컬 JPEG/JSONL 저장과 함께 해당 JPEG를 outbox BLOB으로 보관하고, 로그 저장 후 인증된 `POST /cctv/snapshot?camera_id=...&event_id=...`로 보낸다. 캡처까지 저장 확인을 받아야 대기열에서 제거한다. 기존 outbox에는 snapshot 컬럼을 추가하고 미전송 기록은 보존한다. 캡처 없는 이전 이벤트도 전송할 수 있다.

노트북 임시 시험 서버는 CctvSnapshot 테이블을 사용한다. 최신 관제 서버는 CctvEvent의 image 컬럼을 사용한다. 이미지 상한은 JPEG 2MB, `(camera_id,event_id)`가 같은 재전송은 중복 저장하지 않는다. 인증된 `GET /cctv/snapshot`으로 JPEG를 보고 `GET /cctv/evidence`로 `capture.jpg`와 `event.json`을 함께 담은 ZIP을 내려받는다. 조회 키는 camera_id와 event_id다. 로그에는 종류·신뢰도·탐지 시각·수신 시각·PAN/TILT 명령각·bbox가 들어간다. 전체 바탕화면은 캡처하지 않는다. 캡처를 포함한 DB가 커질 수 있으므로 시험 후 필요한 기록을 내려받고 저장 공간을 확인한다.

노트북 화면의 새 이벤트 경고는 아래 노트북 안내를 따른다. 음성 합성은 사용하지 않으며 화면 경고와 선택형 경고음을 제공한다.
