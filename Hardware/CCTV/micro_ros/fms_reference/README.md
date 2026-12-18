> 이 폴더는 과거 main의 참조 사본이다. 최신 FMS 구현은 저장소의 `Servers/FM/`과 `Servers/Web/`을 확인한다.

# CCTV → FMS 연동 참조 자료

2026-12-17에 확인한 `main` 커밋 [`9697d1aca1e71fa31a5964517a5505b5ed2e5db2`](https://github.com/sesac-robotics/fms_repo_2/commit/9697d1aca1e71fa31a5964517a5505b5ed2e5db2)에서 필요한 소스와 지도 정보를 가져왔다. `manifest.json`에 원본 경로와 SHA256을 기록했다. `upstream/`은 해당 커밋의 원문 사본이며, 이 디렉터리만으로 서버를 실행하는 배포본은 아니다. 활성 `Servers/`, GUI 및 CCTV 제어 코드는 변경하지 않았다. 원본 갱신은 새 기준 커밋을 확인하고 manifest와 함께 수행한다.

## 가져온 파일

| 원본 경로 (`upstream/` 아래) | 연동에 필요한 내용 |
|---|---|
| `Servers/FM/camera.py` | CCTV UDP 영상 수신 및 조각 재조립 |
| `Servers/FM/api.py` | 영상 조회, 상태/설정/로그 API |
| `Servers/FM/ai_client.py` | FM → AI 요청 방향, 요청/응답 형식 |
| `Servers/FM/manager.py` | 순찰 탐지 결과를 받아 기록하는 조건 |
| `Servers/FM/main.py` | 수신 포트, AI_URL, FM HTTP 바인딩 |
| `Servers/FM/db.py`, `FM.sql` | 로그와 작업 저장 구조 |
| `Servers/FM/navgraph.py` | 지도 좌표와 그래프 해석 |
| `Servers/FM/map/course_graph.json`, `farm_data.js` | 최신 노드 좌표·구역·웹 지도 데이터 |
| `Servers/FM/README.md` | 실행 환경과 통신 안내 |
| `Shared/API/ros_interface.md` | 로봇/FMS ROS 인터페이스 참고 |

이미지, 모델, 빌드 결과, toolchain, venv, 로그, 실제 DB, 로컬 접속정보는 가져오지 않았다. 기존 FM README가 언급하는 `Shared/API/interface_spec_v5.md`는 이 main 커밋에 없으므로 실제 소스 기준으로 아래 내용을 정리했다.

## 현재 지원: CCTV 영상 전송

CCTV → 관제 PC의 UDP `CAM_PORT` (기본 5000). JPEG 한 장을 나눠 각 조각 앞에 10바이트 헤더를 붙인다. `camera.py`의 `struct.Struct("!BBIHH")`가 기준이다.

| 필드 | 크기 | CCTV 값/의미 |
|---|---|---|
| source | uint8 | **1** (0=로봇 앞, 2=로봇 옆) |
| cam_id | uint8 | CCTV 번호, 관제 담당자와 정할 값 |
| frame_id | uint32 | 프레임마다 증가 |
| chunk_idx | uint16 | 0부터 시작 |
| chunk_count | uint16 | 총 조각 수 (수신 코드 상한 400) |

모두 big-endian. README 기준 JPEG 조각 payload 최대 1400바이트, 따라서 헤더 포함 1410바이트. 수신 조립 대기 기본 0.3초. 같은 프레임의 모든 조각에 동일 source/cam_id/frame_id/chunk_count를 사용한다. 이 헤더에는 탐지 종류, 위치, 구역, PAN/TILT를 넣을 필드가 없다.

관제 PC에서 확인하는 FM API (기본 `http://127.0.0.1:8100`):

- `GET /cameras`: 수신 프레임·누락·마지막 영상 나이.
- `GET /camera/cctv/{id}/latest.jpg`: 마지막 JPEG.
- `GET /camera/cctv/{id}`: MJPEG. 시작할 때 영상이 없거나 2초 이상 오래되면 404.
- `GET /config`: 지도 크기, locations, routes, areas. 현재 `cctvs`는 빈 배열이다.
- `GET /state`, `GET /logs`: 관제 상태·로그 조회. CCTV 결과를 등록하는 POST API가 아니다.

FM HTTP는 `main.py`에서 127.0.0.1에만 바인딩한다. 다른 PC에서 FM 포트로 직접 요청할 수 있다고 가정하지 않는다. Web 기본 8000 포트의 `/camera/cctv/{id}`는 로그인 후 FM 영상을 중계한다. 모든 FM 진단 API가 Web에 동일하게 노출되는 것은 아니다. 영상 UDP는 `0.0.0.0:CAM_PORT`로 수신한다.

## 현재 미지원: CCTV 객체 탐지 이벤트와 지도 구역 표시

현재 CCTV Python은 로컬 이벤트를 저장하며 FMS로 탐지 결과를 보내지 않는다. main에도 CCTV 탐지 이벤트를 받는 전용 HTTP/ROS 입구나 CCTV 구역 강조 처리는 없다. 이번 작업은 연동 자료 반입이며 이벤트 전송이나 화면 표시를 구현한 것은 아니다.

`ai_client.py`는 FM이 AI 서버에 사진을 보내는 **FM → AI** 구조다. `AI_URL` 아래 `/inspect`, `/follow/register`, `/follow/track`를 호출한다. `/inspect`는 CCTV가 FM에 이벤트를 POST할 주소가 아니다. 현재 순찰 스트림 대상은 로봇 옆 카메라(`side`)이며 CCTV는 포함하지 않는다.

`Manager.inspect_result()`는 활성 로봇의 patrol 작업, 일치하는 task_id, 해당 순찰의 location_id를 요구한다. `detections[].target`은 현재 `crop`/`facility`만 허용한다. CCTV의 `person`/`wild pig` 이벤트를 그대로 넣어도 연동되지 않는다. 로봇/작업 번호를 임의로 대입하지 않는다.

구역 표시를 구현할 때 다음을 정해야 한다:

1. CCTV 번호·설치 위치·PAN 90도 정면 방향·관제 PC 주소.
2. CCTV별 PAN 범위와 탐지 구역의 연결. 설치 전에는 구역을 임의로 확정하지 않는다.
3. CCTV 이벤트 수신 규격과 중복/소실 처리, 저장 방법. 예시 필드 후보는 event_id, camera_id, detected_at, object_class, confidence, zone_id, pan_deg, tilt_deg이다. **아직 합의된 API 규격이 아니다.**
4. FM 상태/로그와 Web 지도에 구역·종류·시간을 전달하고 강조하는 처리.

구역 미설정/경계 모호 시 “위치 미확정”으로 처리한다. PAN/TILT는 명령각이며 실제 각도 센서값이 아니다. tilt 미해결 및 PIR 미검증 상태는 [상위 README](../README.md)를 따른다.

## 지도와 좌표 기준

최신 `course_graph.json`의 map=`final_map`, size_m=`[2.38, 2.66]`. `nodes`는 노드별 `[x, y]` 미터 좌표, `locations`는 선반/충전소/호출 지점, `areas`는 `farm`·`warehouse`의 노드 목록이다. 이는 카메라 시야별 구역 폴리곤이 아니며 자동으로 영상 좌표에 대응하지 않는다. `zones`는 로봇 교통 제약용이므로 CCTV 탐지 구역과 동일시하지 않는다.

첨부한 graph_real 그림과 최신 main 지도는 차이가 있다. main은 **N3 노드가 없고 CA2–N1이 직접 연결**된다. 지도 위치 표시에는 복사한 최신 좌표와 실제 설치 위치를 대조한다. `farm_data.js`와 JSON의 drawing은 별도 배경 이미지를 참조할 수 있으며, 이미지는 이번 반입에서 제외했다. 이 참조 사본을 활성 지도에 자동 적용하지 않는다.

현재 CCTV 실행 스크립트의 ROS_DOMAIN_ID는 0이고 FMS 일반 실행 기본값은 10이다. 영상 UDP는 ROS 도메인과 무관하다. 향후 ROS로 이벤트를 연결한다면 도메인과 메시지 규격을 별도로 맞춰야 한다.

## 검증 범위

manifest의 원본 일치, Python 문법, JSON 구조와 노드/간선 참조, CCTV UDP 조각 재조립을 오프라인으로 확인한다. 실제 관제 서버·카메라·로봇 연결과 탐지 이벤트 통합 시험은 수행하지 않았다.


## 이 브랜치의 후속 구현

위 설명은 기준 main의 상태다. 이후 이 CCTV 브랜치에 영상 송신과 별도 이벤트 수신기/DB 저장을 추가했으며 [FMS_SETUP.md](../FMS_SETUP.md)를 따른다. upstream 원문과 manifest는 그대로 보존했다. 지도 구역 표시는 여전히 추가 구현이 필요하다.
