# Person Re-ID Target-centric Tracking Evaluation

Project Root는 `/root/fms_repo_2/Servers/AI`다. 기존 DEIMv2-Pico Detection CSV, Ultralytics 8.4.218 Deep OC-SORT 최종 YAML, 공식 MSMT17 가중치 6종을 사용한다. 이전 Annotation Tool과 샘플링 Crop 2,793개는 기존 경로에 있다. 이번 실험은 별도 경로에서 동의한 Dynamic 6개와 Detection이 없는 Negative 1개를 순서대로 재생한다.

## 1. 사람이 해야 할 일

Windows에서 [Target-centric 검토 화면](http://127.0.0.1:8766/)을 연다.

1. Dynamic 영상 6개에서 **첫 검출로 이동**한 뒤 작업자가 명확히 보이고 추종을 검증할 구간이 남은 앞 프레임을 고른다. 원본의 Detection BBox를 클릭하고 **최초 대상 저장**을 누른다. 지정은 영상별 `target_initialization.csv`에 저장되고 잠긴다. 이미 지정한 대상을 수정할 때는 **초기 대상 변경**을 누른 뒤 **새 초기 대상 저장**을 사용한다. Negative 영상에는 초기 대상을 지정하지 않는다.
2. Tracking 출력을 보기 전에 Crossing 구간과 Reappearance 영상의 이탈·실제 재등장 프레임을 지정한다. 가림과 다른 인물만 등장하는 구간도 확인되는 경우 저장한다. 구간은 현재 프레임과 끝 프레임으로 지정한다. `실제 재등장`의 시작은 사람이 다시 보이는 첫 프레임으로 정한다. 끝을 같은 프레임으로 두면 이후 최대 5초 동안 검증된 복구를 평가한다.
3. **다음 추천 검증 프레임**에서 대상 존재 여부를 기록한다. 대상 Detection을 클릭하고 **프레임 검증 저장**을 누른다. Detection과 구분해 수동 BBox를 기록하려면 Shift를 누른 채 드래그한다. 대상이 보이나 검출되지 않았으면 **대상 있음 · 검출 누락**, 화면에서 확인하기 어려우면 **판정 불가**를 선택한다. 연속해서 판단하기 어려운 경우 **판정 불가 구간**을 저장할 수 있다. 권장 프레임과 이벤트 전후 프레임으로 평가 표본을 고정한다. 초기 지정 프레임은 평가 점수에서 제외한다. 기본 간격은 60프레임, 우선 시나리오는 32프레임이며 이벤트 주변은 8프레임이다.
4. 가능하면 별도의 Calibration 영상 역할을 지정한다. 역할 미지정은 Test가 기본이다. Calibration을 지정한 경우 나머지 영상 결과가 held-out이다. Calibration이 없으면 같은 영상으로 임계값을 탐색하므로 결과를 탐색으로 표시한다.

이전 검증 이후 최초 대상을 바꾸려면 이전 검증 보관 옵션을 선택한다. 그 영상의 검토 이력은 `results/reid/target_tracking/review/archive/`에 보관된다.

## 2. 실험 실행

Windows PowerShell에서 실행한다.

```powershell
docker exec -w /root/fms_repo_2/Servers/AI strawberry-ai python experiments/reid/target_tracking/run.py
```

실험별로 초기화나 추가 확인을 받을 필요는 없다. 한 명령으로 공통 임계값 .70과 실제 임베딩 측정, 모델별 .50–.90 캐시 탐색, 선택 임계값 재생, 리포트와 ZIP 생성을 실행한다. 산출물 위치는 `results/reid/target_tracking/runs/<RUN_ID>/`이다. 같은 입력으로 중단 지점부터 다시 실행하려면 `--resume RUN_ID`, 기존 CSV를 이용해 분석 그림을 다시 만들려면 `--analysis-only RUN_ID`를 사용한다. 준비 ZIP만 다시 만들려면 `--prepare`를 사용한다. 모델을 다시 받거나 기존 Resource Benchmark를 실행하지 않는다.

`--prepare-live`는 대상이 확인된 영상에서 공통 재생과 임베딩을 먼저 준비한다. 수동 검증 점수는 계산하지 않는다. 같은 영상, 최초 대상, 모델, 설정에서 준비한 공통 재생을 최종 실행에서 재사용한다.

`--allow-sparse-events`는 기본 추천 프레임 전체와 Reappearance의 이탈·재등장 이벤트를 검증했을 때 사용한다. 이벤트 전후에 추가로 제안된 프레임은 저장된 판정만 사용한다. 수동으로 표시한 Crossing 구간이 없으면 Crossing 영상의 프레임 점수를 제공하며 구간 성공률은 미평가 상태로 기록한다. 재개 시 처음 실행에 사용한 옵션을 유지한다.

실행 뒤 화면의 **완료 실행**을 선택하면 각 모델의 동일 프레임을 나란히 볼 수 있다. 로컬 영상은 `comparison/<pipeline>/<scenario>/tracking.mp4`에 저장된다. Browser 재생은 프레임을 동기화한 검토용이며 MP4 파일 FPS는 원본을 따른다.

## 3. 기술 및 평가 기준

- 설치된 Deep OC-SORT의 confidence mask와 동일한 마스크로 현재 프레임의 외부 임베딩 배열을 자른다. 공식 Association의 cosine distance/2, appearance·proximity gate 및 motion cost min-fusion을 그대로 사용한다. Recovery용 cosine은 별도의 상태 정책이다. 외부 연결은 실험 서브클래스로 구현했다.
- Baseline은 동일 Track ID가 돌아온 경우에만 재확인한다. Re-ID는 검증된 첫 임베딩을 고정 Anchor로 두며, 신뢰도와 여유 점수 기준을 모두 통과한 상태에서만 적응 Gallery를 갱신한다. Recovery는 현재 최상위 후보의 점수와 두 후보의 격차, 같은 Track 후보의 3프레임 연속 관찰을 검토한다. 불확실하면 대상 출력을 비운다. `inference_interval`, 갱신 기준과 크기, margin과 확인 프레임 수는 YAML에서 독립적으로 설정한다.
- 인과성은 현재 시점의 검출과 캐시 슬라이스만 읽도록 유지한다. 자동 조작이나 정답 입력은 실험 경로에 없다. 저장한 사람 검토 판정은 초기 BBox와 사후 분석에 사용된다.
- Wrong Target은 평가 가능한 검증 프레임과 선택 출력 프레임을 각각 분모로 기록한다. Correct Target과 Miss는 대상 존재 검증 프레임을 분모로 계산한다. 재등장 이후 첫 올바른 수동 확인까지의 시간은 실제 복구 시간의 관측 상한이다. 즉시 확인되지 않은 복구와 판정 불가 프레임은 별도 집계한다. 빈 Negative 영상의 결과는 다른 사람이 등장할 때의 오추종 억제를 증명하지 않는다.
- 시간 측정은 디코딩 이후 Detection 정리, 실 Re-ID 전처리·추론, Tracking, 대상 판단을 포함한다. Detector 추론과 영상 저장은 제외한다. 재생 실험에서 측정한 지연과 캐시 재생 지연을 따로 저장한다. Pinky Pro의 On-device 성능은 실기기에서 검증해야 한다.

## 4. 결과 및 공유

준비 ZIP은 `tmp/reid_target_tracking_preparation.zip`, 최종 7개 파이프라인 비교 ZIP은 `tmp/reid_target_tracking_comparison.zip`이다. 원본 영상, 결과 MP4, Person Crop, 임베딩, 모델 가중치는 ZIP과 Confluence에 넣지 않는다. 경로만 Manifest에 기록한다.

`--publish`는 Confluence 이메일과 API 토큰이 컨테이너의 `CONFLUENCE_EMAIL`, `CONFLUENCE_API_TOKEN`으로 제공된 경우 [Person Re-ID 개요](https://porygon.atlassian.net/wiki/spaces/PORYGON/pages/11043016/Person+Re-ID) 아래에 집계 표와 PNG를 게시한다. 게시를 별도로 재시도할 때는 `--analysis-only RUN_ID --publish`를 사용한다.  

