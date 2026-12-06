# Phase 4 Person Re-ID

AI Server 프로젝트 경로는 `/root/fms_repo_2/Servers/AI`이며 컨테이너는 `strawberry-ai`다. 기존 MSMT17 체크포인트 6종, GPU 측정 CSV, 모델 준비 ZIP을 재사용한다.

## 1. 동의 목록과 Crop 생성

Windows 작업 폴더의 `tmp/reid_consent_review.csv`에서 Re-ID 실험에 사용할 동의가 확인된 영상 행만 `approved=true`로 바꾼다. 경로는 기존 Detection CSV의 `data/test_dataset` 기준 상대 경로다. 표에는 영상 25개의 기존 검출 후보가 들어 있으며 초기 승인 상태는 모두 `false`다.

Windows PowerShell에서 실행한다.

```powershell
docker cp tmp/reid_consent_review.csv strawberry-ai:/root/fms_repo_2/Servers/AI/data/reid_dataset/consented_videos.csv
docker exec -w /root/fms_repo_2/Servers/AI strawberry-ai python experiments/reid/prepare_dataset.py
```

기본 입력은 DEIMv2-Pico 480, confidence 0.15로 이미 생성한 Detection CSV다. 기존의 기본 8프레임 및 Crossing·Reappearance·Robot Moving 4프레임 간격을 사용한다. 동일 목록으로 재실행하면 기존 Crop과 라벨을 재사용하고 새 승인 영상만 추출한다. 승인 목록에서 제외한 영상은 UI와 평가에 표시하지 않는다. 화면을 새로 불러오면 승인 상태를 다시 읽는다.

추천 그룹은 최종 Deep OC-SORT의 `deepocsort_repeat_1`을 기준으로 만든다. 영상, 프레임과 Detection Index가 일치하고 BBox IoU가 0.30 이상인 같은 Track ID를 최대 16프레임 간격과 그룹당 24개 Crop으로 묶는다. Static과 Tracker 매칭이 없는 검출은 개별 Crop부터 검토한다. 저장된 Tracker 결과는 Dynamic과 Negative를 포함한다.

## 2. 브라우저에서 수동 검토

[Annotation Tool](http://127.0.0.1:8765/)의 **새로 불러오기**를 누르면 승인된 Crop이 표시된다. 초기 순서는 Crossing, Reappearance, Robot Moving이다. Static은 시나리오를 Static으로 고른 뒤 거리와 관측 방향을 필터링한다.

1. **영상**을 고르면 모든 Crop이 프레임과 Detection 순서로 표시된다. 카드로 Crop과 원본 프레임의 BBox를 비교한다. 체크박스를 하나씩 선택하거나, 첫 체크박스에서 마지막 체크박스까지 Shift로 범위를 선택한다.
2. Static은 거리와 관측 방향으로 영상을 고른 뒤 **Static 영상 일괄 검토**를 눌러 해당 영상 전체를 펼치고 선택한다. 이미 오검출로 표시된 Crop과 직접 선택에서 제외한 Crop은 빠진다. 새 오검출을 발견하면 카드 체크를 끄거나 **현재 Crop을 선택에서 제외**를 사용한다. 이미 CSV에 저장된 오검출 상태도 사람이 직접 수정할 수 있다.
3. Dynamic은 시간순으로 같은 인물의 연속 구간을 선택한다. **Track Group 선택·병합·분할**에서 복수 그룹을 병합하거나 현재 Crop 앞에서 분할할 수 있다. 그룹 작업은 저장된 Person ID를 바꾸지 않는다.
4. 검토자는 `R001` 형식, 인물은 `P001` 형식의 익명 ID를 지정한다. 자주 쓰는 ID는 숫자 키에 등록한다. 입력칸 밖에서 해당 숫자를 누르면 ID가 입력된다. 오탐은 **오검출**, 확인 불가는 **판정 불가**를 고른다.
5. `visibility`는 가림 정도, `image_quality`는 뭉개짐·블러·과소 해상도처럼 외형 구분에 영향을 주는 화질, `body_coverage`는 Crop이 포함한 신체 범위를 기록한다. 한 번에 저장하는 선택에는 같은 등급이 적용된다. 등급이 다른 Crop은 따로 저장한다.
6. 선택한 Crop을 모두 확인했다는 체크와 **선택 Crop 저장**으로 라벨을 즉시 저장한다. **실행 취소**는 현재 영상의 직전 라벨 저장 또는 그룹 편집을 되돌린다. **검토 완료 숨기기**와 **다음 미완료 영상**으로 이어서 검토한다. 진행률은 전체, 선택한 영상, 해당 시나리오를 표시한다.

서버를 다시 실행할 때 Windows PowerShell에서 두 터미널을 사용한다.

```powershell
docker exec -w /root/fms_repo_2/Servers/AI strawberry-ai python experiments/reid/annotate_identity.py --port 8765
```

```powershell
python experiments/reid/forward_annotation.py --container strawberry-ai
```

Windows 포워더에는 로컬 Python과 Docker CLI가 필요하다. 컨테이너와 포워더는 모두 localhost에 바인딩한다. CSV 결과는 컨테이너의 `data/reid_dataset/identity_annotations.csv`와 `review_group_overrides.csv`에 저장된다. 실행 취소 기록은 같은 위치의 `review_action_history.json`에 보관된다.

## 3. 검토 완료 후 여섯 모델 자동 비교

`experiments/reid/configs/split_template.csv`의 `video,split,role,session`을 따라 `data/reid_dataset/splits/video_split.csv`를 만든다. 각 영상은 validation/test 중 하나와 query/gallery 중 하나에만 속한다. 한 촬영 세션에 속한 영상에는 동일한 session을 부여하고 동일 split에 둔다. 각 split에는 교차 영상 양성과 음성 pair가 모두 있어야 하며, 배정한 영상의 모든 Crop을 검토해야 한다. 세션이 확인되지 않은 행은 분할 감사 파일에 개수를 기록한다.

컨테이너의 프로젝트 경로에서 아래 명령을 실행한다.

```bash
python experiments/reid/run_reid_comparison.py \
  --split data/reid_dataset/splits/video_split.csv --confirm-human-review --publish
```

- 전체와 Static·Dynamic, Crossing·Reappearance·Robot Moving, 화질·신체 범위·가림 조건을 같은 테스트 Gallery에 대한 Query 하위 집단으로 비교한다. 공통 Query·Gallery와 pair 목록을 여섯 모델이 공유한다. 낮은 표본 수는 Query 및 양성·음성 쌍 수로 확인하며, 지표 산출에 필요한 표본이 없는 곳은 CSV에서 비워 두고 Confluence에서 N/A로 표시한다.
- 검증 데이터에서 FAR 1% 이하의 최대 TAR 임계값을 모델별로 정한다. 고정 임계값으로 test의 FAR, TAR, FRR과 target-absent rejection을 계산한다. ROC-AUC·EER·Rank-1·mAP 및 지원되는 경우 Rank-5도 함께 저장한다. Test TAR @ FAR 1%는 테스트 ROC에서 읽는 별도 지표다.
- 전체 파라미터 수는 학습용 분류기를 포함한다. 추론 파라미터 수는 현재 eval forward의 연산에 실제 전달되는 고유 파라미터다. `results/reid/inference_parameters.csv`는 가중치를 로드하지 않고 CPU에서 공식 모델 구조를 분석한 자료다. FLOPs와 GPU 지연은 기존 측정 결과를 사용한다.
- `--publish`는 기존 Confluence 부모 페이지 10387460 아래의 성능 비교 페이지에 집계 표와 실제 PNG를 게시한다. 실행 환경에 `CONFLUENCE_EMAIL`과 `CONFLUENCE_API_TOKEN`을 제공해야 한다. 원본 영상, Crop, 라벨 CSV와 임베딩은 Confluence에 전송하지 않는다. 게시는 [Confluence 페이지 API](https://developer.atlassian.com/cloud/confluence/rest/v2/api-group-page/)와 [첨부 API](https://developer.atlassian.com/cloud/confluence/rest/v1/api-group-content---attachments/)를 사용한다.
- 기존 `tmp/reid_model_preparation.zip`은 준비 결과다. 여섯 모델을 완료한 경우에만 `tmp/reid_model_comparison.zip`을 생성한다. 최종 ZIP에는 현재 실행의 결과 표·PNG·프로토콜·코드·출처와 게시 상태를 담는다. 원본 영상, Crop, 임베딩 및 가중치는 AI Server에 보관한다.
- 게시 실패 시에도 완결된 로컬 결과는 ZIP에 담긴다. GPU를 다시 실행하지 않고 게시를 재시도하려면 `python experiments/reid/run_reid_comparison.py --only-package RUN_ID --publish`를 사용한다. `RUN_ID`는 `results/reid/comparison_status.json`에서 확인한다.

