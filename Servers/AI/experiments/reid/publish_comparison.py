"""Publish a finished run as aggregate tables and native Confluence attachments."""
import html
import json
import os

import requests

from common import read_csv, sha256, write_json

SITE = "https://porygon.atlassian.net"
SPACE = "458755"
PARENT = "10387460"
TITLE = "Person Re-ID Model Performance Comparison"
OWNED_PREFIX = "Phase 4 Person Re-ID · Run "
GRAPHS = {
    "rank1_map": "모델별 Rank-1 및 mAP",
    "similarity_distribution": "동일 인물 및 다른 인물의 코사인 유사도 분포",
    "roc_curve": "테스트 ROC 곡선",
    "precision_recall": "테스트 Precision–Recall 곡선",
    "far_frr_vs_threshold": "임계값에 따른 FAR 및 FRR",
    "tar_vs_far": "낮은 FAR 범위의 TAR",
    "overall_static_dynamic": "전체, Static 및 Dynamic의 검증과 검색 성능",
    "priority_scenarios": "Crossing, Reappearance 및 Robot Moving의 성능",
    "quality_body_visibility": "화질, 신체 범위 및 가림의 성능",
    "distance_performance": "Static 거리별 TAR",
    "direction_performance": "Static 관측 방향별 TAR",
    "total_vs_inference_parameters": "전체 및 추론에 사용된 파라미터 수",
    "performance_latency_tradeoff": "Rank-1과 기존 Batch 1 FP32 지연 비교",
    "performance_compute_tradeoff": "Rank-1과 연산량 및 추론 파라미터 비교",
}
REQUIRED = {"rank1_map", "similarity_distribution", "roc_curve", "far_frr_vs_threshold",
            "overall_static_dynamic", "priority_scenarios", "quality_body_visibility",
            "total_vs_inference_parameters", "performance_latency_tradeoff", "performance_compute_tradeoff"}


def table(headers, rows):
    head = "".join(f"<th>{html.escape(label)}</th>" for label in headers)
    body = "".join("<tr>" + "".join(f"<td>{html.escape(str(cell))}</td>" for cell in row) + "</tr>"
                   for row in rows)
    return f"<table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table>"


def rate(value):
    return f"{float(value):.4f}" if value else "N/A"


def report_body(run, rows, cohort_rows, attachments):
    headers = ("모델", "ROC-AUC", "EER", "TAR", "FAR", "FRR", "Rank-1", "mAP",
               "검증 임계값", "전체 파라미터", "추론 파라미터", "FLOPs (G)", "Batch 1 평균 (ms)")
    metrics = ("roc_auc", "eer", "tar", "far", "frr", "rank1", "map", "threshold")
    overall = ([r["model"], *(rate(r[key]) for key in metrics), r["total_parameters"],
                r["inference_parameters"],
                f'{int(r["flops_fvcore_fma_is_one"])/1e9:.3f}' if r["flops_fvcore_fma_is_one"] else "N/A",
                f'{float(r["batch1_mean_ms"]):.2f}'] for r in rows)
    key_cohorts = {"static", "dynamic", "crossing", "reappearance", "robot_moving",
                   "quality_normal", "quality_low", "body_full", "body_partial",
                   "visibility_full", "visibility_partial", "visibility_occluded"}
    breakdown = ([r["cohort"], r["model"], r["query_count"], r["positive_pairs"], r["negative_pairs"],
                  rate(r["tar"]), rate(r["far"]), rate(r["roc_auc"]), rate(r["rank1"]), rate(r["map"])]
                 for r in cohort_rows if r["cohort"] in key_cohorts)
    figures = "".join(
        f'<p>{html.escape(item["alt"])}</p><ac:image ac:alt="{html.escape(item["alt"], quote=True)}">'
        f'<ri:attachment ri:filename="{html.escape(item["filename"], quote=True)}" /></ac:image>'
        for item in attachments)
    return (f"<p>{OWNED_PREFIX}{html.escape(run.name)}</p>"
            "<p>승인 영상의 수동 검토 라벨을 사용했다. 동일한 테스트 Gallery를 두고 Query 조건별로 비교했다. "
            "운영 임계값은 validation에서 FAR 1% 이하 중 TAR 최대점으로 정했으며, 표의 TAR·FAR·FRR은 "
            "테스트에 고정 임계값을 적용한 결과다. N/A는 필요한 표본이 없는 항목이다.</p>"
            "<h2>전체 모델 비교</h2>" + table(headers, overall)
            + "<h2>시나리오와 Crop 조건별 비교</h2>"
            + table(("조건", "모델", "Query", "양성 쌍", "음성 쌍", "TAR", "FAR", "ROC-AUC", "Rank-1", "mAP"), breakdown)
            + "<h2>평가 그래프</h2>" + figures
            + '<p><a href="https://porygon.atlassian.net/wiki/spaces/PORYGON/pages/10518773">데이터셋 및 평가 프로토콜</a>'
              ' · <a href="https://porygon.atlassian.net/wiki/spaces/PORYGON/pages/10977395">기존 서버 벤치마크</a></p>')


def publish(run, publication_path):
    status = json.loads((run / "run_manifest.json").read_text(encoding="utf-8"))
    if status["status"] != "complete" or status["completed_models"] != 6:
        raise ValueError("Only a complete, reviewed six-model run can be published")
    rows = read_csv(run / "model_comparison.csv")
    cohorts = read_csv(run / "cohort_comparison.csv")
    if len(rows) != 6 or len({row["model"] for row in rows}) != 6 or not all(row["roc_auc"] for row in rows):
        raise ValueError("A complete set of model performance rows is required")
    figures = {stem: run / "analysis" / (stem + ".png") for stem in GRAPHS
               if (run / "analysis" / (stem + ".png")).is_file()}
    if REQUIRED - figures.keys():
        raise ValueError(f"Missing result PNGs: {', '.join(sorted(REQUIRED - figures.keys()))}")
    for figure in figures.values():
        with figure.open("rb") as image:
            if image.read(8) != b"\x89PNG\r\n\x1a\n":
                raise ValueError(f"Invalid PNG: {figure.name}")
    email, token = os.getenv("CONFLUENCE_EMAIL"), os.getenv("CONFLUENCE_API_TOKEN")
    if not email or not token:
        raise ValueError("Confluence publishing requires CONFLUENCE_EMAIL and CONFLUENCE_API_TOKEN")
    publication = json.loads(publication_path.read_text(encoding="utf-8")) if publication_path.exists() else {"pages": []}
    record = next((p for p in publication["pages"] if p["title"] == TITLE), {})

    with requests.Session() as session:
        session.auth = email, token
        session.headers["Accept"] = "application/json"

        def api(method, route, **options):
            try:
                response = session.request(method, SITE + route, timeout=35, **options)
            except requests.RequestException as error:
                raise RuntimeError(f"Confluence {method} connection failed ({type(error).__name__})") from error
            if not response.ok:
                raise RuntimeError(f"Confluence {method} returned HTTP {response.status_code}")
            return response.json()

        page_route = "/wiki/api/v2/pages"
        matches = [page for page in api("GET", page_route, params={"space-id": SPACE, "title": TITLE})["results"]
                   if page["title"] == TITLE]
        if len(matches) > 1 or (matches and str(matches[0].get("parentId")) != PARENT):
            raise RuntimeError("A same-title page already exists outside the expected single destination")
        if matches:
            page_id = str(matches[0]["id"])
            page = api("GET", f"{page_route}/{page_id}", params={"body-format": "storage"})
            stored = page.get("body", {}).get("storage", {}).get("value", "")
            if record.get("page_id") != page_id and OWNED_PREFIX not in stored:
                raise RuntimeError("An existing same-title page requires manual review before replacement")
        else:
            page = api("POST", page_route, json={"spaceId": SPACE, "parentId": PARENT, "status": "current",
                       "title": TITLE, "body": {"representation": "storage", "value": report_body(run, rows, cohorts, [])}})
            page_id = str(page["id"])
        page_url = f"{SITE}/wiki/spaces/PORYGON/pages/{page_id}"
        record.update(key="performance", title=TITLE, page_id=page_id, url=page_url, run=run.name,
                      status="publishing", attachments=[])
        publication["parent_id"] = PARENT
        publication["pages"] = [p for p in publication["pages"] if p["title"] != TITLE] + [record]
        write_json(publication_path, publication)
        for stem, file in figures.items():
            digest = sha256(file)
            filename = f"{run.name}-{digest[:10]}-{file.name}"
            route = f"/wiki/api/v2/pages/{page_id}/attachments"
            existing = [a for a in api("GET", route, params={"filename": filename})["results"]
                        if a["title"] == filename]
            if existing:
                attachment = existing[0]
            else:
                route = f"/wiki/rest/api/content/{page_id}/child/attachment"
                with file.open("rb") as image:
                    attachment = api("POST", route, headers={"X-Atlassian-Token": "nocheck"},
                                     files={"file": (filename, image, "image/png")})["results"][0]
            record["attachments"].append(dict(id=attachment["id"], filename=filename, alt=GRAPHS[stem],
                                              sha256=digest, content_type="image/png"))
        write_json(publication_path, publication)
        page = api("GET", f"{page_route}/{page_id}", params={"body-format": "storage"})
        body = report_body(run, rows, cohorts, record["attachments"])
        if page.get("body", {}).get("storage", {}).get("value", "") != body:
            api("PUT", f"{page_route}/{page_id}", json={"id": page_id, "status": "current", "title": TITLE,
                "version": {"number": page["version"]["number"]+1, "message": "사람 검토 기반 Re-ID 실험 결과"},
                "body": {"representation": "storage", "value": body}})
        verified = api("GET", f"{page_route}/{page_id}", params={"body-format": "storage"})
        storage = verified["body"]["storage"]["value"]
        for attachment in record["attachments"]:
            attachment["present_in_body"] = attachment["filename"] in storage
        if str(verified.get("parentId")) != PARENT or not all(a["present_in_body"] for a in record["attachments"]):
            raise RuntimeError("Published page parent or inline PNG verification failed")
    record["status"] = "published"
    write_json(publication_path, publication)
    print(page_url)
