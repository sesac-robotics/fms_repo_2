"""Refresh completed analysis and publish aggregate reports under Re-ID overview."""
import html
import json
import os
from pathlib import Path

import requests
import yaml

from io_data import OUT, read_csv, records, sha256, write_json

SITE = "https://porygon.atlassian.net"
SPACE = "458755"
PARENT = "11043016"
OWNER = "Target-centric Tracking · 실험 "


def numeric(row):
    def convert(value):
        if value == "":
            return None
        try:
            return float(value)
        except ValueError:
            return value
    return {key:convert(value) for key,value in row.items()}


def refresh_analysis(folder):
    from analysis import plots
    state = json.loads((folder/"run_manifest.json").read_text())
    if state["state"] != "complete":
        raise ValueError("Analysis-only requires an already completed run")
    root = folder/"analysis"
    summary,scenarios,thresholds,latency = ([numeric(row) for row in read_csv(root/name)] for name in
        ("model_comparison.csv","scenario_comparison.csv","threshold_sweep.csv","live_pipeline.csv"))
    timelines = {}
    for scenario in ("crossing","reappearance","robot_moving"):
        for row in summary:
            csv = folder/"comparison"/row["pipeline"]/scenario/"frames.csv"
            if csv.is_file() and any(r["scenario"]==scenario for r in scenarios):
                timelines.setdefault(scenario,{})[row["pipeline"]] = read_csv(csv)
    plots(root,summary,scenarios,thresholds,timelines,latency)


def table(rows, fields):
    def cell(value):
        return html.escape(value if value not in (None,"") else "미평가")
    head = "<tr>"+"".join("<th>"+html.escape(field)+"</th>" for field in fields)+"</tr>"
    content = "".join("<tr>"+"".join("<td>"+cell(row.get(field))+"</td>" for field in fields)+"</tr>" for row in rows)
    return f"<table><thead>{head}</thead><tbody>{content}</tbody></table>"


def payloads(folder):
    from analysis import save_rows
    import matplotlib.pyplot as plt

    root = folder/"analysis"
    manifest = json.loads((folder/"run_manifest.json").read_text())
    reviewed = records(folder/"inputs")
    # Publish only aggregate counts per scenario, without original file names or boxes.
    groups = []
    for initial in reviewed["initialization"]:
        path = initial["video"]
        scenario = path.split("/")[1]
        labels = [row for row in reviewed["ground_truth"] if row["video"]==path]
        groups.append(dict(scenario=scenario,initialized=1,reviewed=len(labels),
                           uncertain=sum(r["status"]=="uncertain" for r in labels),
                           events=sum(r["video"]==path for r in reviewed["events"])))
    save_rows(root/"review_scope.csv",groups)
    if groups:
        fig,ax=plt.subplots(figsize=(8,4))
        ax.barh([r["scenario"] for r in groups],[r["reviewed"] for r in groups],color="#307d68")
        ax.set_xlabel("Manually reviewed frames")
        fig.tight_layout();fig.savefig(root/"figures/review_scope.png",dpi=150);plt.close(fig)
    figures = root/"figures"
    preparation = OUT/"preparation"
    summary = root/"model_comparison.csv"
    pages = [
      ("Person Re-ID Target-centric Evaluation Protocol","동일한 초기 대상 및 고정 Detection을 재사용했다. "
       "가중치와 Motion 설정을 고정하고 외형 연관과 대상 복구를 별도로 검토했다.",
       preparation/"video_inventory.csv",("scenario","frames","detections"),[figures/"review_scope.png"]),
      ("Person Re-ID Target Initialization & Ground Truth","초기 대상과 검증 프레임은 사람이 지정했다. "
       "판정 불가 표본은 정확도 분모에서 제외했다.",
       root/"review_scope.csv",("scenario","initialized","reviewed","uncertain","events"),[figures/"review_scope.png"]),
      ("Deep OC-SORT + Re-ID Integration","수치는 고정 검출 CSV와 실제 외부 Encoder를 사용한 순차 재생이다. "
       "GPU 벤치마크 단독 결과와 별개이며 Detector·디코딩·영상 렌더링 시간은 제외했다.",
       root/"live_pipeline.csv",("pipeline","pipeline_mean_ms","pipeline_p95_ms","pipeline_p99_ms","reid_mean_ms",
                                      "embeddings_extracted","ram_peak_sampled_bytes","vram_peak_allocated_bytes"),
       [figures/"live_pipeline_latency.png",preparation/"integration_smoke.png"]),
      ("Person Re-ID Sequential Tracking Comparison","검토된 대상 존재 프레임을 기준으로 정답과 누락을 집계했다. "
       "Negative는 검출 없는 영상이다.",summary,("pipeline","correct_target_rate","wrong_target_rate",
       "wrong_per_output","target_miss_rate","present","evaluable","target_output_coverage","negative_track_frames"),
       [figures/f"{stem}.png" for stem in ("target_output_coverage","correct_target_tracking","wrong_target","scenario_heatmap")]),
      ("Target Lock & Recovery Evaluation","재등장 후 처음 검증한 올바른 복구까지의 시간은 프레임 간격에 따른 관측 상한이다. "
       "확인되지 않은 복구는 별도로 집계했다.",summary,("pipeline","recovery_success","reappearance_events",
       "recovery_time_s","false_recovery_count","unverified_recoveries","target_absent_false_activation","absent"),
       [figures/"target_recovery_success.png",figures/"recovery_time.png",*sorted(figures.glob("state_similarity_*.png"))]),
      ("Person Re-ID Similarity Threshold Optimization",f"평가 구분은 {manifest['evaluation_mode']}이다. "
       "회복 코사인 임계값을 선택했다.",root/"selected_thresholds.csv",
       ("pipeline","threshold","calibration_scope","reviewed","wrong_target_rate"),
       [figures/"threshold_wrong_target.png",figures/"threshold_retention.png"]),
      ("Person Re-ID Final Model Selection","Wrong Target과 확인된 False Recovery를 우선했다. "
       "On-device 후보 확정은 Pinky Pro 실측 이후다. "
       + str(json.loads((root/"model_selection.json").read_text())["interpretation"]),summary,
       ("pipeline","wrong_target_rate","false_recovery_count","crossing_success","recovery_success",
       "robot_correct","correct_target_rate","recovery_time_s","pipeline_p99_ms"),
       [figures/"performance_latency_tradeoff.png",figures/"reid_enabled_disabled.png"]),
    ]
    limitations = " ".join(manifest.get("review_limitations", []))
    if not limitations:
        return pages
    return [(title, f"{prose} {limitations}", csv, fields, images)
            for title,prose,csv,fields,images in pages]


def publish(folder):
    state_file = folder/"run_manifest.json"
    state = json.loads(state_file.read_text())
    if state["state"]!="complete" or state["completed_pipelines"]!=7:
        raise ValueError("A completed seven-pipeline run is required")
    email,token = os.getenv("CONFLUENCE_EMAIL"),os.getenv("CONFLUENCE_API_TOKEN")
    if not email or not token:
        raise ValueError("Set CONFLUENCE_EMAIL and CONFLUENCE_API_TOKEN for publishing")
    manifest_file = OUT/"confluence_manifest.json"
    source = json.loads(manifest_file.read_text()) if manifest_file.exists() else {"parent_id":PARENT}
    published = {}
    with requests.Session() as session:
        session.auth = email,token
        session.headers["Accept"]="application/json"
        def api(method,path,**kw):
            try:
                result = session.request(method,SITE+path,timeout=45,**kw)
            except requests.RequestException as error:
                raise RuntimeError(f"Confluence {method} connection error") from error
            if not result.ok:
                raise RuntimeError(f"Confluence {method} HTTP {result.status_code}")
            return result.json()
        directory = "/wiki/api/v2/pages"
        for title,prose,table_file,fields,files in payloads(folder):
            existing = [row for row in api("GET",directory,params={"space-id":SPACE,"title":title})["results"]
                        if row["title"]==title]
            if len(existing)>1 or (existing and str(existing[0].get("parentId"))!=PARENT):
                raise ValueError(f"Same-title page outside the required parent: {title}")
            body = f"<p>{OWNER}{folder.name}</p><p>{html.escape(prose)}</p>"+table(read_csv(table_file),fields)
            if existing:
                page = api("GET",f"{directory}/{existing[0]['id']}",params={"body-format":"storage"})
                if OWNER not in page.get("body",{}).get("storage",{}).get("value",""):
                    raise ValueError(f"Review existing page before replacing it: {title}")
            else:
                page = api("POST",directory,json=dict(spaceId=SPACE,parentId=PARENT,status="current",title=title,
                                                      body=dict(representation="storage",value=body)))
            page_id = str(page["id"])
            entries=[]
            for image in files:
                if not image.is_file():
                    continue
                name = f"{folder.name}-{sha256(image)[:8]}-{image.name}"
                found = [item for item in api("GET",f"{directory}/{page_id}/attachments",
                                            params={"filename":name})["results"] if item["title"]==name]
                if found:
                    attachment = found[0]
                else:
                    with image.open("rb") as handle:
                        attachment=api("POST",f"/wiki/rest/api/content/{page_id}/child/attachment",
                                       headers={"X-Atlassian-Token":"nocheck"},
                                       files={"file":(name,handle,"image/png")})["results"][0]
                entries.append(dict(id=attachment["id"],filename=name))
                body+=f'<ac:image><ri:attachment ri:filename="{html.escape(name,quote=True)}" /></ac:image>'
            route=f"{directory}/{page_id}"
            api("PUT",route,json=dict(id=page_id,status="current",title=title,
                                      version=dict(number=page["version"]["number"]+1,message="Sequential tracking results"),
                                      body=dict(representation="storage",value=body)))
            check=api("GET",route,params={"body-format":"storage"})
            value=check["body"]["storage"]["value"]
            if str(check.get("parentId"))!=PARENT or not all(item["filename"] in value for item in entries):
                raise RuntimeError(f"Unable to verify published PNGs: {title}")
            published[title]=dict(page_id=page_id,url=f"{SITE}/wiki/spaces/PORYGON/pages/{page_id}",
                                  status="published_verified",attachments=entries)
            source.update(run=folder.name,result_pages=published)
            write_json(manifest_file,source)
    state.update(publication="published",confluence=published)
    state.pop("publication_error",None)
    write_json(state_file,state)
