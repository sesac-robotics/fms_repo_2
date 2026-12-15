"""Build a shared, audited query-gallery protocol and evaluate cosine scores."""
import argparse
from collections import defaultdict
from datetime import datetime
import itertools
from pathlib import Path
import re

import numpy as np
from sklearn.metrics import average_precision_score, precision_recall_curve, roc_auc_score, roc_curve

from annotate_identity import ANONYMOUS_ID, BODY_COVERAGES, IMAGE_QUALITIES, STATUSES, VISIBILITIES
from common import DATA, approved_videos, read_csv, sha256, write_csv, write_json


def unique(rows, key):
    result = {}
    for row in rows:
        if not row[key] or row[key] in result:
            raise ValueError(f"Missing or duplicate {key}: {row[key]!r}")
        result[row[key]] = row
    return result


def build_protocol(dataset, split_file, output, gap=24, crops_per_identity_video=12,
                   max_pairs_per_stratum=200, consent=None):
    if min(gap, crops_per_identity_video, max_pairs_per_stratum) < 1:
        raise ValueError("Sampling limits must be positive")
    manifest_file = dataset / "crop_manifest.csv"
    label_file = dataset / "identity_annotations.csv"
    if not manifest_file.exists() or not label_file.exists():
        raise ValueError("Dataset or human annotation CSV is unavailable")
    consent = consent or dataset / "consented_videos.csv"
    if not consent.is_file():
        raise ValueError("A confirmed consent CSV is required")
    input_digests = {path: sha256(path) for path in (manifest_file, label_file, split_file, consent)}
    crops = unique(read_csv(manifest_file), "crop_id")
    labels = unique(read_csv(label_file), "crop_id")
    if not labels:
        raise ValueError("Human-verified annotations are required")
    if labels.keys() - crops.keys():
        raise ValueError("Labels refer to crops outside the current manifest")
    for label in labels.values():
        status = label["annotation_status"]
        if status not in STATUSES or not re.fullmatch(r"R[0-9]{3,8}", label["reviewer"]):
            raise ValueError("Every submitted label must have an anonymous reviewer and valid status")
        if not datetime.fromisoformat(label["reviewed_at"]).tzinfo:
            raise ValueError("Review timestamps must contain a timezone")
        if status == "verified" and (not ANONYMOUS_ID.fullmatch(label["person_id"]) or
                                     label["visibility"] not in VISIBILITIES):
            raise ValueError("Invalid identity or visibility in reviewed label")
    assignment = unique(read_csv(split_file), "video")
    if assignment.keys() - approved_videos(consent):
        raise ValueError("Each evaluation video must still be confirmed on the consent list")
    if assignment.keys() - {row["video"] for row in crops.values()}:
        raise ValueError("Split refers to videos outside the current manifest")
    group_partitions = defaultdict(set)
    for item in assignment.values():
        if item["split"] not in {"validation", "test"} or item["role"] not in {"query", "gallery"}:
            raise ValueError("Split must be validation/test and role must be query/gallery")
        group_partitions[item["session"] or item["video"]].add(item["split"])
    if any(len(parts) > 1 for parts in group_partitions.values()):
        raise ValueError("Session leakage between validation and test")
    pending = sum(key not in labels for key, crop in crops.items() if crop["video"] in assignment)
    if pending:
        raise ValueError(f"{pending} crops in assigned videos still require manual review")
    by_video = defaultdict(list)
    for key, label in labels.items():
        crop = crops[key]
        if crop["video"] in assignment and label["annotation_status"] == "verified":
            quality, body = label.get("image_quality") or "unknown", label.get("body_coverage") or "unknown"
            if quality not in IMAGE_QUALITIES or body not in BODY_COVERAGES:
                raise ValueError("Published review grades must use the annotation values")
            by_video[crop["video"], label["person_id"]].append(dict(
                crop, person_id=label["person_id"], visibility=label["visibility"],
                image_quality=quality, body_coverage=body, annotation_status="verified"))
    partitions = defaultdict(list)
    for (video, _), rows in sorted(by_video.items()):
        selected = []
        last = -gap
        for row in sorted(rows, key=lambda item: (int(item["frame_index"]), item["crop_id"])):
            frame = int(row["frame_index"])
            if frame - last >= gap:
                selected.append(row)
                last = frame
        indices = np.linspace(0, len(selected)-1, min(crops_per_identity_video, len(selected)), dtype=int)
        key = assignment[video]["split"], assignment[video]["role"]
        partitions[key].extend(selected[i] for i in indices)
    protocol = {}
    rng = np.random.default_rng(42)
    for split in ("validation", "test"):
        query, gallery = partitions[split, "query"], partitions[split, "gallery"]
        by_stratum = defaultdict(list)
        for qi, gi in itertools.product(range(len(query)), range(len(gallery))):
            q, g = query[qi], gallery[gi]
            stratum = q["video"], g["video"], q["person_id"], g["person_id"]
            by_stratum[stratum].append((qi, gi, int(q["person_id"] == g["person_id"])))
        pairs = []
        for stratum in sorted(by_stratum):
            items = by_stratum[stratum]
            subset = rng.choice(len(items), size=min(len(items), max_pairs_per_stratum), replace=False)
            pairs.extend(items[i] for i in sorted(subset))
        if {pair[2] for pair in pairs} != {0, 1}:
            raise ValueError(f"{split} lacks independent cross-video positive and negative pairs")
        protocol[split] = dict(query=query, gallery=gallery, pairs=np.asarray(pairs))
    if any(sha256(path) != digest for path, digest in input_digests.items()):
        raise ValueError("Reviewed input files changed while building the protocol")
    write_json(output / "protocol_audit.json", dict(
        split_source=split_file.name, split_sha256=input_digests[split_file],
        crop_manifest_sha256=input_digests[manifest_file], consent_sha256=input_digests[consent],
        label_sha256=input_digests[label_file], frame_gap=gap, max_crops_per_identity_video=crops_per_identity_video,
        max_pairs_per_identity_video_stratum=max_pairs_per_stratum, random_seed=42,
        video_leakage=False, provided_session_leakage=False,
        session_groups_missing=sum(not row["session"] for row in assignment.values()),
        identities_shared_across_splits=len(
            {r["person_id"] for role in ("query", "gallery") for r in protocol["validation"][role]}
            & {r["person_id"] for role in ("query", "gallery") for r in protocol["test"][role]}),
        counts={split: {role: len(items) for role, items in value.items()} for split, value in protocol.items()}))
    for split, bundle in protocol.items():
        for role in ("query", "gallery"):
            write_csv(output / f"{split}_{role}.csv", bundle[role], tuple(bundle[role][0]))
        rows = [dict(query=bundle["query"][q]["crop_id"], gallery=bundle["gallery"][g]["crop_id"], same=int(y))
                for q, g, y in bundle["pairs"]]
        write_csv(output / f"{split}_pairs.csv", rows, ("query", "gallery", "same"))
    return protocol


def roc_points(y, scores):
    far, tar, thresholds = roc_curve(y, scores, drop_intermediate=False)
    thresholds[0] = np.nextafter(float(scores.max()), np.inf)
    return far, tar, thresholds


def validation_threshold(y, scores):
    far, tar, thresholds = roc_points(y, scores)
    valid = np.flatnonzero(far <= .01)
    return float(thresholds[valid[np.argmax(tar[valid])]])


def search_metrics(similarities, query, gallery, threshold):
    gallery_ids = np.asarray([g["person_id"] for g in gallery], dtype=str)
    relevant = np.asarray([q["person_id"] for q in query], dtype=str)[:, None] == gallery_ids
    ordered = np.take_along_axis(relevant, np.argsort(-similarities, axis=1, kind="stable"), axis=1)
    present = ordered.any(axis=1)
    ranks = ordered[present]
    precision = np.cumsum(ranks, axis=1) / np.arange(1, ranks.shape[1]+1)
    best = similarities.max(axis=1)
    return dict(rank1=float(ranks[:, 0].mean()) if len(ranks) else None,
                rank5=float(ranks[:, :5].any(axis=1).mean()) if len(ranks) and ranks.shape[1] >= 5 else None,
                map=float(np.mean((precision*ranks).sum(axis=1) / ranks.sum(axis=1))) if len(ranks) else None,
                target_absent_rejection_rate=float((best[~present] < threshold).mean()) if (~present).any() else None,
                present_queries=int(present.sum()), target_absent_queries=int((~present).sum()))


COHORTS = {
    "all": None,
    "static": ("category", "static"),
    "dynamic": ("category", "dynamic"),
    "crossing": ("scenario", "crossing"),
    "reappearance": ("scenario", "reappearance"),
    "robot_moving": ("scenario", "robot_moving"),
    "quality_normal": ("image_quality", "normal"),
    "quality_low": ("image_quality", "low"),
    "quality_unknown": ("image_quality", "unknown"),
    "body_full": ("body_coverage", "full_body"),
    "body_partial": ("body_coverage", "partial_body"),
    "body_unknown": ("body_coverage", "unknown"),
    "visibility_full": ("visibility", "full"),
    "visibility_partial": ("visibility", "partial"),
    "visibility_occluded": ("visibility", "occluded"),
}


def verification_metrics(scores, y, threshold):
    pos, neg = scores[y == 1], scores[y == 0]
    result = dict(roc_auc=None, average_precision=None, eer=None, tar_at_far_1pct=None, threshold=threshold,
                  tar=float(np.mean(pos >= threshold)) if len(pos) else None,
                  far=float(np.mean(neg >= threshold)) if len(neg) else None,
                  frr=float(np.mean(pos < threshold)) if len(pos) else None,
                  same_mean=float(pos.mean()) if len(pos) else None,
                  different_mean=float(neg.mean()) if len(neg) else None,
                  positive_pairs=len(pos), negative_pairs=len(neg))
    if len(pos) and len(neg):
        far, tar, _ = roc_points(y, scores)
        frr = 1-tar
        result.update(roc_auc=float(roc_auc_score(y, scores)),
                      average_precision=float(average_precision_score(y, scores)),
                      eer=float(np.interp(0, far-frr, (far+frr)/2)),
                      tar_at_far_1pct=float(tar[far <= .01].max()))
    return result


def cohort_metrics(similarities, scores, y, qi, query, gallery, threshold):
    results = []
    for cohort, condition in COHORTS.items():
        selected = np.asarray([condition is None or row.get(condition[0], "unknown") == condition[1] for row in query])
        pair_selection = selected[qi]
        query_rows = [row for row, keep in zip(query, selected) if keep]
        search = search_metrics(similarities[selected], query_rows, gallery, threshold)
        results.append(dict(cohort=cohort, query_count=len(query_rows), gallery_count=len(gallery), **search,
                            **verification_metrics(scores[pair_selection], y[pair_selection], threshold)))
    return results


def evaluate(protocol, embedding_file, output):
    with np.load(embedding_file, allow_pickle=False) as archive:
        ids, features = archive["crop_ids"].tolist(), archive["features"]
    required = {row["crop_id"] for split in protocol.values() for role in ("query", "gallery") for row in split[role]}
    if (len(ids) != len(set(ids)) or set(ids) != required or features.ndim != 2 or len(features) != len(ids)
            or not np.isfinite(features).all() or not np.allclose(np.linalg.norm(features, axis=1), 1, atol=1e-5)):
        raise ValueError("Embedding file does not match the audited protocol and unit-norm requirement")
    by_id = dict(zip(ids, features))
    values = {}
    for split, bundle in protocol.items():
        q, g = (np.stack([by_id[row["crop_id"]] for row in bundle[role]]) for role in ("query", "gallery"))
        similarities = (q @ g.T).astype(np.float64).clip(-1, 1)
        qi, gi, same = bundle["pairs"].T
        values[split] = (similarities, similarities[qi, gi], same, qi, gi)
    validation_scores, validation_y = values["validation"][1:3]
    threshold = validation_threshold(validation_y, validation_scores)
    decision = verification_metrics(validation_scores, validation_y, threshold)
    write_json(output / "threshold_selection.json",
               {"objective": "maximum validation TAR at validation FAR <= 0.01",
                "maximum_far": .01, "metrics": decision})
    similarities, scores, y, qi, gi = values["test"]
    pos, neg = scores[y == 1], scores[y == 0]
    far, tar, roc_thresholds = roc_points(y, scores)
    precision, recall, pr_thresholds = precision_recall_curve(y, scores)
    query, gallery = (protocol["test"][role] for role in ("query", "gallery"))
    cohorts = cohort_metrics(similarities, scores, y, qi, query, gallery, threshold)
    write_csv(output / "cohorts.csv", cohorts, tuple(cohorts[0]))
    result = {key: value for key, value in cohorts[0].items() if key != "cohort"}
    write_json(output / "metrics.json", result)
    write_csv(output / "roc.csv", (dict(far=f, tar=t, threshold=h) for f, t, h in zip(far, tar, roc_thresholds)),
              ("far", "tar", "threshold"))
    write_csv(output / "pr.csv", (dict(precision=p, recall=r, threshold=h)
              for p, r, h in zip(precision, recall, [*pr_thresholds, ""])), ("precision", "recall", "threshold"))
    lower, upper = min(.30, np.floor(scores.min()*100)/100), max(.95, np.ceil(scores.max()*100)/100)
    rows = [dict(threshold=round(t, 2), far=float(np.mean(neg >= t)), frr=float(np.mean(pos < t)))
            for t in np.round(np.arange(lower, upper+.005, .01), 2)]
    write_csv(output / "threshold.csv", rows, ("threshold", "far", "frr"))
    rows = [dict(score=float(score), same=int(label), scenario=query[q]["scenario"],
                 gallery_scenario=gallery[g]["scenario"], distance_cm=query[q]["distance_cm"],
                 direction=query[q]["direction"], category=query[q]["category"], visibility=query[q]["visibility"],
                 image_quality=query[q]["image_quality"], body_coverage=query[q]["body_coverage"])
            for q, g, score, label in zip(qi, gi, scores, y)]
    write_csv(output / "scores.csv", rows, tuple(rows[0]))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=DATA)
    parser.add_argument("--split", type=Path, required=True)
    parser.add_argument("--embeddings", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--consent-list", type=Path)
    args = parser.parse_args()
    print(evaluate(build_protocol(args.dataset, args.split, args.output / "protocol", consent=args.consent_list),
                   args.embeddings, args.output))
