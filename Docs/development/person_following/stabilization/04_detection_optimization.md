# Pico detection overlap audit

The legacy Pico cache contains 137 pairs with IoU ≥ 0.90 across 130 of 5,836 frames before tracking. The deployed-mode postprocessor admits overlapping person proposals by design. The cache and source review revealed no decoder or filter defect that explains these pairs. Keep all valid proposals at the detector boundary, including crossing candidates, and retain the Pico model, size and confidence cutoff.

## Detector and cache provenance

- Worker worktree `stab-detection` and coordinator main both started at `5d6709e00957f82a202fabc7991e39141be48806`. The coordinator's `03_cached_baseline.md` supplied the initial counts and three representative frame keys. The worktree and historical source copies of the Pico adapter, CSV writer, detector, detection validator and clipping function matched after newline normalization.
- `experiments/detection/evaluate_deimv2.py` converts BGR to RGB, resizes to 480 × 480 for this run, and forwards the backbone and encoder through the decoder. The decoder emits `pred_logits` and normalized `pred_boxes`. The local `models/DEIMv2/engine/deim/postprocessor.py` converts normalized center-format boxes to xyxy and scales by `[width, height, width, height]`. The Pico snapshot sets 300 top query/class entries for 200 decoder queries. The focal branch takes sigmoid and flattened TopK, then gathers boxes by query and returns contiguous class IDs in deploy mode. The adapter retains class 0 and score ≥ 0.15, clips to frame dimensions, and returns the resulting boxes and scores. Each query has a single class-0 score, and separate queries can yield highly overlapping boxes.
- The legacy writer in `experiments/detection/evaluate_yolo.py` serializes those adapter-result lists directly under the zero-based `frame_index`. The CSV is postprocessed detector output before tracking. In the current worktree, `person_following/detector.py` forwards the same adapter result through `valid_detections` in `experiments/reid/target_tracking/io_data.py`. That function rejects invalid boxes and scores and uses the crop helper's floor-left/top and ceil-right/bottom clipping. It retains the original proposal indices and has no overlap filtering. `person_following/pipeline.py` passes the list to `frame_with_gate`; its later selection-preview filtering is a separate consumer.
- The archived run config records Pico 480 at confidence 0.15 with 25/25 clips completed. All 18,634 cached boxes had finite in-range scores and positive area within their reported source dimensions. Recomputing IoU after applying the current validator's clipping geometry to the same cached boxes kept all 18,634 proposals. The count on that geometry was 136 high-overlap pairs in 128 frames, including 132 of the original 137 high-overlap pairs. There were zero exactly equal box pairs before or after rounding. This checks the clipping boundary on the cache and leaves raw query provenance and current live output unmeasured.

## Cached-only comparison

The baseline keeps the complete per-frame list. The comparison adds a single offline rule: visit higher confidence first (original index breaks ties), suppress a candidate if its IoU with a retained candidate is ≥ 0.90, and return surviving indices in original order. All other inputs were held fixed. IoU uses the saved float xyxy values and no inclusive-pixel adjustment.

| Scope | Frames | Cached boxes | Pairs | Frames with IoU ≥ 0.90 | Pairs with IoU ≥ 0.90 | Boxes removed |
|---|---:|---:|---:|---:|---:|---:|
| All | 5,836 | 18,634 | 44,707 | 130 | 137 | 135 |
| Dynamic | 2,764 | 5,233 | 6,686 | 59 | 63 | 61 |
| Static | 2,250 | 13,401 | 38,021 | 71 | 74 | 74 |
| Negative | 822 | 0 | 0 | 0 | 0 | 0 |
| Crossing clip | 545 | 1,703 | 3,980 | 19 | 19 | 19 |
| Annotated crossing interval, 93–170 inclusive | 78 | 415 | 1,100 | 3 | 3 | 3 |

The comparison kept 18,499 boxes overall and 412 of 415 in the crossing interval. Removed proposals amounted to 0.72% of the archived boxes. The box count does not measure downstream latency, tracking quality, or identity retention.

### Representative frames

The first three rows reproduce the strongest overlaps in the static slice, robot-moving clip and crossing clip. The crossing clip's maximum at 421 occurs inside the annotated reappearance window (388–450). Frame 143 is the strongest pair within the separately annotated crossing window; its scores differ by only 0.003213. Frame 224 tests the effect on an indexed selected-target reference. Coordinates are rounded for display. Indices are zero-based within each cached detection list.

| Scene and frame | Retained index, confidence, xyxy | Removed index, confidence, xyxy | Pair IoU | All boxes before → after |
|---|---|---|---:|---:|
| Static side 50 cm, 70 | 0 · .588275 · (272.94, 4.79, 591.07, 475.85) | 1 · .365160 · (272.13, 5.28, 591.75, 475.85) | .994293 | 4 → 3 |
| Robot moving, 299 | 2 · .440245 · (1.10, 122.90, 91.61, 388.76) | 3 · .342761 · (0.86, 122.62, 91.87, 389.81) | .989490 | 5 → 4 |
| Crossing clip, reappearance frame 421 | 0 · .663223 · (9.45, 4.58, 301.34, 459.54) | 2 · .152497 · (10.63, 5.54, 298.99, 459.17) | .985012 | 4 → 3 |
| Crossing interval, 143 | 0 · .590378 · (171.33, 3.48, 469.34, 466.73) | 1 · .587165 · (169.58, 6.26, 470.39, 468.25) | .981602 | 6 → 5 |
| Robot moving, 224 | 0 · .419474 · (580.35, 4.88, 638.54, 419.34) | 1 · .322637 · (580.73, 3.49, 639.15, 430.46) | .954598 | 4 → 2 |

The other crossing-interval removals were index 7 at frame 134 (IoU .975043 with index 0) and index 6 at frame 144 (IoU .964767 with index 1). Frame 143 also retained index 5 at (326.46, 4.71, 469.82, 464.20), a narrower proposal inside much of the same area. The geometry admits several plausible interpretations during occlusion.

### Label coverage and decision

- All 85 selected-target review rows joined by video/frame. All 62 `present` rows pointed to the exact cached box by index and coordinates. Three present frames lost candidates (robot-moving 224 and 288, reappearance 116). At robot-moving frame 224 the comparison removed the explicitly labeled box and the best IoU to that cached reference moved from 1.000000 to .954598. The other two retained best IoU 1.000000. No best-reference IoU crossed from ≥ .50 to < .50. These are selected-reference retention checks because the references were taken from the detector cache.
- Crossing frames 96, 128 and 160 have selected-target labels. The three changed frames in the crossing window have no selected-target labels. To check for additional identity evidence, 82 verified Re-ID crops were joined by crop ID, video/frame/index, floor/ceil-clipped box and confidence. The crop dataset summary also records the audited detector CSV's SHA-256. Only one high-overlap pair had a verified crop on either endpoint, and none had verified crops on both. That sole verified endpoint was the proposal removed at frame 172 in the crossing clip (index 5, confidence .213195); the retained index 3 (.433218, pair IoU .982967) has no verified identity label. Frame 172 is two frames beyond the annotated crossing interval.
- These inputs cannot establish whether a retained box represents the same person as its removed counterpart on any of the ≥ .90 pairs. The comparison can remove a verified crop or a labeled target proposal even when the remaining geometry looks similar. Keep the detector's current proposals. Detection precision, recall, and AP are N/A because validated all-person frame boxes were unavailable. The comparison did not replay Deep OC-SORT or measure tracker accuracy.

## Inputs and checks

All paths below are relative to `/root/fms_repo_2/Servers/AI` inside `strawberry-ai`. The three sample clips were `static/side/050cm/1_050cm_side_20261124_151124_019205.mp4`, `dynamic/robot_moving/3_robot_moving_20261125_101730_204279.mp4` and `dynamic/crossing/2_crossing_20261124_151906_082570.mp4`; only cache rows were read for them.

| Input | SHA-256 |
|---|---|
| `results/detection/deimv2-pico_imgsz480_conf0.15_20261125_062815/frame_results.csv` | `b11c722055426337ea29b74545bbbeefaebdaf8a2cacddc12b9d3051a76fa207` |
| Same run, `config.json` | `dab5f96720a3f6ac92f3267a954d0bd06ce76b4bdd176a1013948e1b1512b475` |
| Same run, `video_summary.csv` | `3d41f7a1f72a57aa919c04909d26424d0311cb2e0588c39f509bcd3e0a6e7e71` |
| `results/reid/target_tracking/review/target_ground_truth.csv` | `358657f6d2d4bc2a65b900bc860b81a2abded9b51967092dff3e4f2b097cb9b0` |
| Same review, `target_events.csv` | `a030a67e673cd71f1418ce81ffc1514dd15ccd20d46e58359e3c866bf17e23fe` |
| `data/reid_dataset/crop_manifest.csv` | `a72274ba70360df3da0a073e8fa39c4baebccc97fd59158d15a381a6e9d81e36` |
| Same dataset, `identity_annotations.csv` | `6f8210b8d09fc5d782b947a557c2685bdf57872eda965d0cdd689c8e31bd9313` |
| Same dataset, `dataset_summary.json` | `92af217e9a8bacf096f5fb1421da12f64184b91a67cbafa8b5cd436ed125e9da` |
| `models/DEIMv2/engine/deim/postprocessor.py` | `39a14f525eebac9f2a378b399ca24593b066648ad80ffebe21ede11ded64f18e` |
| Local Hugging Face Pico config, snapshot `849bb61f94f3d42a8977cabb38b998fa91fed44a` | `ae9c327e8d281e626e324660d8c71480abe8ac6c91dd4fe57645480d82e6b84f` |

The checks used only standard-library Python through stdin. Both configured dependency directories existed. The audit read historical files, compared source text and ASTs to the mapped worktree, validated frame keys and box counts, computed both geometry views, compared retention with exact reference indices, and joined verified crops before counting labeled endpoints. No model, runtime preparation, video decoder, service, network request, or GPU was needed. The workspace diff contains this report only and is unstaged.

```powershell
# Pipe the audit Python to this command on the Windows host.
& '<USER_HOME>/AppData/Local/Programs/DockerDesktop/resources/bin/docker.exe' exec -i -e CUDA_VISIBLE_DEVICES=-1 -e PYTHONDONTWRITEBYTECODE=1 -e HF_HUB_OFFLINE=1 -e PYTHONPATH=/tmp/mate1-phase9-api-deps:/root/fms_repo_2/Servers/AI/results/person_following/phase6/runtime strawberry-ai /usr/bin/python -B -
```

The comparison's core logic uses the following code with each row's JSON `detections` list in CSV order. For a category or annotated interval, sum `len(boxes)`, `len(pairs)`, `bool(high)`, `len(high)` and `len(boxes) - len(kept)` across frames.

```python
from itertools import combinations

def iou(a, b):
    width = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])
    return intersection / (area_a + area_b - intersection)

def compare(boxes):
    xyxy = [box["bbox"] for box in boxes]
    pairs = [(iou(xyxy[i], xyxy[j]), i, j)
             for i, j in combinations(range(len(xyxy)), 2)]
    high = [pair for pair in pairs if pair[0] >= 0.90]
    kept = []
    for i in sorted(range(len(boxes)), key=lambda i: -boxes[i]["confidence"]):
        if all(iou(xyxy[i], xyxy[j]) < 0.90 for j in kept):
            kept.append(i)
    return pairs, high, sorted(kept)
```
