# Selected fixture and identical-tensor diagnostic

Baseline fb70200f2a965238a62d039d1b4358c381df21d7. Offline CPU lease released after bounded runs; subsequent coordinator camera authorization is a separate phase and no stream was opened during this report's measurements. No serial/GPU/motors/global changes. Detector-only remains candidate; no tracker/model sweep performed.

## Narrow parity result

`parity_identical.py` reads exactly the first frame of the selected consented video. Host independently preprocesses and saves a single float32 CHW tensor. Pi hashes its independently preprocessed tensor, then loads and feeds the identical staged host tensor to NCNN. Both engines use two threads, Vulkan and fp16 packed/storage/arithmetic disabled.

Host preprocessed raw tensor SHA256 `796fa319946097c354c93317432c2fd3c68e848e610d8dd38c2152646af6cf3f`. Pi independently preprocessed SHA256 `d3b2e4dfc5ccc4d81a9fd8f909247420f236d1f2705b1bab312ea6e3939635d5`; max local preprocessing difference 0.01568628848. Pi fed-tensor hash equals host `796fa...`. Thus the prior diagnostic did not use identical inputs; independently decoded/preprocessed frame values differ. This task does not isolate video codec decoding from resize/color processing further.

With identical input, raw 84x2100 backend output max absolute difference is 0.002685546875, mean absolute 0.0000020350592, elementwise allclose(rtol=0.001, atol=0.02)=true, using the prior diagnostic's same tolerance. Report preserves raw values without a new acceptance threshold. Host decoded person `[0.4902333736,0.3115127563,0.6539580822,0.9394056956]`, confidence 0.8794113994; Pi `[0.4902334213,0.3115127563,0.6539579391,0.9394056956]`, confidence 0.8794110417. One frame supports only this narrow comparison, not accuracy/parity over a dataset. Earlier large raw mismatch was predominantly associated with differing input preprocessing, not demonstrated backend mismatch at identical input.

Real paths: host `/tmp/fms-dev/v2-ncnn-real/identical_tensor.npy`, `identical_host_output.npy`, `identical-host.json`; Pi `/home/pinky/pf-v2-ncnn-1207/identical_tensor.npy`, `identical_host_output.npy`, `identical-pi.json`. NPY file SHA256 (includes header, unlike raw tensor hash) `0e593a7d3f7fb538cb4dc69c3b5d0a05c643b28a2a3e44318c88228b9177b253`; host-output NPY `db294c0f1d9a0dbe704349533632006e2cf4cf4075eb8534292d73f8d1182c40`; Pi diagnostic JSON `5592a023a7535731ca88d074977b710b8040a60ce446f781e76e4380a3815a8b`.

## Conservative explicit selection

operator_fixture.json explicitly declares initial normalized bbox `[0.49023337,0.31151276,0.65395808,0.93940570]`, target_id=1, generation=1. It is a named offline operator-selection simulation derived from prior first-frame output, not actual human identity or a claim that the user selected this person. SelectedLock associates only one plausible overlap (IoU>=0.3) and requires that sole match IoU>=0.5. Multiple plausible detections, no match or weak match produces sticky lost; recovery requires a new explicit selection/instance. Confidence never selects a replacement. Overlap-only association cannot prove identity through crossings or occlusion.

`run_selected.py` did a fresh bounded 32-frame detector-only offline inference pass on the same approved video, saving existing detection outputs for reproducible replay. It emitted bare v1 packets to `results/selected-observations.jsonl`, source offline-selected-fixture, persisted epoch 0, integer identity/generation, unknown range/bearing null. All 32 associated valid within the experiment, 0 lost/invalid, 1.9887 s elapsed. Disconnect was invalid. No-motion harness emitted 32 explicit zero linear/angular proposals and ready=false regardless of packet validity. This experiment's valid means association succeeded, never readiness or verified human identity. Source time is local file-read completion, not camera exposure.

Pi task root `/home/pinky/pf-v2-ncnn-1207` contains real paths and hashes:

| File | SHA256 |
|---|---|
| results/selected-detections.jsonl | 86ee763066f6e256516c05a81f9a0e0633984b6086895e25c3f6108f8ff7f279 |
| results/selected-observations.jsonl | 52891a46cfed3e586780491308d6bd36916e23c06a91bd4734c55ff4e49308f2 |
| results/selected-summary.json | a039c875eef220d1dc7116296df697eb8f9fe93a956e23fdc6003cf7f18306f6 |
| results/no-motion.jsonl | 3836cbe4c63a6cf2619cfadf26f635ddc5996347d4bda44faf26bfe9e0baec8f |

Copies of these JSON/JSONL reports and identical-pi.json are in local chat scratch `pi-results`; no model/data/output artifacts added to Git.

Commands used resolved Docker executable from prior reports. Host script copied to task root; `PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/fms-dev/v2-ncnn-real/deps /usr/bin/python parity_identical.py --host --root /tmp/fms-dev/v2-ncnn-real --video <same-selected-video>`. Explicit tensor/output files and lane source/fixture staged with SCP; no directories/datasets copied. Pi from task root: `PYTHONDONTWRITEBYTECODE=1 timeout 120 venv/bin/python parity_identical.py --root /home/pinky/pf-v2-ncnn-1207 --video input/selected.mp4`, then `PYTHONDONTWRITEBYTECODE=1 timeout 120 venv/bin/python run_selected.py`. SSH key/options unchanged from measured report. Final hashes taken read-only, CPU lease released through task-update.

## Prepared live adapter and stop provenance

live_stream.py is prepared only. It takes an explicitly supplied existing HTTP MJPEG URL and inspected parts_reader (existing `person_following.sensor_fusion.mjpeg.parts`), opens only that consumer stream, never camera device or service. One background reader overwrites a capacity-one slot; take removes it and rejects old arrival, disconnect clears it, no reconnect loop. Retains unverified stream headers separately and exposes capture timestamp/clock as unknown until provenance verified. Close immediately clears mailbox. No live import/network run performed. Mailbox test ran without start or network.

Existing camera source `Servers/AI/person_following/camera/camera_stream_app.py` obtains Picamera2 SensorTimestamp, maps CLOCK_BOOTTIME to realtime with before/after bracket checks, emits X-Frame-ID, X-Capture-Timestamp-Ns, X-Clock-Domain=unix_realtime_ns and optional signature. Existing code bounds brackets to 2 ms and offset variation to 5 ms, but transmitted headers omit measured uncertainty. Source review does not prove deployed stream uses this code. The consumer must inspect real headers and verify deployed source/clock mapping; cross-machine realtime synchronization and residual uncertainty are unknown. Ingress-to-observation uses local monotonic receive time only. Sensor E2E remains N/A unless actual provenance and clock mapping uncertainty established.

No generic software stopped flag proves hardware torque-off. Existing robot_node reports authority/control state, but authoritative hardware stop requires coordinator's existing permitted read-only actuator telemetry with device identities, timestamps, torque-enable and goal/present values, plus process/serial-owner checks; this worker has no serial authorization. Do not run a robot node, ROS action, stop command or serial probe for verification. Coordinator subsequently supplied read-only XL330 values torque64=0, goal104=0, watchdog98=0, comm/error0; present128 ID1=1, ID2=0 (not exact zero for both). These are coordinator evidence, not worker measurement. Before any separately authorized live trial recheck motor/robot_node process absence, abort on armed process or uncertain ownership, and preserve torque off.

Validation: prepare_runtime fresh `/tmp/fms-dev/v2-selected-final` from mapped worktree with prescribed environment. Nine tests (selection, raw decoder, protocol) passed in 0.043 s; one additional offline mailbox test passed, total ten. Ambiguous and distant higher-confidence candidates cause sticky loss in tests. `git diff --check` passed. Config snapshot provenance unchanged. Remaining: real operator selection workflow, crossing/occlusion identity validation, camera URL/deployed timestamp verification, live resource arrays and independent QA.
