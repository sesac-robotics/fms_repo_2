# Stage D independent QA

## Source and input provenance

The baseline was the clean Orca `stab-qa` worktree at `5d6709e00957f82a202fabc7991e39141be48806`. The candidate was the integrated, uncommitted snapshot from `<WORKSPACE>/fms_repo_2`. Its checked-out branch was `feature/person-following` with the same HEAD. The literal local `main` ref was `3d67c259c6c2e6da935ea29b938fa7bda2f2c789` and had neither `person_following/control.yaml` nor `person_following/session.py`. The comparison uses the candidate that contains the stabilization changes.

I reviewed reports 02, 06, 07 and 08, the integrated Target, Following and Session changes, and the new tests. Each source snapshot was prepared with its mounted `tools/dev/prepare_runtime.py` inside `strawberry-ai`. The following directories contain the executed sources and task artifacts.

| Run | Runtime directory |
| --- | --- |
| Baseline | `/tmp/fms-dev/stab-d-0c7092c0-baseline` |
| Candidate | `/tmp/fms-dev/stab-d-0c7092c0-candidate-session` |

Both runs used DEIMv2 Pico 480 at confidence 0.15, OSNet x1.0, Deep OC-SORT and Hybrid Re-ID. I copied the same new harness from the mounted coordinator checkout to both runtimes. CPU preflight compared the manifest files byte-for-byte and verified **25 clips, 5,836 frames, six reviewed seeds and 85 sparse target labels**. The frame inventory is historical metadata. Each replay decodes the videos and runs current inference.

The regression harness blocks Python socket connections and Python writes through shared links. The task-owned launcher `restrict_writes.py` adds Linux Landlock ABI 7 enforcement for filesystem mutations, allowing writes in that replay's runtime and device opens for `/dev/dxg` and `/dev/null`. Write-opening both checkpoint files was rejected by the kernel before each preflight and replay. Run from the corresponding runtime with the two dependency paths prescribed in AGENTS.md.

```sh
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH=/tmp/mate1-phase9-api-deps:/root/fms_repo_2/Servers/AI/results/person_following/phase6/runtime
CUDA_VISIBLE_DEVICES= timeout -k 5 90 /usr/bin/python -Bu restrict_writes.py experiments/person_following/stabilization_regression.py --preflight
CUDA_VISIBLE_DEVICES=0 timeout -k 15 900 /usr/bin/python -Bu restrict_writes.py experiments/person_following/stabilization_regression.py
```

| Shared input | SHA-256 |
| --- | --- |
| `preflight.json`, including all 25 clip hashes and resolved configuration | `0c3cf179f7289c50299d8179741b8ec45d9d4204756fd19a32c9e7e86746d473` |
| `snapshot_manifest.json` | `51733c6239cd3fc04fdb546e9dc747cc85935ad16d6a7f2534d1920a8160893f` |
| `stabilization_regression.py` | `2066f4b6303e9efddc346f913ad57e0df3bf32ef2049fc9b31bb4f86dfc64b0a` |
| `person_following/control.yaml` | `fc0e955e4e3d1728f318ae29fcdee7ac49e53b48418d20fbac1d22daf3686ec8` |
| `person_following/config.yaml` | `f5c167f93feae59d861c06433d351bfee7599752a9c53655d95c9112d520aa1b` |
| Phase 6 base configuration `final_config.yaml` | `12aa0956987d384baa8775f3a8a33f7c6656cb53579fe42f1e57c71e244452c7` |
| Phase 5 recovery `selected_config.yaml` | `a99d7435dc1d0be46c6941d1cf0b4dcd53e941ba970b436cb4efa4b6051d73b4` |
| Deep OC-SORT `deepocsort.yaml` | `24344feb0dd41c486263c370fd380ca06eb16eadb9288f564c53c57c0bbcbd4b` |
| API and reviewed seed `target_initialization.csv` | `3fb9eeee5fdb192f5306b2ac5fe52f934d85ec1c88a0e15e9c998ec94749bc19` |
| `target_ground_truth.csv` | `358657f6d2d4bc2a65b900bc860b81a2abded9b51967092dff3e4f2b097cb9b0` |
| `consented_videos.csv` | `42e77f853336d07e1ad647647cf0f5391344c075c2e123fcebf2a1b9c5e6d346` |
| Historical detection `frame_results.csv` | `b11c722055426337ea29b74545bbbeefaebdaf8a2cacddc12b9d3051a76fa207` |
| OSNet `osnet_x1_0.pth` | `48df972f72887b95cf3b43b3a07c3a7d2398381aea0f9cae64a7ef11d512b727` |
| Pico cached `config.json` | `ae9c327e8d281e626e324660d8c71480abe8ac6c91dd4fe57645480d82e6b84f` |
| Pico cached `model.safetensors` | `788b3a42297333ae3d47c337a89d859187f9000a7303f748773e88db8a454e0f` |

| Executed module | Baseline SHA-256 | Candidate SHA-256 |
| --- | --- | --- |
| Target `experiments/reid/target_tracking/pipeline.py` | `dc34db3438bfa4d9dd73802be105a751eda7b8a45343a37e87e17bdeecae11b1` | `5731b55ef6a492fc5f2a482f2b1aeb78d61559b3228355307f420a1bd7dda9dd` |
| Following `person_following/pipeline.py` | `ef8484f39af10407da965f805435a0f94f52e76717f2fe47d8306889698665a4` | `750c648d445a92112dc6ec85e8c19c21978cc405b503dc7d9ac7993480705b21` |
| `person_following/session.py` | `423d42c7754bcc4dccc1e1f458bd795db264c1a1822a741a9dd41f2477fbd186` | `a3a85b1916490674b1e7b0b4baabc56b6e3a49f4071b7ca82d5a0cbd52e00d38` |

## CPU regressions and stale selection

The CPU checks ran with CUDA hidden and offline Ultralytics and Hugging Face settings. The unittest runner and Stage C in-process FastAPI fixture blocked Python socket connections and DNS. The baseline used copies of the new regression tests to expose the original failures. The two camera-only checks used synthetic stream fixtures and set the reference time directly to bypass the calibration-dependent shared setup.

| Check | Baseline | Candidate |
| --- | --- | --- |
| Target initialization, 7 test methods | Six assertion failures, including four subtests, plus one error. Missing associations produced `TRACKING`, manual selection accepted a missing association, and a skipped seed reached recovery with no anchor. | 7 passed. Coverage includes private ID 0, no current association, skipped and ambiguous seeds, the Hybrid initialization trigger, and manual selection and reset. |
| Spatial plus Session lifecycle, 9 test methods | Four baseline spatial checks and the fresh-preview case passed. Three failures and four errors across methods and subtests reproduced stale selection reaching the mocked initializer, stale identity staying `TRACKING`, source double-close, and an uncaught worker `KeyError`. The no-spatial old-epoch fixture also encountered the missing baseline `stale` field. | 9 passed. Both current live and paused offline previews can initialize, all three stale cases are rejected, the prior source closes once, and an injected failure becomes terminal with stale telemetry. |
| Existing tracking contract | 5 passed | 5 passed |
| Full isolated sensor fusion suite | Discovery failed because `experiments.sensor_fusion.follow_command_dry_run` is absent. | 3 passed, 1 skipped for the absent converter, 21 setup errors for missing `person_following/sensor_fusion/mate1.yaml`. |
| Camera-only fixture | — | 2 passed. Legacy and timestamped multipart parsing, rejection of an old capture on reconnect, and acceptance of a reset sequence in a new camera epoch. |

The fusion control subset independently reproduced the three passes and one skip. The runtime helper initially copied ignored local YAML from the coordinator checkout. I removed those copies from the QA runtime before fusion execution and supplied no replacement. The projection, calibration and scan-sync checks that require that device configuration remain unverified in this isolated run. The broader integration totals in report 06 rely on the coordinator's local configuration.

The task-owned `qa_cpu_tests.py` runs unittest with a socket audit hook. From either runtime, the invocations are `/usr/bin/python -Bu restrict_writes.py qa_cpu_tests.py` followed by the arguments below, using the dependency environment above with `CUDA_VISIBLE_DEVICES=`, `YOLO_OFFLINE=true`, `YOLO_AUTOINSTALL=false`, `HF_HUB_OFFLINE=1`, and cache directories inside that runtime.

```text
discover -v -s experiments/person_following/control_interface -p 'test_*.py'
-v person_following.test_tracking_initialization
-v tools.deepstream.test_tracking_contract
discover -v -s experiments/sensor_fusion -p test_fusion.py
-v experiments.sensor_fusion.test_fusion.ControlTests
```

`Session.initialize` now checks the same receive age, capture age and camera epoch predicate as `Session.snapshot` before entering `Following.initialize`. The latter still checks the requested frame, target lock, eligibility and private track association. Worker errors and stale snapshots retain the historical lock while expiring current visibility and control evidence. Stage C's copied HTTP/WS probe exercised the real endpoint and authorization path in-process, with synthetic data and mocked source and result assembly.

| HTTP/WS check | Baseline | Candidate |
| --- | --- | --- |
| Fresh exact frame, wrong frame, locked second selection | 200, 409, 409 | 200, 409, 409 |
| Reset, then request the prior frame and preview | 200, 409, 204 | 200, 409, 204 |
| Expired paused preview | Stale, initialization advertised, HTTP 200 | Stale, initialization unavailable, HTTP 409 |
| Preview from prior camera epoch | Stale, initialization unavailable, HTTP 200 | Stale, initialization unavailable, HTTP 409 |
| WebSocket camera disconnect, same revision within each run | `LOST` target, `TRACKING` identity, historical ID 7, `STOP` | `LOST` target and identity, historical ID 7, `STOP` |

The shared API identifies a selection by frame and detection index. A delayed offline selection can still name a reused frame index after a seek. This was a source-review finding, consistent with Stage C. Deployment-specific APIs, live capture, sensor timing and robot behavior were outside the replay and fixtures.

## Full offline GPU replay

Both lanes exited 0 and accounted for every expected frame in order. Both used Python 3.12.3, Torch 2.15.0+cu134, CUDA 13.4 and the same RTX 4080 SUPER with matmul and cuDNN TF32 disabled. Baseline ran from 02:52:27 to 02:54:01 UTC and candidate from 02:54:01 to 02:55:36 UTC on 2026-12-05. The existing AI service remained PID `163907` with the same start time and sampled CPU time. Container `nvidia-smi` listed that process as the sole visible compute application before and after each replay. Windows also showed desktop applications on the WDDM device. The QA GPU slot was released at 02:55:36 UTC.

| Clip group | Clips | Frames per lane | Frames with accepted person boxes | Accepted boxes |
| --- | ---: | ---: | ---: | ---: |
| Dynamic, six reviewed seeds | 6 | 2,764 | 2,424 | 5,246 |
| Static, unseeded | 18 | 2,250 | 2,250 | 13,374 |
| Negative, unseeded | 1 | 822 | 0 | 0 |
| Total | 25 | 5,836 | 4,674 | 18,620 |

The ordered accepted detection records, including coordinates and confidence, matched exactly frame by frame. The public track records also matched, with 4,878 rows across 4,198 frames in each lane. All six seeds initialized with a valid track in both runs. Target states, IDs, target boxes, visibility, events and seed outcomes matched on every frame. In each lane there were 1,969 `TRACKING`, 780 `LOST`, 15 `RECOVERY_CANDIDATE` and 3,072 `UNINITIALIZED` frames. There were 6 initialization, 12 loss, 15 recovery-attempt and 11 recovered events. There were 1,969 visible-target frames and zero visible-without-ID frames. The negative clip emitted zero boxes, public tracks, target IDs, visible targets or target events. Each replay checked that every offline control observation was `STOP` and `control_input_valid=false`. The replays both made 702 Re-ID forwards on 1,977 crops.

### Sparse target labels

All 85 reviewed labels fell after the seed frames. Independent rescoring of the raw records reproduced the same result in both lanes. Of 62 present labels, 52 matched the annotated box at IoU ≥ 0.50, 10 had no visible output, and zero visible outputs fell below the threshold. All 21 absent labels had no visible output. The remaining two were marked uncertain. These are sparse, post-seed target geometry and visibility counts on the six dynamic clips. Full detector precision and recall, wrong-person following rate, ID-switch count and continuous identity accuracy are N/A for this label coverage.

### Offline timing and resource use

Milliseconds are P50 / P95 / P99 over all 5,836 frame records per lane. Model loading and 12 warm-up inferences were excluded from replay throughput. Wall FPS includes video decoding, processing and JSONL output. Re-ID percentiles include frames where the Hybrid gate made no call. End-to-end here measures offline capture plus processing, without network or actuator delay.

| Raw frame field | Baseline ms | Candidate ms |
| --- | ---: | ---: |
| `capture_ms` | 0.303 / 0.377 / 0.474 | 0.305 / 0.379 / 0.448 |
| `detection_ms` | 12.632 / 14.560 / 16.754 | 12.746 / 14.995 / 17.765 |
| `detector_forward_ms` | 9.690 / 11.469 / 13.349 | 9.803 / 11.818 / 14.404 |
| `tracking_ms` | 0.316 / 0.453 / 0.592 | 0.318 / 0.461 / 0.600 |
| `reid_ms` | 0.000 / 12.136 / 14.555 | 0.000 / 12.327 / 15.266 |
| `reid_forward_ms` | 0.000 / 9.953 / 11.461 | 0.000 / 10.166 / 12.071 |
| `event_ms` | 0.004 / 0.161 / 0.204 | 0.004 / 0.163 / 0.202 |
| `target_information_ms` | 0.006 / 0.040 / 0.059 | 0.006 / 0.039 / 0.060 |
| `processing_latency_ms` | 13.054 / 25.686 / 29.420 | 13.189 / 26.078 / 30.333 |
| `end_to_end_ms` | 13.360 / 26.033 / 29.806 | 13.502 / 26.433 / 30.829 |

| Measurement | Baseline | Candidate |
| --- | ---: | ---: |
| Replay wall time / FPS | 88.07 s / 66.26 | 89.44 s / 65.25 |
| Replay process CPU, 100% = one logical CPU | 279.23% | 279.94% |
| Process RSS, sampled peak at start and every eighth frame | 1,951.22 MiB | 1,951.75 MiB |
| Torch CUDA peak allocated / reserved after warm-up reset | 202.52 / 466.00 MiB | 202.52 / 466.00 MiB |
| GPU device utilization, min / P50 / P95 / max | 7% / 38% / 40% / 43% | 8% / 38% / 40% / 41% |
| GPU device VRAM, min / P50 / P95 / max | 2,793 / 3,561 / 3,565 / 3,574 MiB | 2,793 / 3,561 / 3,565 / 3,574 MiB |

Device values are 94 one-second samples per lane from container `nvidia-smi`, with loading and warm-up included. These WDDM device-wide samples include desktop, service and replay activity. A direct Windows spot sample during the candidate at 11:54:18 local time read 33% and 3,561 MiB used of 16,376 MiB. WDDM reported per-process VRAM as N/A. The replay process Torch allocator counters have the narrower scope shown in the preceding row. The candidate was 1.5% slower in wall FPS and had 1.02 ms higher end-to-end P99 in this single ordered pair. Run-order and shared-device variation remain unmeasured, limiting causal attribution.

## Evidence paths

Each runtime root above contains `preflight.json`, `snapshot_manifest.json`, `sources.sha256`, `verified-inputs.sha256`, `cpu-http-ws-offline.log`, and the `qa-cpu-*.log` CPU suite logs. GPU evidence in each root includes `gpu-replay.log`, `gpu-exit-code`, `gpu-before.txt`, `gpu-after.txt`, `gpu-device.csv` and `replay-output.sha256`. The verified input and model files passed hash checks after replay.

| Artifact | Baseline SHA-256 | Candidate SHA-256 |
| --- | --- | --- |
| `results/stabilization/complete.json` | `8744bfe3116a1a7b34a74382e482f368bef59a03db27097bb5fc9c464bc976b5` | `218c3ce40024b76ddca8094b8bed21bc35ba91d8a3f8a817de333bb0d6716c0f` |
| `results/stabilization/frames.jsonl` | `4f980544f0c00c14a05ad432c175b5ca34cabd4062d925576ab22a8453a0e44d` | `56fb6b1bd6e95436e1971a05fae9d6b76a6030a7e0dd461539dad0e7a0a2c11f` |
| `gpu-device.csv` | `d4c1aa409b4e88c36ef05bd624bb3d523e7588da0559f528b952611e169269b4` | `ca561b99fec45ebee08095fa6deb614444547873caafcb859ac6aa58e695c444` |

The independent comparator and its outputs are at the following exact paths.

- `/tmp/fms-dev/stab-d-0c7092c0-candidate-session/qa_compare.py`
- `/tmp/fms-dev/stab-d-0c7092c0-candidate-session/results/stabilization/qa-comparison.json`
- `/tmp/fms-dev/stab-d-0c7092c0-candidate-session/results/stabilization/qa-by-clip.csv`

Only this report was added to the worker worktree. The coordinator's source was used as a read-only input. No local commit was made.
