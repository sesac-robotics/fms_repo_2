# Actual single-owner raw trial and restoration

Completed the approved direct raw capture trial using existing YOLO26n NCNN, not another model or comparison. No UART, torque writes, motor output, AI/ROS restart, production edit or image/video recording. The task camera/Pi leases were released after restoration and read-only artifact collection. Coordinator independently confirmed restored PID17383 and no remaining raw/motor/robot process. No rerun was needed after the account interruption.

## Measured outcome

Persistent producer loaded NCNN once; produced, submitted and delivered **439 valid associated observations**, with zero invalid/lost during this successful trial. All 439 actual common-controller NoMotionSink outputs were zero. EOF acknowledged, final controller latest=null. Sole current-frame person selected at producer frame0, target1/generation1, normalized bbox `[0.4340715408,0.1096177419,0.6565125465,0.9932131449]`; no saved bbox reused. This proves processed-sample spatial association, not semantic human identity or motion readiness.

First-to-last valid publish span **29.390329446 seconds**, below the requested 30-second retention goal; do not round this into 30 seconds of proven association. Driver elapsed 30.73058116 seconds includes initialization/EOF handling. Producer configured capture window 30 seconds and frame cap10000; external supervisor timeout45 seconds was not reached. No broader model sweep or repeated success trial performed.

Same-Pi monotonic saved arrays were joined by producer packet sequence to actual serialized application delivery event immediately after Controller.receive/intent/NoMotionSink:

| Scope | P50 ms | P95 ms | P99 ms |
|---|---:|---:|---:|
| Owned-array receipt to actual controller/sink event | 76.436792 | 91.066525 | 93.593127 |
| Owned-array receipt to producer diagnostic stamp | 73.281766 | 87.684543 | 89.487715 |
| Driver direct receive acknowledgment | 0.289851 | 0.387848 | 0.601350 |

These are ingress/decision timings, not exposure E2E. Actual raw SensorTimestamp clock domain remains unverified; sensor accuracy/total uncertainty/exposure semantics remain unknown. W2 event bounds therefore stayed sensor-domain-unverified with null physical event/exposure latency. Same-clock receipt/consumer/application monotonic comparisons do not establish physical exposure timing. No per-frame CPU/RSS/temp arrays were added in this raw assembly, so resource values from previous MJPEG trials must not be substituted.

Actual camera configuration: 640x480 RGB888, stride1920, framesize921600, queue=false, buffer_count6, transform native hvflip (hflip=true,vflip=true,transpose=false), SMPTE170M, raw GRBG_PISP_COMP1; ScalerCrop `[16,0,2560,1920]`, actual array `[480,640,3]`. First ExposureTime27645us, FrameDuration33302us; these do not prove SensorTimestamp exposure semantics. Consumer has no software crop/resize/rectification, internal320 letterbox inverted for bbox coordinates. Hardware channel-order and calibration geometry remain unverified. Existing calibration hash7fbf93666c6683c19f678e75baeba689cecf1623a8637b3127bf553468acec48 unchanged; bearing/range null, no guessed geometry or readiness.

## First failure, smallest correction and guaranteed rollback

First takeover reverified PID5220 cmd/cwd/exe/start and original camera source hash `96b2b740b7db0a2b0b2dd314988d8c5730f3b104ccaea93cfa2f8a3ba3bce885`, stopped only that owner and confirmed process exit before opening task capture. It failed before inference on `TypeError: cannot pickle libcamera Transform object` during metadata deepcopy. No observations submitted. Original camera restored from exact secure snapshot as PID16915, same source hash and fresh frame3 headers. Failed artifacts retained at `raw-assembly-1/raw-trial-1796576253001275278`, trial log and takeover audit with matching suffix.

Changed only task-owned owned_raw_source.py metadata copy to recursively snapshot native libcamera values as type/representation/scalar attributes rather than pickle/deepcopy. No peer capture source edit or calibration modification. Saved original rollback snapshot as private before-first-restore files and captured fresh PID16915 snapshot with0600 files; environment values never printed. Retried once under existing explicit same-scope switch authorization.

Supervisor source `on_device/supervise_raw_trial.py` owns stop/run/finally restore. It reverified fresh PID/start/cmd/cwd/exe and original source hash, SIGTERM'd only approved old camera, awaited exit, ran task assembly with30-second producer/45-second outer timeout in a new process group, then ensured task group cleanup. It restarts saved exact cmd using original interpreter, cwd and securely loaded original environment detached to task logfile. Original camera source was never edited.

Successful task PID17360 exited0; old owner16915 exited before task started; restored owner **PID17383** alive, original source hash unchanged. Verified fresh restored stream headers X-Frame-ID2, X-Capture-Timestamp-Ns1796576377450915181, X-Clock-Domain unix_realtime_ns. This is restoration functionality evidence, not camera time verification. Coordinator also independently confirmed owner restored. No parallel camera owner deliberately opened. Secure rollback environment.bin/launch.json stay on Pi and were not exported to audit scratch.

## Commands and actual artifact handoff

Supervisor executed with `/usr/bin/python3 /home/pinky/pf-v2-ncnn-1207/raw-assembly-1/supervise_raw_trial.py` via authorized SSH. Task command recorded in takeover audit: existing task venv Python, staged assembly.py, explicit capture-source/local_capture.py and controller-source/controller.py, same param/bin, source pi-owned-raw-ingress epoch1, target1/gen1, sole-person, persistent `/home/pinky/pf-v2-ncnn-1207/raw-session-state.json`, frames10000, seconds30, deadline1000ms and actual calibration/hash. No model/process init per frame. Epoch0 belongs retained failed trial. App no-motion contract and capture source unchanged except W1 native metadata snapshot fix.

Successful Pi output root `/home/pinky/pf-v2-ncnn-1207/raw-assembly-1/raw-trial-1796576345302115965/`. Exact local audit root for W2/W3: `C:/Users/EXAMPLE/AppData/Roaming/orca/chat-scratch/example-session/raw-actual-trial/`. Contains five output files below, takeover-1796576345302115965.json (no environment), installed-sensor-evidence.json. No pixels recorded. Full same-frame raw metadata retained, not just sample. Controller decision event history and acknowledgment arrays are in assembly-summary.json.

| File | SHA256 |
|---|---|
| assembly-summary.json | 7276f2a3a5c2a59576b0968fbcf184dd5ebe477bf3d78d32f28bb80bdd1f5324 |
| geometry-diagnostics.jsonl | b7f3befb9c0e05ece9b7f8e04249922ec21638f454cf0c72fa593a04e02f0569 |
| producer-observations.jsonl | 38ff7853a70035365263d5444478955200e38ad268746b8e47ec6bca3df97c3a |
| raw-capture-diagnostics.jsonl | bbe1323c0b09f8fc02ec9911b2d50aef288845ff5b2408464fb85f9cd26d4422 |
| selection.json | 8b97fbee1787e7cd62b362bf357fdb965b2b027dc5d484d2aa225290d65fbc49 |

CPU read-only audit source `audit_owned_trial.py` joined439 raw/packet/controller events, asserted all zero and final cache clear, computed above quantiles without inference. Executed `/usr/bin/python -B /tmp/fms-dev/v2-raw-audit/audit_owned_trial.py /tmp/fms-dev/v2-raw-audit` in existing container. The initial attempt to run this post-trial audit was blocked by automatic approval review's account usage-limit failure (not an unsafe-action determination); after user's explicit same-model continuation it succeeded. Restoration had already completed before that interruption. `git diff --check` passed. Original measured evidence was not rewritten.

Installed evidence collected read-only after rollback: Picamera2 package0.3.21; runtime libcamera log v0.3.2+99-1230f78d. Bounded source/doc search found `/usr/include/libcamera/libcamera/control_ids.h:133` declares `Control<int64_t> SensorTimestamp`; file SHA256 `e6796a3dd559f129eec425350440c4f22d1b4304655118038a0efc036401ecc6`. Excerpt and paths saved in installed-sensor-evidence.json. No installed text found in searched directories establishing clock domain/exposure semantics; declaration alone is not evidence for either. No web guess/download/install.

Remaining: independent raw audit, actual calibration lineage/color convention, verified sensor domain/accuracy, local validated range/uncertainty and original independent safety gates. 30-second association target was not fully reached (29.3903 observed); do not run another trial without coordinated person/lease. Motors remain disabled and no motor authority requested.
