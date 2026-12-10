# Actual bounded DeepStream V2 observation run

Baseline HEAD fb70200f2a965238a62d039d1b4358c381df21d7. User explicitly granted
this worker an exception to QA-first and exclusive GPU lease. No camera/Pi/robot,
serial, motor, production service, strawberry changes, installs or engine builds.
GPU lease released on completion; docker top probe shows only `sleep infinity`.

Before execution, `docker ps` and `docker top <each running container> -eo pid,args`
were checked for sdk_runner/native_tracker_runner/gst-launch/benchmark/run_persistent;
no competing benchmark matched. Operational processes were left untouched. Ambient
nvidia-smi: 25% GPU, 3693/16376 MiB initially; 26%,3684 MiB after run4; 35%,3693 MiB
after run5. These are shared-desktop measurements, not an idle-GPU benchmark.

Explicit source/assets were copied into existing isolated fms-deepstream-probe at
/tmp/pfv2-gpu-1207c/{task-source,assets,video}; selected input only, no dataset copies.
Task-owned output directories are task-output (failed first run), run2, run3, run4,
run5. Historical host assets remained read-only. Task asset/video permissions were
made nonwritable; runtime config references existing engines and omits ONNX paths,
so rebuild fallback has no input. No historical or shared output was reused.

Existing tracker engine located after first-run log review:
../ds-research/.task-staging/native-next-slot/tao-reid-fp32.engine, SHA256
af09af7e371ad4d88d485d1e579c1a48ac8a7838e08d166f75ef0bc67d1ec44c.
Engine/parser/video/original-config hashes and consent provenance are in
deepstream.md and deepstream_sdk.md. Supervisor validates those hashes and consent
before launch. Runtime tracker config changes only paths to existing engine and
removes ONNX rebuild source; thresholds remain unchanged.

Actual command sequence, with task sources and selected configs staged via docker cp:

```powershell
docker exec -w /tmp/pfv2-gpu-1207c/task-source fms-deepstream-probe sh -c 'g++ -std=c++17 -pthread sdk_runner.cpp -o sdk_runner -I/opt/nvidia/deepstream/deepstream/includes -I/usr/local/cuda/include $(pkg-config --cflags --libs gstreamer-1.0) -L/opt/nvidia/deepstream/deepstream/lib -lnvdsgst_meta -lnvds_meta -lnvdsgst_helper -Wl,-rpath,/opt/nvidia/deepstream/deepstream/lib'
docker exec -e PYTHONDONTWRITEBYTECODE=1 -e PFV2_ROOT=/tmp/pfv2-gpu-1207c -e PFV2_OUTPUT=run5 -e PFV2_SELECTED_TRACK=0 fms-deepstream-probe timeout --signal=KILL 30s /usr/bin/python3 /tmp/pfv2-gpu-1207c/task-source/offline_probe.py
docker exec -e PYTHONDONTWRITEBYTECODE=1 fms-deepstream-probe /usr/bin/python3 /tmp/pfv2-gpu-1207c/task-source/summarize_run.py /tmp/pfv2-gpu-1207c/run5
docker exec -e PYTHONDONTWRITEBYTECODE=1 fms-deepstream-probe /usr/bin/python3 /tmp/pfv2-gpu-1207c/task-source/replay_faults.py /tmp/pfv2-gpu-1207c/run5
```

For another approved run, choose a fresh output directory with mkdir first; run5
already exists and overwrite is rejected. Paths and bounds are implemented in
offline_probe.py. Each run has external 30-second deadline, runner timer 29 seconds
and frame cap 300. Final run exit 0, frames=300, failed=false, timeout=false,
eos=false (intentional frame cap). Pipeline interval 2.025979336 seconds, measured
throughput 148.0765 completed frames/s; this interval excludes engine initialization
and is not whole-process startup throughput or input video real-time FPS.

| Scope (ms, all 300 frames, no warmup exclusion) | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|
| NvDCF residence | 6.348 | 13.524 | 94.234 | 428.189 |
| nvinfer sink ingress to post-NvDCF publish | 11.138 | 20.983 | 566.401 | 598.997 |
| SDK publish to SDK receiver | 0.101 | 0.158 | 0.341 | 3.391 |
| nvinfer sink ingress to SDK receiver | 11.333 | 21.088 | 566.501 | 599.230 |
| decoded video output to SDK receiver | 11.456 | 21.205 | 600.593 | 611.552 |
| Python v1 publish to v1 receiver | 0.124 | 0.185 | 0.482 | 0.932 |

Decode timing is a real uridecodebin video-pad buffer probe matched by PTS to
post-tracker frame, matched 300/300 frames. It measures decoded output ingress,
not sensor exposure or decode start. C++ explicitly calls CLOCK_MONOTONIC; Python
uses Linux time.monotonic_ns within the same container/host domain. These are
diagnostic processing timestamps only. Original sensor capture E2E is N/A.
Startup tails remain included; do not infer cross-pipeline speedup or tracking
accuracy from these values. Labels/identity ground truth were not evaluated.

Actual chain: SDK post-NvDCF whole-frame snapshot -> nonblocking latest mailbox ->
UNIX datagram -> explicit offline selected-lock fixture -> NativeCallback -> capacity
one immutable v1 mailbox -> persistent UNIX stream -> Receiver with expected epoch,
order checks, bounded input and idle expiration. Recorded NvDCF ID 0 maps explicitly
to fixture target 50, generation 1. This is a reproducible benchmark lock, not semantic
identity ground truth or an operator-authorized robot target. First matching current
record activates it; disappearance retires it, with no automatic relock. 300 SDK
frames and 300 v1 records received; 268 valid, 32 lost; zero v1 mailbox replacements
in normal run. Unknown distance/bearing remain null and readiness is never conveyed.

Sensor capture is unavailable: v1 uses capture_time_ns=0 as unavailable sentinel with
capture_clock_id=unknown-original-sensor-capture; no mapping is provided and this
must not be treated as a genuine epoch-zero capture. Binding to a verified live
capture domain must reject it. Raw SDK original_capture_time_ns is null. Controller
motion stays unavailable; no safety evidence is fabricated.

CPU actual-output burst replay offered all 300 records before consuming: capacity=1,
299 replacements, only latest sequence 299 delivered. Idle expiration at configured
50 ms cleared receiver state (40.117 ms remaining wait after initial 10 ms observation).
Duplicate and retired epoch packets rejected. Normal actual run deliberately closes
stream and records disconnect_invalidated=true. Eight transport/session/lock tests
passed, including malformed/oversize payload, finite schema checks, mutation,
backpressure timeout and restart/concurrent-start fencing. SDK C++ geometry/untracked
fixtures also passed earlier. Datagram/socket kernel buffers are separate from the
capacity-one application mailbox; arbitrary slow-consumer transport latency is not
bounded by mailbox capacity alone. Oversized SDK frame snapshots (>4096 bytes) drop.

Session epoch is persisted with flock, atomic replace/fsync and a held lease for
the producer lifetime. Application receiver is provisioned exact expected epoch.
Final run epoch=5. Producer restart cannot reuse the prior epoch. Task-owned runtime
session state is /tmp/pfv2-gpu-1207c/session-state; preserve it across same-source
restarts. Unknown original clock remains untrusted regardless of string equality.

Artifact export (ignored, never commit):
C:/Users/EXAMPLE/Desktop/Porygon/orca_workspace/fms_repo_2/v2-w2/.agent-runs/pfv2-deepstream-1207c/run5/

- sdk.jsonl: detector_input/native_output/summary diagnostic accounting.
- receive.jsonl: {receive_monotonic_ns,sdk:{sdk_frame with current records and diagnostic timestamps}}.
- v1_receive.jsonl: exact common-harness rows {message:<bare v1>,received_ns,now_ns}.
- metrics.json, bridge_summary.json, fault_summary.json: measured results and invalidation evidence.
- infer.txt, tracker.yml: exact task-local selected configs, no safety threshold edits.

Final artifact SHA256:
v1_receive.jsonl = 5801f0c36b88ca5658ef999b270b757e6d9fb72876af10c05241e87aacba841f;
receive.jsonl = ac0bfb452601d1fdffb6931053672aef1fc3254c31f0aa57fc5f7d884dd2c388;
infer.txt = f458800df728a3da2e9210e738260522baa0c90f58f7d7352dd9b0c4f6f04cb7;
tracker.yml = 2555229de0233e28033d8acdbA736f6ad9087b697fa423c878d6d81c900a97cb
(hex is case-insensitive). Post-run staged engine/parser hashes were rechecked and
unchanged. Tracker engine copy was made nonwritable in final cleanup; it had been
staged after initial permission hardening, while historical host input was untouched.

W3 can replay v1_receive.jsonl with harness.py; choose an explicit no-motion trust
configuration that does not map unknown-original-sensor-capture. Source is
deepstream-offline, epoch=5, target_id=50, lock_generation=1. A real mapping is absent;
mapping provenance must never be fabricated to accept these capture times.

Run history retained: task-output failed before frames due missing tracker engine;
run2 processed 300 diagnostic frames (old return code incorrectly required EOS);
run3 processed 300 but receiver started before model initialization and timed out,
so v1 artifact empty and external deadline ended supervisor. Code fixed by starting
receiver at first SDK arrival and bounding close. Run4 then passed 300->300 v1 at
141.497 FPS; final run5 added actual decode probe and passed 300->300. Every followup
reviewed prior logs and reused existing engines; no engine build or fallback occurred.
