# SDK wiring review request

## CPU follow-up superseding earlier limitations

Whole-frame snapshot now collects every valid current record and emits once per
frame, including empty records. Session epoch is supplied by supervisor through
PFV2_EPOCH, emitted in each SDK snapshot and checked before logging; missing epoch
fails runner startup. Supervisor holds persisted Session flock lease through process
termination and closes it afterward. Mount a dedicated persistent task-owned
/session-state directory for that allocator; receiver epoch is fenced to this lease.
Raw SDK diagnostics still do not select a target or grant motion. OperatorLock
conversion remains separate explicit operator action; no raw ID grants lock.

Video tkhd box parsed read-only using host PowerShell byte inspection: width=640,
height=480, tkhd box size=92. No decoder/GPU invoked. Launch corrected to 640x480;
probe also enforces pre-mux source dimensions equal mux dimensions. Actual SDK
coordinate/runtime verification remains deferred to approved QA inference.
Existing consent CSV explicitly lists selected video TRUE. Video SHA256 verified as
recorded below. Original infer config SHA256:
3c8371fc3bb30238ab59dfd8f6ac891202c90cfdecea465c94e65e3f6c1dbb7f.
NvDCF config SHA256:
71d8b72e94e513093fcef68e8094ac34178d88a4f1e5f166154069bf89a86a46.
Supervisor checks video consent/hash, config hashes and engine/parser hashes before
launch. Add read-only /consent.csv mount to earlier executable plan. Input config
hashes refer to original bytes; removing ONNX fallback changes task-local config.
Repeated SDK compilation, C++ geometry/untracked fixture and eight Python tests pass.
No shared container assets changed; only task-owned /tmp source/binaries written.

GPU lease remains denied: automatic approval review rejected developer allocation
because AGENTS requires QA first. No GPU/camera command executed, no further lease
request made. Exact supervisor invocation below is prepared solely for coordinator
review and a later explicitly approved QA environment, never the existing parity
container's shared writable output. Outstanding limitations: 4096-byte whole-frame
limit drops oversized snapshots, datagram backlog drops require receiver freshness
invalidation, and original live capture provenance remains N/A. Controller receives
no observation from this diagnostic tool; motion integration remains unapproved.

Baseline fb70200f2a965238a62d039d1b4358c381df21d7. Lane-owned sdk_runner.cpp is
copied from tools/deepstream/native_tracker_runner.cpp; historical source unchanged.
Post-tracker probe verifies current-frame provenance, detector-box pointer/equality,
tracked ID, finite positive geometry/confidence, and source dimensions equal actual
mux width/height before copying scalar metadata to a capacity-one worker mailbox.
Nonblocking datagram send drops backlog instead of accumulating retries. This is a
raw SDK diagnostic seam, not a controller observation; multiple records currently
replace each other, so multi-person completeness is not claimed. This must be changed
to a selected-target or whole-frame snapshot before production observation use.

SDK nvdsmeta.h lines 330-333 explicitly identify source_frame_width/height as pre-mux
input. Runner reads mux properties and fails closed on dimensional mismatch. This
no-rescale contract still needs an offline runtime fixture; no claim of general
crop/scale correctness. Original capture time is explicitly null and media PTS
retained with offline-media-pts-only provenance, never inference-arrival capture.
Live capture-to-receive is N/A and no motion authority exists here.

CPU commands (actual): docker cp lane files into
fms-deepstream-probe:/tmp/pfv2-ds-cpu-1207b, then docker exec in that directory:

```sh
g++ -std=c++17 -pthread sdk_runner.cpp -o sdk_runner -I/opt/nvidia/deepstream/deepstream/includes -I/usr/local/cuda/include $(pkg-config --cflags --libs gstreamer-1.0) -L/opt/nvidia/deepstream/deepstream/lib -lnvdsgst_meta -lnvds_meta -lnvdsgst_helper -Wl,-rpath,/opt/nvidia/deepstream/deepstream/lib
g++ -std=c++17 -pthread test_sdk.cpp -o test_sdk
./test_sdk
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest -v test_push test_session
```

Compilation and geometry/untracked assertions passed; eight Python tests passed.
Session tests demonstrate flock concurrent-start rejection, persisted integer epoch
increment and explicit expected-epoch receiver fencing across restart. Application
must retain Session lease while producer lives and provision expected_epoch to each
receiver; those utilities are not automatically wired into raw diagnostic runner.
OperatorLock demonstrates stable operator ID 50 mapped to native ID 7, generation 3,
and retires on disappearance; tracker restart requires a new explicit operator lock.
Transport rejects frame regressions, string targets and zero-area boxes. Receiver
arrival timeout is not sensor capture freshness; trusted same-domain capture bounds
remain controller responsibility. See deepstream.md for clock interval plan.

Selected consented input: dynamic/forward_backward/1_forward_backward_20261124_152311_334986.mp4,
approved TRUE in existing consent CSV, SHA256
1dd14201e4224c7e6ec94ab0d9b591d790d7d579c6cee96547e7aa2183f64c08.
Engine/parser/NvDCF hashes are recorded in deepstream.md and verified read-only.
ffprobe is unavailable; fixture dimensions remain unverified, and mismatches will
suppress SDK records. The 1920x1080 mux launch is a diagnostic test setting only.

Prepared command INSIDE a separately approved task container with /task-source
containing compiled runner, offline_probe.py, selected config_infer_pico.txt and
native_nvdcf_onnx.yml; mount source and /assets read-only, selected video parent at
/video read-only, fresh task-only output at /task-output:

```sh
timeout --signal=KILL 30s /usr/bin/python3 /task-source/offline_probe.py
```

The supervisor names the explicit selected video, verifies engine/parser hashes,
removes ONNX fallback, invokes the actual SDK runner, receives pushed records and
writes task-only SDK/receive JSONL. Runner caps at 300 frames and 29 seconds; external
deadline is 30 seconds. No engine rebuild/fallback is authorized. Do not execute this
command without GPU lease and coordinator code review. Container creation/staging
is pending approval; existing parity /output is writable and must never be reused
for benchmark output. No GPU/camera used. Compiled seam is ready for review;
multi-person mailbox semantics, session lifecycle hookup and real coordinate fixture
remain explicitly deferred integration issues, not passed acceptance criteria.
