# DeepStream offline preparation

## CPU continuation, 2026-12-07

Docker resolves with escalated Get-Command docker in the actual host environment.
The earlier sandbox-only executable discovery was not an environment blocker.
Staged only push.py, native_callback.py and test_push.py with docker cp into
fms-deepstream-probe:/tmp/pfv2-ds-cpu-1207b. Ran:
`docker exec -e PYTHONDONTWRITEBYTECODE=1 -w /tmp/pfv2-ds-cpu-1207b fms-deepstream-probe /usr/bin/python3 -m unittest -v test_push`.
Six tests passed; final rerun with -q also passed. HEAD remains the baseline below.
No strawberry source check was applicable: the lane uses only stdlib in the isolated
DeepStream container, with no strawberry source/config imports or modifications.

Validation now rejects unknown fields, invalid identity/integer/version/status,
nonfinite/range-invalid optional values, confidence and boxes. Queue snapshots are
serialized immutable bytes; receiver deep-copies incoming nested values. Tests cover
mutation after offer/receive. Receive deadline expires after 0.5s without an accepted
observation; duplicates cannot refresh it. Bounded StreamReader limit must be MAX_LINE
when constructing network readers. Tests cover EOF, silence, malformed/oversize lines,
10000 offers and blocked drain timeout. Receiver state remains observation-only.

NativeCallback converts copied post-NvDCF scalar records to normalized v1 observations;
explicit selected target/lock generation are required and unmatched/predicted-only
records produce lost. No range, bearing or independent safety evidence is fabricated.
CPU fixtures pass. This seam is ready for code review but actual SDK pad-probe wiring
is still pending: historical native_tracker_runner emits no bbox/confidence and is
unchanged. Do not claim end-to-end native integration or inference parity.

Read-only Get-FileHash verified host ds-engineer/.agent-runs/deepstream-export assets:
pico480-fp32.engine = eaf58e142c75858be1cc2076572c2d8600433f13a787ea1731eea6fe74d24b7b;
libnvdsparse_pico.so = 64a21bd58454445f14cd1dd1b8384edc5d1806a2f5c40b77204f36bff4187390.
Probe /tmp/fms-nvdcf-onnx.yml sha256 =
71d8b72e94e513093fcef68e8094ac34178d88a4f1e5f166154069bf89a86a46.
Future isolated task container should mount only those explicit inputs read-only
and task source read-only, with a fresh separate output directory. No artifact was
copied or loaded for these CPU checks.

Clock plan: exchange sender t1, receiver t2/t3, sender t4 over the persistent link.
Assuming monotonic stable rates during exchange and nonnegative transit, offset is
bounded by [t3-t4, t2-t1]; report interval, midpoint and half-width plus drift and
timestamp precision allowances. Repeat bounded exchanges and reject inconsistent
intervals. Without validated clock mapping, one-way capture-to-receive latency remains
null and controller remains no-motion; RTT alone cannot identify one-way latency.
No GPU/camera lease used. CPU checks passed; request a serialized GPU lease for
bounded offline inference only after coordinator review of the pending SDK wiring.

Baseline verified by `git rev-parse HEAD`: fb70200f2a965238a62d039d1b4358c381df21d7.

Added lane-local asyncio persistent JSONL writer and receiver. Producer offers replace
the single pending observation; blocked drain times out after one second. Receiver
rejects duplicate sequence and older epochs, timestamps receipt and invalidates on
EOF, cancellation or parsing failure. Epoch ordering requires persistent increasing
producer integers. Clock IDs must identify the exact monotonic domain, not merely
the clock implementation. Cross-clock latency and synchronization uncertainty are
unknown (null); range is passed through and must remain null when unknown.

Inspected existing tools/deepstream/persistent_observation_video.py and
build_persistent_observe.sh. Existing Pico parser and NvDCF assets remain untouched.
This is transport preparation, not a completed metadata callback integration or
inference parity claim. No GPU, camera, robot, production server or service used.

Commands attempted: `docker exec strawberry-ai /usr/bin/python --version`
failed because docker is not on PATH; `Get-Command python -ErrorAction SilentlyContinue`
found no interpreter; standard Docker executable path did not exist. Thus no
runtime helper, runtime tests, config snapshot hashes or benchmark were run.

Pending offline tests: inject sequences 1, 1, 0, 2; newer epoch then retired epoch;
offer 10000 items before consuming and assert queue size 1 and sequence 9999;
consume valid line then EOF and assert latest is null; malformed JSON invalidation;
slow receiver drain timeout and cancellation; unrelated clocks yield null latency.
Transport allows one pending and one in-flight record; TCP kernel buffering still
requires measurement. There is no receiver freshness timeout yet.

Lease request: coordinator must supply approved isolated container/interpreter and
grant serialized GPU and camera access before live integration. Proposed bounded
benchmark is 30 seconds or 300 frames, whichever first, with explicit approved
input and task-specific output; record capture, publish, receive timestamps,
clock-domain proof/uncertainty, replacements and p50/p95/max latency. Then induce
receiver backpressure and disconnect and verify invalidation and no growing queue.
Keep engine, parser, NvDCF config hashes and selected runtime snapshot provenance.
No live command is approved or runnable yet; callback integration and offline
tests must precede that lease's use.
