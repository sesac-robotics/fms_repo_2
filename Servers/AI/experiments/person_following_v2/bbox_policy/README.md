# Relative bbox policy contract (source only, no actuation)

One implementation: `policy.BboxPolicy`. Import and instantiate once in W3 local
application. `lock(source,epoch,target_id,lock_generation)` is an explicit operator
action at acceptable spacing, not automatic target acquisition. Same-session
generation must increase. Lock/identity change, loss, stale or duplicate frames
requires a new explicit generation. No baseline is automatically relearned.

`step(v1,now_ns=...,received_ns=...,quality=...)` takes Target Observation v1
normalized xyxy, exact locked identity and increasing sequence/frame_sequence.
now/received must be same local MONOTONIC ns; stamp received once at actual local
ingress, never refresh an old packet. Capture time is not silently mapped. A
300ms age/gap is rejected. range_m/bearing_rad remain untouched/null: bbox does
not establish distance, physical bearing or SafetyEvidence.

Size metric is normalized box HEIGHT only; aspect w/h is a rejection check.
Initial baseline needs >=5 clean consecutive observations spanning>=200ms with
height/aspect max/min<=1.05, bounded32samples; baseline fixation itself is STOP.
Subsequent baseline fixed forever for that lock. Normalized center error=l+r-1,
negative image left,positive image right, NOT robot yaw sign or radians. W3 must
explicitly map image convention to its reviewed steering request, never label it
physical bearing. Relative size ratio=height/baseline_height,dimensionless.

Three stable smaller observations (ratio<.90,height spread<=5%) request a bounded
forward_fraction=.2 of W3 reviewed limit, not m/s. Near-reference/larger boxes
return zero; no reverse request exists. No motor/ROS/network imports or sends.
W3 remains sole independent lidar/safety/motor/watchdog authority. Existing1.0m
stop/1.1m resume,300ms timeout,.20m corridor,6deg gap and rotation/loss gates are
not edited, replaced or relaxed by these policy-specific diagnostic heuristics.

Edges within2% are rejected. Consecutive height or aspect jumps>10%,aspect change
>10% from baseline reject; input quality flags fully_visible,pose_stable,
size_certain must ALL explicitly be True, missing/false yields STOP. A bbox alone
cannot detect occlusion or pose uncertainty: producer must provide trustworthy
local flags, otherwise no forward request. No default True adapter is allowed.
These heuristic values are unvalidated policy parameters, NOT physical safety
thresholds or permission for movement. Output always motion_authority=false.

Tests: `python -B -m unittest -v test_policy`. Five deterministic test cases cover
baseline fixation and signed errors, stable smaller/reference/larger, ambiguity,
loss/new generation, identity mismatch, expiry and no relearning. Execution was
attempted but blocked: Docker Desktop Linux engine pipe absent and only Windows
Store python alias found; no daemon restart/install/device/model runs performed.
Source is not runtime-validated; W3 must run these tests in its existing CPU Python
before integration and retain STOP if producer quality diagnostics unavailable.
