# W1 actual raw artifact audit

Audited the seven coordinator-supplied raw-actual-trial files read-only. SHA256
manifest is `w1_raw_audit_hashes.json`. No device/model experiments performed.

439 raw metadata rows,439 producer observations,439 geometry diagnostics.
All observations status valid for ingress selection only, target1 generation1;
frame_sequence matches raw frame and capture_time_ns matches local raw ingress
on all439 rows. Model events report one load and439 processed frames. First-to-last
publish span29.390329446sec, NOT a >=30sec sustained-valid pass. Total assembly
elapsed30.73058116sec includes other lifecycle time and does not change that span.
All439 control outputs are [0,0], ready/safety authority is not established.
EOF acknowledged, latest cleared, rejected0, active_workers0; final invalidation
reason transport_eof. Selection file identifies frame0 bbox/target1/generation1.

Takeover manifest: original PID16915 exited, task return0 and group released;
restored PID17383 alive. Before/after deployed source hash remains
96b2b740b7db0a2b0b2dd314988d8c5730f3b104ccaea93cfa2f8a3ba3bce885.
This is artifact evidence plus coordinator process confirmation, not a new device
check by this worker.

## Timestamp scope

All439 timing statuses are sensor-domain-unverified and physical exposure latency
is null. Installed evidence identifies Picamera2 version0.3.21 and a declaration
`extern const Control<int64_t> SensorTimestamp` in installed control_ids.h hash
e6796a3dd559f129eec425350440c4f22d1b4304655118038a0efc036401ecc6.
It gives no domain, event-reference or accuracy documentation; libcamera version
is null. Therefore NO measured trusted sensor-event-to-decision interval or total
uncertainty can be established. Do not enable domain_verified from this evidence.
ExposureTime27645us in the first row is not timestamp exposure semantics.
Largest retained capture sandwich width1,094,866ns is only sampled clock-read
width, not sensor uncertainty, and no decision-time sandwich is retained.

Actual same-local-monotonic raw-ingress to producer diagnostic decision marker:
min61.689015ms, mean74.367890328ms, max105.332120ms (439 rows). The marker occurs
after observation publish in the examined row; it is not demonstrated as the
controller's decision boundary. Ingress omits sensor capture/request delay.
Direct receive ACK duration min.252999ms mean.307153100ms max.991182ms is a
separate local transport round trip, not camera E2E. Delivery event timestamp can
be joined by observation sequence for raw-ingress-to-direct-consumer receipt;
neither metric supplies physical exposure latency or clock accuracy uncertainty.

## Actual geometry and range gate

All439 rows retain the same geometry:480x640x3 raw array, RGB888 camera request,
hflip/vflip1, ScalerCrop[16,0,2560,1920], no software crop/resize/rectification.
Consumer convention is HWC-BGR-uint8 with hardware channel-order verification
false; detector letterboxes internally to320x320 then inverts boxes to raw array.
Raw sensor output config640x480,6buffers,queuefalse,FrameDurationLimits33333us;
request FrameDuration33302us and actual exposure metadata preserved. Never equate
sensor native crop coordinates with resized640x480 array coordinates.

Every geometry diagnostic correctly withholds bearing/range with reason
crop_flip_rectification_provenance_unverified; calibration hash matches W3 supplied
7fbf93666c6683c19f678e75baeba689cecf1623a8637b3127bf553468acec48.
Hash equality does not prove physical calibration for this crop/flip/raw geometry.
W3 runtime TF gives camera_from_scan[-.052,0,.0596]yawpi, but explicitly does not
validate the physical extrinsic. W3 scan evidence was collected earlier and is
not a timestamp-matched scan for these W1 images; no replay range can be inferred.

Smallest next action: verify the EXISTING calibration's original image/crop/flip/
rectification convention against this exact actual geometry and physical camera
identity. Retain its intrinsic/distortion values; if inconsistent, measure only
the missing geometry/calibration fact rather than guessing flips/principal point
or ground plane. Verify TF physical mount direction against matched image/lidar
overlay at known references under coordinator lease. Then connect current local
timestamp-matched scan/TF to ExistingFusionRoute using the same raw bbox coordinate
mapping and existing association gates. Candidate static extrinsic remains off.
Until that passes, range and base bearing remain unknown. No person-height or
ground-plane estimate, threshold relaxation or new model comparison is needed.

For trusted local sensor timing, obtain installed libcamera control documentation
or driver source tied to actual sensor/version establishing domain/event reference
and accuracy; retain boot/session and decision clock sandwich on the same frame.
These are precise missing evidence, not a reason to relabel ingress as capture.

Actual sequence-joined ingress-to-direct-consumer delivery event:439 samples,
min64.360672ms mean77.419131223ms max110.547895ms. This is local receipt scope,
not sensor-event/exposure or controller-decision latency; no accuracy bound claimed.
