W2 live inference integration status (2026-12-07)
Baseline: fb70200f2a965238a62d039d1b4358c381df21d7. Existing untracked lane outputs preserved.
Added live_supervisor.py: single MJPEG GET, FrameSlot, bounded socket writes, appsrc SDK subprocess, persistent v1 return, explicit operator lock arguments, <=30 second observation window, task-only output and cleanup.
Changed sdk_runner.cpp: consume PTS provenance at post-tracker, stop on missing mapping, expose source input sequence, camera frame ID, reported capture ns and host receive ns; live selected records no longer claim offline capture provenance.
CPU evidence: compiled final SDK runner in fms-deepstream-probe:/tmp/pfv2-w2-cpu-1207d with gstreamer-app-1.0 and existing SDK libraries; exit 0. Existing test_appsrc.cpp compiled and ran successfully with synthetic four-byte payload and exact PTS/camera/capture/receipt assertions. Python py_compile live_supervisor.py exit 0.
Limitations: synthetic Python JPEG-to-appsrc end-to-end test is NOT completed; supervisor is not validated runnable live. No actual inference, camera, Pi, serial or GPU access occurred. No timing or person results available. Unknown sensor E2E remains N/A.
Coordinator stopped before answering endpoint/guard/config question. Decision: do not guess Pi SSH identity, return route or process guard, and do not spend authorized live trial without required CPU validation.
Remaining: synthetic supervisor integration test, deadline/cleanup verification, exact config and endpoint discovery, process guard, then one authorized live trial and measured return evidence. No live resources acquired.
Follow-up dispatch task_c7acdfdfd2ad:
CPU synthetic Python FrameSlot -> socketpair -> compiled C++ appsrc PASS: mapped 42 897 (897-byte GStreamer-generated JPEG). Camera ID123, capture456 and receive789 asserted; no inference used. PIL unavailable; used existing gst-launch videotestsrc/jpegenc, no installation.
Pi SSH guard succeeded: only guard shell matched process names; ports19641/19642 absent and fuser emitted no serial owners. Staged only observation_receive.py and push.py in /home/pinky/pf-v2-ds-1207; receiver was not started.
Exact live blocker: fms-deepstream-probe HostConfig.NetworkMode is none, /proc/net/route contains only header, host.docker.internal DNS fails Temporary failure in name resolution. No route exists from this container to Windows15112 camera forward or a Windows19642 return tunnel. Windows15112 listener exists on127.0.0.1 only. No network mutation, tunnel or live camera HTTP request performed.
Actual live frames/inference/v1 Pi returns: 0/0/0. Latencies and sensor E2E N/A. All live leases released unused; no task receiver or tunnel remains. Need an approved network-enabled task container or task-owned stdio bridge before actual live trial. Existing container network left unchanged.
Network-enabled dispatch task_46c7934e063b:
Created fms-w2-live-1207e using cached exact pinned digest, default bridge, --gpus all matching probe, no published ports or privileged networking. Copied selected source/configs/three assets only. Existing containers unchanged.
New container final C++ build and CPU JPEG test passed: mapped42,897 bytes. host.docker.internal resolved192.0.2.11; Windows15112 and own19642 loopback tunnel reachable. First supervisor connection raced SSH startup and failed before camera GET.
Actual live command: docker exec -w /task fms-w2-live-1207e timeout27s /usr/bin/python3 live_supervisor.py --camera-url http://host.docker.internal:15112/video_feed --camera-origin host.docker.internal:15112 --return-host host.docker.internal --return-port19642 --runner /task/sdk_runner --infer-config /tmp/pfv2-gpu-1207c/run5/infer.txt --tracker-config /tmp/pfv2-gpu-1207c/run5/tracker.yml --output /task/live-f --target-id50 --track-id0 --lock-generation1 --seconds20 (spaces required between flag and value).
Actual failure: returning() one-second socket wait timed out during startup. Logs prove Pico engine deserialized and NvDCF ReID engine loaded/initialized; no inference output was observed. Native/sdk traces each0 lines; Pi receiver connected=true, final_invalidated=true, motion_authority=false, return.jsonl absent. Actual v1 returns0; latency and sensor E2E N/A.
Cleanup: camera_errors=[], camera_thread_stopped=true, runner_exit=-15 due own cleanup; receiver19641 absent, own SSH tunnel stopped, own container stopped. Output preserved .agent-runs/w2-live-net/live-f. No serial/motor actions or production edits.
Fixed returning timeout to poll runner liveness until enclosing bounded deadline; final fix NOT live-retested and end-to-end success remains unproven.
Hashes: Pico eaf58e142c75858be1cc2076572c2d8600433f13a787ea1731eea6fe74d24b7b; ReID af09af7e371ad4d88d485d1e579c1a48ac8a7838e08d166f75ef0bc67d1ec44c; parser64a21bd58454445f14cd1dd1b8384edc5d1806a2f5c40b77204f36bff4187390; infer f458800df728a3da2e9210e738260522baa0c90f58f7d7352dd9b0c4f6f04cb7; tracker2555229de0233e28033d8acdba736f6ad9087b697fa423c878d6d81c900a97cb.
Followup task_0b9e269dcc9a (two corrected live attempts, no further retries):
Added CPU-tested Phase class:20sec engine readiness bound separate from <=30sec measurement. SDK ready file emitted after state setup; no observations emitted during startup. Outer timeout55sec, measurement15sec, receiver freshness0.5sec unchanged.
Attempt g startup1.036061sec;21? actual fed20 SDK0; measurement/cleanup0.779417sec; BrokenPipe after bounded16-entry provenance map could evict early in-flight startup frame. Increased bounded map to256 and added missing-PTS stderr evidence; CPU synthetic897-byte JPEG check passed again.
Attempt h startup0.897300sec; fed21 SDK11 (11 decoded-ingress timestamps and11 post-tracker snapshots), measurement/cleanup0.770308sec. Host MJPEG-receipt-to-SDK-publish min3.624147ms mean193.199688ms max475.883141ms over11 startup frames; no steady-state or Pi-return latency claim. All11 record lists empty; selected target acquisition unproven.
Attempt h Pi accepted0 observations: initial receiver consume deadline0.5sec started before engine readiness, resulting in ConnectionResetError at sender drain. Pi summary connected=true final_invalidated=true motion_authority=false and return.jsonl absent. Native output0 lines because subprocess was terminated before buffered log flush, SDK JSONL has11 lines.
Final source fix: open persistent return connection only after first validated SDK frame; running0.5sec freshness unchanged. Python syntax check passed; fix not live-retested due max2 attempts. No phantom valid observations during startup. End-to-end Pi return still fails validation and is NOT complete.
Live source camera IDs and source-reported unix timestamps preserved in SDK snapshots; exposure validity not independently verified so sensor E2E N/A. No clock synchronization uncertainty estimate or Pi timing available.
Final cleanup verified camera_errors=[] camera_thread_stopped=true; own container stopped; own SSH tunnel stopped; Pi19641 absent and no observation_receive motor_node robot_node process. Exclusive leases released. Both outputs retained in .agent-runs/w2-live-net/live-g and live-h.
Final lifecycle dispatch task_62a4d78aefa4:
CPU actual live_supervisor.run plus actual Receiver.consume tests PASS: first fake SDK frame delayed>0.7sec and connection opens only then; first delivery<0.5sec; unchanged active expiry invalidates; no-frame case connects0 and exits within bounded1.7sec measurement; late receiver disconnect invalidates; camera threads stop. Test file test_live_lifecycle.py uses fake task-owned SDK and camera only.
One authorized actual trial live-i: startup0.870054sec; readiness-to-firstSDK0.617474sec; firstSDK-to-returnConnected4.235968ms; ready-to-cleanup9.158377sec; measurement including cleanup9.272580sec. Source/header mapping preserved.
Counts: fed311 JPEGs, SDK300, decoded-ingress timestamps300, Pi accepted297 v1 observations; all297 status lost and all300 SDK current-record lists empty. No target/person acquisition or bbox accuracy claim. No phantom valid observations.
Termination: existing runner300-frame cap quit its main loop; feeder then BrokenPipeError, supervisor terminated runner during cleanup (exit-15). This is actual incomplete graceful-stop behavior, not a full15sec measurement pass. Native buffered log584 lines versus expected601 demonstrates truncated tail; SDK trace300 lines preserved.
Host MJPEG-receipt to SDK publish,300 samples: min3.770540ms mean13.902899ms P50 5.720980ms P95 12.115791ms P99 400.786950ms max488.689526ms. Includes startup frames; no Pi-return latency claim from this same-clock metric.
Pi timestamps are receiver monotonic and host ingress timestamps are container monotonic. Post-run uptime bracket: host232795.08sec, Pi10414.65sec, host232795.63sec; bracket width550ms plus10ms display quantization and unvalidated drift. No contemporaneous clock calibration, so ingestion-to-Pi timing/synchronization uncertainty is not established and sensor exposure E2E N/A.
Pi summary connected=true final_invalidated=true motion_authority=false. Own camera thread stopped with no camera errors; receiver19641 absent, tunnel19642 absent, own container stopped; no motor_node/robot_node/observation_receive remained. All leases released.
Evidence: .agent-runs/w2-live-net/live-i/{sdk.jsonl,native.jsonl,runner.stderr,summary.json,native.jsonl.ready}, .agent-runs/w2-live-net/pi-i-return.jsonl. Existing selected engine/config hashes unchanged from preceding report.


Algorithm : SHA256
Hash      : BA63ECEBF7BEB235557B2CB63305E65CE9F94DA8C1CCCA6EDD7E5070B70E913D
Path      : C:/Users/EXAMPLE\Desktop\Porygon\orca_workspace\fms_repo_2\v2-w2\Servers\AI\experiments\person_following_v2\dee
            pstream\live_supervisor.py

Algorithm : SHA256
Hash      : E6F8CC6C50DAD9BF3D39CD0D8C2F702D656383439151A310CB09D860454EDFFC
Path      : C:/Users/EXAMPLE\Desktop\Porygon\orca_workspace\fms_repo_2\v2-w2\Servers\AI\experiments\person_following_v2\dee
            pstream\sdk_runner.cpp

Algorithm : SHA256
Hash      : FED78AFA82CCD45C6EDF9184E32985521689EDBDF8CA4960D0E9323C74A1266D
Path      : C:/Users/EXAMPLE\Desktop\Porygon\orca_workspace\fms_repo_2\v2-w2\Servers\AI\experiments\person_following_v2\dee
            pstream\test_live_lifecycle.py
