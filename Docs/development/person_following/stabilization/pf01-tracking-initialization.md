# PF-01 tracking initialization

Independent worktree `TA-PP/stab-tracking` at `5d6709e00957f82a202fabc7991e39141be48806`.

## Reproduction and fix

On CPU with the installed Deep OC-SORT implementation, a synthetic detection at confidence 0.60 matched the stored seed at IoU 1.0. It fell below the existing 0.70 new-track threshold and received no current private association. At frame 0, baseline `Following.process` emitted `TRACKING`, `target_visible=True`, `track_id=None` and `event=initialized`. The next frame contained a different box with private ID 1, and baseline reported `LOST`. After the fix, all four frames in that trace returned `UNINITIALIZED`, with no visible target, candidate or last-seen position. The initial IoU match returned `seed_status=matched_without_association`.

A direct `Target` probe gave the later track an identical synthetic vector. Baseline progressed from `TRACKING` with a null ID to `LOST`, `RECOVERY_CANDIDATE` and finally `TRACKING` with ID 7. The fixed target stayed `UNINITIALIZED` in each frame. A separate valid stored seed at confidence 0.95 initialized with ID 1 in both runs. Its later distinct-vector track (ID 2) left the target `LOST` in both runs. [Shared Target](../../../../Servers/AI/experiments/reid/target_tracking/pipeline.py) · [Following](../../../../Servers/AI/person_following/pipeline.py)

- `Target` initializes at the requested frame only, from the chosen detection's current private ID. ID 0 and an association that has yet to appear in the public track list both qualify. An unassociated seed is discarded before creating an anchor. An uninitialized target cannot enter retention or recovery after a rejected or skipped seed.
- `Following` proposes the stored IoU match before tracker association so the hybrid appearance gate still sees the `initialization` trigger. The existing `seed_status` field reports the outcome after the target decision. The existing IoU and margin checks still give `unmatched_or_ambiguous`. The stored attempt is one-shot within a pipeline instance. Explicit manual selection can follow a failed attempt.
- Manual selection checks the current private association before encoding or reserving the lock. The latest-preview, live-candidate and reset checks still apply. A successful selection still supplies a box to the session, which stores the same frame-and-box representation used by reviewed CSV seeds. The API and result field shapes remain the same. [Appearance gate](../../../../Servers/AI/person_following/reid_policy.py) · [Session](../../../../Servers/AI/person_following/session.py) · [API](../../../../Servers/AI/person_following/api.py)

## CPU verification

The container mounted the worktree at `/workspace/orca_workspace/fms_repo_2/stab-tracking`. The baseline `Target` source on that mount and on the original container disk both had SHA-256 `dc34db3438bfa4d9dd73802be105a751eda7b8a45343a37e87e17bdeecae11b1`. Baseline source was prepared before either pipeline edit. A second preparation copied the edited source.

The Docker CLI ran `docker exec -i strawberry-ai /usr/bin/python -B -` with the environment below via `-e`. A short stdin script ran the repository helper with `runpy.run_path(..., run_name="__main__")` and these arguments. [Runtime helper](../../../../tools/dev/prepare_runtime.py)

```text
PYTHONDONTWRITEBYTECODE=1
PYTHONPATH=/tmp/mate1-phase9-api-deps:/root/fms_repo_2/Servers/AI/results/person_following/phase6/runtime
CUDA_VISIBLE_DEVICES=-1
HF_HUB_OFFLINE=1
YOLO_OFFLINE=true
YOLO_AUTOINSTALL=false

tools/dev/prepare_runtime.py --source /workspace/orca_workspace/fms_repo_2/stab-tracking --run /tmp/fms-dev/pf01-52c32d0e-baseline
tools/dev/prepare_runtime.py --source /workspace/orca_workspace/fms_repo_2/stab-tracking --run /tmp/fms-dev/pf01-52c32d0e-fixed
```

Both dependency paths existed. Imports succeeded for OpenCV 5.1.0, NumPy 2.5.4, PyYAML 6.0.3, Torch 2.15.0+cu134 and the pinned Ultralytics 8.4.218. Test scripts changed into the selected runtime, placed it first on `sys.path`, set `YOLO_CONFIG_DIR` inside the runtime and blocked Python socket connects and DNS with an audit hook. `person_following.settings.ROOT` and production modules resolved to the selected runtime. The regression sets the appearance mode to hybrid in memory and injects fixed detections and embeddings through `Following.process`. The tracker, appearance gate and target decisions execute normally.

| Run | Suite | Result |
| --- | --- | --- |
| Baseline | `person_following.test_tracking_initialization.TrackingInitializationTests` loaded with `runpy` from the mounted test file | 7 methods, 6 assertion failures including 4 subtest failures, 1 error. Null-ID cases emitted `TRACKING`, manual selection accepted the missing association, and a skipped seed attempted to score against a missing anchor. ID 0, valid stored seed and ambiguous seed cases passed. |
| Fix | `person_following.test_tracking_initialization` from the fixed runtime and `tools.deepstream.test_tracking_contract` from the mounted checkout, loaded by `unittest.defaultTestLoader.loadTestsFromNames` | 12 tests passed, including the seven regression methods. |

Fixed runtime SHA-256 values were `5731b55ef6a492fc5f2a482f2b1aeb78d61559b3228355307f420a1bd7dda9dd` for the shared Target module and `750c648d445a92112dc6ec85e8c19c21978cc405b503dc7d9ac7993480705b21` for Following. The baseline Following hash was `ef8484f39af10407da965f805435a0f94f52e76717f2fe47d8306889698665a4`. The tests used synthetic inputs. Model accuracy, identity accuracy and ground-truth metrics are N/A. [Regression tests](../../../../Servers/AI/person_following/test_tracking_initialization.py) · [Tracking contract tests](../../../../tools/deepstream/test_tracking_contract.py)

Both runtime manifests named `/root/fms_repo_2/Servers/AI/results/` as the source base and recorded identical copied snapshots.

| Relative source path under the historical results directory | SHA-256 |
| --- | --- |
| `reid/event_driven/final_config.yaml` | `12aa0956987d384baa8775f3a8a33f7c6656cb53579fe42f1e57c71e244452c7` |
| `reid/recovery_optimization/selected_config.yaml` | `a99d7435dc1d0be46c6941d1cf0b4dcd53e941ba970b436cb4efa4b6051d73b4` |
| `tracking/tuning/final_optimization/final_configs/deepocsort.yaml` | `24344feb0dd41c486263c370fd380ca06eb16eadb9288f564c53c57c0bbcbd4b` |
| `reid/target_tracking/runs/20261128T143437985633Z/inputs/target_initialization.csv` | `3fb9eeee5fdb192f5306b2ac5fe52f934d85ec1c88a0e15e9c998ec94749bc19` |

## Adaptive gallery observation

A separate synthetic probe began with a valid lock and unit-vector anchor `[1, 0]`. At frame 12, a same-ID vector with anchor cosine 0.93 passed the existing gallery update criteria. After a loss at frame 13, a rival test vector with anchor cosine 0.57 scored approximately 0.8321 against that adaptive sample. The existing 0.55 anchor floor and 0.60 recovery threshold admitted the rival, and the existing two-observation requirement let it recover at frame 15. In a diagnostic control with the adaptive capacity set to zero in memory, frames 14 and 15 both stayed `LOST` at score 0.57. The behavior reproduced before and after PF-01. This establishes the gallery's role in the synthetic decision. Frequency on real people remains unknown. [Gallery scoring and recovery](../../../../Servers/AI/experiments/reid/target_tracking/pipeline.py)

## Integration note

The experimental DeepStream v2 target loader pins the baseline shared Target file by SHA-256 and intentionally rejects a different file in its staged input bundle. The fixed source has a different hash. Using it in that experiment requires a separately reviewed staging and pin update. This work tested the tracking contract alone. [Pinned loader](../../../../tools/deepstream/target_loader_v2.py)
