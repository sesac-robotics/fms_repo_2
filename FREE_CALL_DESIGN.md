# Free coordinate call design (review handoff)

Base: `deploy/mate-followpath` commit `345d559`. One commit on top: onboard free coordinate calls, **off by default**.

## Switch
- `move_config.yaml`: `coordinate_call: false` (both `operator/` and `farmmate_mission/config/`).
- While false, the action server and its `farmmate_msgs.action` import are not loaded. Graph driving (`drive_mode: path`) behaves as on `345d559`.
- Turn it on only after the FMS action client and the rebuilt `farmmate_msgs` are deployed on both ends.

## Ownership and flow
- FMS keeps graph routing and traffic reservations. Ordinary commands remain graph node commands.
- For a free call, FMS sends a `farmmate_msgs/CoordinateMove` goal containing the robot's expected start pose, target x/y, optional approach edge and reserved rectangle. It does not generate or send a FollowPath pose list.
- The onboard `move_node` owns the actuator. Its `/mateN/orch/coordinate` action rejects overlap with graph work, validates fresh stationary pose and reservation, creates a local curve, checks the configured body against the static map, replays RPP constraints, then executes FollowPath with the `FollowPathCall` controller.
- While local motion owns the actuator, queued graph commands are held/rejected; STOP cancels the local goal and waits for stopping. Completion clears the remembered graph node so the next graph command reacquires it.
- R2–R5 aisle edges can provide intermediate departure candidates. Static collision, heading, curvature, replay and reservation checks remain required; an unsafe/unreachable target returns an explicit action error for FMS trace (e.g. `101 NO_SAFE_COORDINATE_PATH`, `100 FollowPath action unavailable`).
- Limits: target within 2.5 m of start; local path 2..1200 poses, 0.005..2.5 m.

## Files
- New (identical in `operator/` and `farmmate_mission/core/`, kept in step by `sync.sh`): `call_path.py`, `coordinate_plan.py`, `call_server.py`, `call_profile.json`.
- `farmmate_msgs/action/CoordinateMove.action`. Not wire-compatible with the previous `/orch/local_path` FollowPath action.
- Nav2 `nav2_basket.yaml` / `nav2_no_basket.yaml`: new `FollowPathCall` controller, placed below `FollowPathGraph`, values equal to `call_profile.json`. Used only when `coordinate_call: true`; existing controllers unchanged.
- `call_profile.json` is installed to `share/farmmate_mission/config` by the existing `config/*.json` entry.

## Verification (on this commit, off robot)
- colcon build of `farmmate_msgs` + `farmmate_mission`, normal and `--symlink-install`: passed.
- Free call tests 12 (coordinate planning 5, local path 7) and graph tests `path_test`, `move_test`, `orch_test`, `orch_obstacle_test`: passed.
- Isolated ROS smoke (private domain, localhost): action server comes up in move_node's executor; wall target aborts with 101 and releases the claim; safe target plans and starts; missing Nav2 aborts with 100 and releases; server accepts again.

## Open before field use
- FMS side: no CoordinateMove action client yet. This commit contains only the onboard endpoint and interface.
- Cancel while Nav2 FollowPath is actually running (needs robot or Nav2 sim).
- Nearest-node recovery after a coordinate move ends; FMS retry on `LOCAL_BUSY`.
- Dynamic obstacle monitor, map frame transforms, fixtures and FMS reservation envelope on the robot.
