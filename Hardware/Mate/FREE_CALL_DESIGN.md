# Free coordinate call design (review handoff)

Base: `deploy/mate-followpath` commit `2771c06263ba484190be1a41fb36facfc5465fe3`.

## Ownership and flow
- FMS keeps graph routing and traffic reservations. Ordinary commands remain graph node commands.
- For a free call, FMS sends a `farmmate_msgs/CoordinateMove` goal containing the robot's expected start pose, target x/y, optional approach edge and reserved rectangle. It does not generate or send a FollowPath pose list.
- The onboard `move_node` owns the actuator. Its `/mateN/orch/coordinate` action rejects overlap with graph work, validates fresh stationary pose and reservation, creates a local curve, checks the configured body against the static map, replays RPP constraints, then executes FollowPath.
- While local motion owns the actuator, queued graph commands are held/rejected; STOP cancels the local goal and waits for stopping. Completion clears the remembered graph node so the next graph command reacquires it.
- R2–R5 aisle edges can provide intermediate departure candidates. Static collision, heading, curvature, replay and reservation checks remain required; an unsafe/unreachable target returns an explicit action error for FMS trace.

## Review points
- Keep `call_path.py`, `coordinate_plan.py`, `call_server.py`, and `call_profile.json` identical in `operator/` and `farmmate_mission/core/` via `sync.sh`.
- Build `farmmate_msgs` and `farmmate_mission` together on both ends before connecting. This action contract is not wire-compatible with the previous `/orch/local_path` FollowPath action.
- Review CoordinateMove cancellation, stale-pose handling, map frame transforms, fixture and dynamic obstacle checks, and FMS reservation envelope before field use.
- Follow-up: confirm the current FMS implementation sends this CoordinateMove action contract; this commit contains the onboard endpoint and interface definition.
