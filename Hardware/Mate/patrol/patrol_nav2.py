#!/usr/bin/env python3
"""One-shot, sequential Nav2 patrol. Does not enforce graph edges geometrically."""
import argparse
import json
import math
import time

WAREHOUSE = 'O1 N1 R4 R5 R6 R7 R8 R9 R10 R1 R2 R3 R4 N1 O1'.split()
FARM = 'O1 F2E F1E F1M F1W F2W F3W F3M F3E F2E F2M F2W F2M F2E O1'.split()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--graph', default='graph.json')
    p.add_argument('--course', choices=['warehouse', 'farm', 'all'], default='warehouse')
    p.add_argument('--floor-is-map', action='store_true', help='Confirm floor coordinates were verified against map')
    p.add_argument('--farm-nav2', action='store_true', help='Explicitly use Nav2 on vision-tagged F edges')
    p.add_argument('--execute', action='store_true')
    p.add_argument('--timeout', type=float, default=120.)
    p.add_argument('--base-frame', default='base_link')
    a = p.parse_args()
    g = json.load(open(a.graph))
    route = WAREHOUSE if a.course == 'warehouse' else FARM if a.course == 'farm' else WAREHOUSE + FARM[1:]
    edges = {frozenset(e) for e in g['edges']}
    for x, y in zip(route, route[1:]):
        if frozenset((x, y)) not in edges:
            p.error(f'Missing graph edge: {x} -> {y}')
    print(' -> '.join(route), flush=True)
    if not a.execute:
        print('Preview only. No motion requested.'); return
    if not a.floor_is_map:
        p.error('Verify floor/map alignment, then add --floor-is-map')
    if a.course != 'warehouse' and not a.farm_nav2:
        p.error('F edges are vision-tagged; verify Nav2 feasibility then add --farm-nav2')
    if a.timeout <= 0:
        p.error('--timeout must be positive')

    import rclpy
    from rclpy.action import ActionClient
    from nav2_msgs.action import NavigateToPose
    from action_msgs.msg import GoalStatus
    from tf2_ros import Buffer, TransformListener
    from rclpy.time import Time
    rclpy.init()
    node = rclpy.create_node('patrol_once')
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    handle = None
    pending = None

    def wait(future, seconds):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
        if not future.done():
            raise TimeoutError('Nav2 response timeout')
        return future.result()

    try:
        if not client.wait_for_server(timeout_sec=10):
            raise RuntimeError('/navigate_to_pose is unavailable; start Nav2')
        end = time.monotonic() + 10
        tf = None
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
            try:
                tf = buffer.lookup_transform('map', a.base_frame, Time())
                stamp = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
                age = node.get_clock().now().nanoseconds / 1e9 - stamp
                if 0 <= age <= 2:
                    break
                tf = None
            except Exception:
                pass
        if tf is None:
            raise RuntimeError('No fresh map -> base TF; set initial pose / check base frame')
        pos = tf.transform.translation
        start = g['nodes']['O1']
        if math.hypot(pos.x-start[0], pos.y-start[1]) > .25:
            raise RuntimeError('Start within 0.25 m of O1 after verifying localization; patrol was not started')
        for i, name in enumerate(route):
            xy = g['nodes'][name]
            # Face toward the following node; retain incoming heading at the end.
            other = g['nodes'][route[i+1]] if i+1 < len(route) else g['nodes'][route[i-1]]
            yaw = math.atan2(other[1]-xy[1], other[0]-xy[0]) if i+1 < len(route) else math.atan2(xy[1]-other[1], xy[0]-other[0])
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = map(float, xy)
            goal.pose.pose.orientation.z = math.sin(yaw/2)
            goal.pose.pose.orientation.w = math.cos(yaw/2)
            print(f'[{i+1}/{len(route)}] {name}', flush=True)
            pending = client.send_goal_async(goal)
            handle = wait(pending, 15)
            pending = None
            if handle is None or not handle.accepted:
                raise RuntimeError(f'{name}: goal rejected')
            result = wait(handle.get_result_async(), a.timeout)
            if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code:
                raise RuntimeError(f'{name}: failed: {result.result.error_msg}')
            handle = None
        print('Patrol completed once.', flush=True)
    except (Exception, KeyboardInterrupt) as exc:
        print(f'Patrol interrupted: {exc}', flush=True)
        # If interrupted while sending, obtain the handle before cancelling.
        if pending is not None and handle is None:
            try:
                handle = wait(pending, 10)
            except Exception:
                print('Goal acceptance unknown: use robot emergency stop.', flush=True)
        if handle is not None and handle.accepted:
            try:
                response = wait(handle.cancel_goal_async(), 5)
                if response.goals_canceling:
                    result = wait(handle.get_result_async(), 10)
                    print(f'Goal terminal status: {result.status}', flush=True)
                else:
                    print('Cancel not confirmed: use robot emergency stop.', flush=True)
            except Exception:
                print('Cancel not confirmed: use robot emergency stop.', flush=True)
        raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
