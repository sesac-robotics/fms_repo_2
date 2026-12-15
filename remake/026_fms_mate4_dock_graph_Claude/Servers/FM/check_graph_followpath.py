"""Check the FM graph, corridor reservations and dense path without starting ROS."""
import math
import os
import sys

from graph_path import dense_path
from navgraph import load_testbed
from traffic import TrafficManager


def main(graph_file):
    graph, data = load_testbed(graph_file)
    home = next(location['id'] for location in data['locations'] if 'charger' in location['uses'])
    prof = graph.profile_of(2) if home == 'MATE2_START' else None
    targets = (location['id'] for location in data['locations'] if 'call' in location['uses'])
    path = next((nodes for target in targets if len(nodes := graph.astar(home, target, profile=prof)) >= 3), None)
    if path is None:
        raise SystemExit('충전소에서 호출 노드까지 확인할 경로가 없습니다.')

    traffic = TrafficManager(graph)
    traffic.place(1, path[0])
    traffic.place(2, path[1])
    waiting = traffic.request(1, path[0], path[1], {})
    if waiting is None or waiting.blocker != 2:
        raise SystemExit('점유 중인 노드로의 진입이 관제에서 차단되지 않았습니다.')
    for current, following in zip(path[1:], path[2:]):
        if traffic.request(2, current, following, {}) is not None:
            raise SystemExit('검사 중 앞 로봇이 다음 노드를 예약하지 못했습니다.')
        traffic.arrive(2, current, following)
        if traffic.request(1, path[0], path[1], {}) is None:
            break
    else:
        raise SystemExit('앞 로봇이 예약 구역을 비운 뒤에도 진입이 차단됐습니다.')

    waypoints = [(x, y) for x, y, _ in graph.poses(path)]
    dense = dense_path(waypoints)
    if len(dense) <= len(waypoints) or any(
        not all(math.isclose(u, v, abs_tol=1e-8) for u, v in zip(a, b))
        for a, b in ((dense[0], waypoints[0]), (dense[-1], waypoints[-1]))
    ):
        raise SystemExit('경로 생성 결과의 출발·도착 좌표 또는 경로점 수가 올바르지 않습니다.')

    print(f'FM_NAV={os.environ.get("FM_NAV", "follow")} · {len(graph.nodes)}개 노드 · {len(graph.zone_capacity)}개 예약 구역')
    print(f'{path[0]} → {path[-1]} · 노드 {len(path)}개 · 경로점 {len(dense)}개 · 노드 예약 확인')


if __name__ == '__main__':
    main(sys.argv[1])
