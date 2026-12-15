#!/usr/bin/env bash
set -e

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export FM_NAV=follow
export FM_PLANNER="${FM_PLANNER:-reserve}"
reference_map="$workspace/Shared/Config/farm1cm"
export MAP_DIR="${MAP_DIR:-$workspace/Shared/Config/farm1cm_field}"

case "${1:-}" in
    --self-test)
        if [ -f /opt/ros/jazzy/setup.bash ]; then
            # shellcheck disable=SC1091
            source /opt/ros/jazzy/setup.bash
            msgs_ws="${BUILD_DIR:-/tmp/farmmate_msgs_ws_$(id -u)}"
            if [ -f "$msgs_ws/install/setup.bash" ]; then
                # shellcheck disable=SC1091
                source "$msgs_ws/install/setup.bash"
            fi
        fi
        python3 -B "$workspace/Servers/FM/check_graph_followpath.py" "$reference_map/course_graph.json"
        exec python3 -B -m unittest discover -s "$workspace/Servers/FM" -p "test_fms_017.py" -v
        ;;
    --help|-h)
        printf '%s\n' \
            'Usage: ./run.sh --self-test' \
            '       ROBOTS=4 ROS_DOMAIN_ID=14 WEB_HOST=127.0.0.1 ./run.sh' \
            '       ROBOTS=4 ROS_DOMAIN_ID=14 MAP_DIR=/path/to/fms-map ./run.sh'
        exit 0
        ;;
    '')
        exec "$workspace/Deploy/start.sh"
        ;;
    *)
        printf 'Unknown argument: %s\n' "$1" >&2
        exit 2
        ;;
esac
