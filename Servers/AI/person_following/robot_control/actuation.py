"""Shared command lease and ROS graph checks for the follow-only motor path."""
from math import isfinite
import re

from ..sensor_fusion.scan import load_source
from ..settings import read_yaml

from .controller import TIMEOUT_NS, fresh

CONTROLLER = "person_follow_controller"
MOTOR = "person_follow_motor"
STOCK_MOTOR = "pinky_bringup"


def load_profile(path):
    source, = read_yaml(path)["sources"]
    profile = load_source(source, path)
    namespace = profile["ros_namespace"]
    if (not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]*", profile["robot_id"])
            or not re.fullmatch(r"/[A-Za-z][A-Za-z0-9_]*", namespace)
            or any(not profile[k].startswith(namespace + "/")
                   for k in ("scan_topic", "tf_topic", "tf_static_topic", "odom_topic"))):
        raise ValueError("Robot identity or namespaced sensor topics are invalid")
    profile["motor_topic"] = namespace + "/person_following/motor_cmd"
    return profile


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def endpoints(node, topic, *, publishers):
    inspect = node.get_publishers_info_by_topic if publishers else node.get_subscriptions_info_by_topic
    return [(entry.node_namespace, entry.node_name) for entry in inspect(topic)]


def stock_motor_present(node, namespace):
    return (STOCK_MOTOR, namespace) in node.get_node_names_and_namespaces()


def exclusive_path(node, namespace, motor_topic):
    return (not stock_motor_present(node, namespace)
            and endpoints(node, motor_topic, publishers=True) == [(namespace, CONTROLLER)]
            and endpoints(node, motor_topic, publishers=False) == [(namespace, MOTOR)])


def motor_lease(stamp_ns, wall_ns, tick_ns, linear, angular, other_axes):
    if (not fresh(stamp_ns, wall_ns) or not all(isfinite(x) for x in (linear, angular, *other_axes))
            or not 0 <= linear <= 0.10 or abs(angular) > 0.25
            or (linear != 0 and angular != 0) or any(other_axes)):
        return None
    return tick_ns + TIMEOUT_NS - (wall_ns - stamp_ns)
