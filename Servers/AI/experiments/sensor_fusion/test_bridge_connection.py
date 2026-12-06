"""BridgeScans reuses one HTTP connection when the bridge allows it (pipeline stability audit).

Run from a prepared runtime: python -B -m unittest discover -s experiments/sensor_fusion -p test_bridge_connection.py
"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from threading import Condition, Thread
import time
import unittest

from person_following.sensor_fusion.scan import BridgeScans


class Target:
    def __init__(self):
        self.condition = Condition()
        self.error = None
        self.clock = []

    def observe_clock(self, stamp, started, received):
        self.clock.append(received - started)

    def add(self, scan):
        pass


def server(protocol, status=200):
    connections = set()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = protocol

        def do_GET(self):
            connections.add(self.client_address)
            body = json.dumps(dict(robot_id="mate1", scan=None, robot_clock_ns=time.time_ns(),
                                   robot_clock_domain="unix_realtime_ns")).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd, connections


class BridgeConnectionTests(unittest.TestCase):
    def run_bridge(self, protocol, status=200, seconds=0.6):
        httpd, connections = server(protocol, status)
        target = Target()
        bridge = BridgeScans(dict(scan_bridge_url=f"http://127.0.0.1:{httpd.server_port}/scan", robot_id="mate1",
                                  max_scan_age_ms=300), target)
        time.sleep(seconds)
        bridge.close()
        httpd.shutdown(); httpd.server_close()
        return target, connections

    def test_keep_alive_bridge_uses_one_connection(self):
        target, connections = self.run_bridge("HTTP/1.1")
        self.assertGreaterEqual(len(target.clock), 8)
        self.assertEqual(len(connections), 1)
        self.assertIsNone(target.error)

    def test_http10_bridge_still_polls_with_a_new_connection_each_time(self):
        target, connections = self.run_bridge("HTTP/1.0")
        self.assertGreaterEqual(len(target.clock), 8)
        self.assertEqual(len(connections), len(target.clock))
        self.assertIsNone(target.error)

    def test_error_status_is_reported_and_yields_no_clock_sample(self):
        target, _ = self.run_bridge("HTTP/1.1", status=500, seconds=0.3)
        self.assertEqual(target.clock, [])
        self.assertEqual(target.error, "lidar_bridge_unavailable")

    def test_unreachable_bridge_is_reported(self):
        target = Target()
        bridge = BridgeScans(dict(scan_bridge_url="http://127.0.0.1:9/scan", robot_id="mate1", max_scan_age_ms=300), target)
        time.sleep(0.2); bridge.close()
        self.assertEqual(target.error, "lidar_bridge_unavailable")


if __name__ == "__main__":
    unittest.main()
