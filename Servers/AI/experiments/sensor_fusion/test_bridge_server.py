"""The scan bridge keeps HTTP/1.1 connections without letting one client hold the port.

Run from a prepared runtime (no ROS needed):
python -B -m unittest discover -s experiments/sensor_fusion -p test_bridge_server.py
"""
from collections import deque
from http.client import HTTPConnection
import json
import socket
from threading import Condition, Thread
import time
import unittest

from person_following.sensor_fusion.bridge import IDLE_TIMEOUT_S, make_server
from person_following.sensor_fusion.scan import BridgeScans


class Buffer:
    def __init__(self):
        self.condition = Condition()
        self.scans = deque(maxlen=4)


class Target:
    def __init__(self):
        self.condition = Condition()
        self.error = None
        self.clock = []

    def observe_clock(self, stamp, started, received):
        self.clock.append((stamp, received - started))

    def add(self, scan):
        pass


class BridgeServerTests(unittest.TestCase):
    idle = 0.5

    def setUp(self):
        self.server = make_server(0, Buffer(), "mate1", idle_timeout_s=self.idle)
        self.port = self.server.server_port
        Thread(target=self.server.serve_forever, daemon=True).start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()

    def get(self, connection, path="/scan"):
        connection.request("GET", path)
        response = connection.getresponse()
        body = response.read()
        return response, body

    def test_default_idle_timeout_is_unchanged(self):
        self.assertEqual(IDLE_TIMEOUT_S, 2.0)

    def test_replies_are_framed_by_content_length_on_one_kept_connection(self):
        connection = HTTPConnection("127.0.0.1", self.port, timeout=1)
        clocks = []
        for _ in range(20):
            response, body = self.get(connection)
            self.assertEqual(response.status, 200)
            self.assertEqual(response.version, 11)
            self.assertEqual(int(response.getheader("Content-Length")), len(body))
            self.assertFalse(response.will_close)
            payload = json.loads(body)
            self.assertEqual((payload["robot_id"], payload["scan"]), ("mate1", None))
            clocks.append(payload["robot_clock_ns"])
        self.assertEqual(clocks, sorted(clocks))
        self.assertEqual(len(set(clocks)), len(clocks))  # the clock is read per reply, never cached
        connection.close()

    def test_kept_connection_replies_are_not_delayed_by_nagle(self):
        connection = HTTPConnection("127.0.0.1", self.port, timeout=1)
        self.get(connection)
        elapsed = []
        for _ in range(10):
            started = time.monotonic()
            self.get(connection)
            elapsed.append(time.monotonic() - started)
        connection.close()
        self.assertLess(sorted(elapsed)[5], 0.02)  # about 0.04 s with Nagle and delayed ACK

    def test_a_kept_idle_connection_does_not_block_another_client(self):
        holder = HTTPConnection("127.0.0.1", self.port, timeout=1)
        self.get(holder)  # kept open and idle
        other = HTTPConnection("127.0.0.1", self.port, timeout=1)
        started = time.monotonic()
        response, _ = self.get(other)
        self.assertEqual(response.status, 200)
        self.assertLess(time.monotonic() - started, 0.2)
        holder.close(); other.close()

    def test_a_stalled_partial_request_does_not_block_another_client(self):
        stalled = socket.create_connection(("127.0.0.1", self.port))
        stalled.sendall(b"GET /scan HTTP/1.1\r\nHost: x\r\n")  # headers never finished
        other = HTTPConnection("127.0.0.1", self.port, timeout=1)
        started = time.monotonic()
        response, _ = self.get(other)
        self.assertEqual(response.status, 200)
        self.assertLess(time.monotonic() - started, 0.2)
        stalled.settimeout(self.idle + 1)
        self.assertEqual(stalled.recv(1), b"")  # closed by the idle timeout
        stalled.close(); other.close()

    def test_continuous_pollers_are_served_concurrently(self):
        results = []

        def poll():
            connection = HTTPConnection("127.0.0.1", self.port, timeout=1)
            for _ in range(30):
                results.append(self.get(connection)[0].status)
            connection.close()

        threads = [Thread(target=poll) for _ in range(3)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(5)
        self.assertEqual(results, [200] * 90)

    def test_error_reply_has_a_length_and_closes_the_connection(self):
        connection = HTTPConnection("127.0.0.1", self.port, timeout=1)
        response, body = self.get(connection, "/other")
        self.assertEqual(response.status, 404)
        self.assertEqual(int(response.getheader("Content-Length")), len(body))
        self.assertTrue(response.will_close)
        connection.close()

    def test_idle_connection_is_closed_and_a_new_one_works(self):
        connection = HTTPConnection("127.0.0.1", self.port, timeout=1)
        self.get(connection)
        time.sleep(self.idle + 0.3)
        with self.assertRaises((ConnectionError, OSError)):
            self.get(connection)
        connection.close()
        response, _ = self.get(HTTPConnection("127.0.0.1", self.port, timeout=1))
        self.assertEqual(response.status, 200)

    def test_ai_poller_is_served_over_a_kept_connection(self):
        target = Target()
        poller = BridgeScans(dict(scan_bridge_url=f"http://127.0.0.1:{self.port}/scan", robot_id="mate1"), target)
        time.sleep(0.5)
        poller.close()
        self.assertIsNone(target.error)
        self.assertGreaterEqual(len(target.clock), 6)
        # The clock interval of a reused connection has no connect phase in it.
        self.assertLess(max(rtt for _, rtt in target.clock[1:]), 0.05)


class StaleConnectionRetryTests(unittest.TestCase):
    def test_poller_retries_a_connection_the_bridge_closed_without_failing_a_poll(self):
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        served = []

        class Dropping(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def do_GET(self):
                served.append(self.client_address)
                body = json.dumps(dict(robot_id="mate1", scan=None, robot_clock_ns=time.time_ns(),
                                       robot_clock_domain="unix_realtime_ns")).encode()
                self.send_response(200)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                # Close every third kept connection silently, as an idle timeout would.
                self.close_connection = len(served) % 3 == 0

            def log_message(self, *args):
                pass

        httpd = ThreadingHTTPServer(("127.0.0.1", 0), Dropping)
        httpd.daemon_threads = True
        Thread(target=httpd.serve_forever, daemon=True).start()
        target = Target()
        poller = BridgeScans(dict(scan_bridge_url=f"http://127.0.0.1:{httpd.server_port}/scan", robot_id="mate1"),
                             target)
        time.sleep(0.6)
        poller.close()
        httpd.shutdown(); httpd.server_close()
        self.assertGreaterEqual(len(target.clock), 8)
        self.assertGreaterEqual(len(set(served)), 3)
        self.assertIsNone(target.error)


if __name__ == "__main__":
    unittest.main()
