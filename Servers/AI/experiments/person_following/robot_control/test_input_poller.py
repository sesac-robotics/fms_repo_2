"""robot_node.InputPoller keeps one loopback connection without ever reusing a stale reply.

Run from a prepared runtime (no ROS needed):
python -B -m unittest discover -s experiments/person_following/robot_control -p test_input_poller.py
"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from threading import Lock, Thread
import time
import unittest

from person_following.robot_control.robot_node import InputPoller

SESSION = "S1"


class RecordingPoller(InputPoller):
    """Keeps every published sample; take() alone can miss one that the next poll replaced."""

    def __init__(self, *args):
        self.samples = []
        super().__init__(*args)

    @property
    def value(self):
        return self._value

    @value.setter
    def value(self, sample):
        self._value = sample
        if sample is not None:
            self.samples.append(sample)


class Api:
    """Loopback stand-in for /follow-input that numbers every request it answers."""

    def __init__(self, protocol="HTTP/1.1"):
        self.lock = Lock()
        self.requests = 0
        self.peers = set()
        self.delay = {}          # request number -> seconds before replying
        self.status = {}         # request number -> HTTP status
        self.oversized = set()   # request numbers answered with a body over 4096 bytes
        self.drop_after = None   # close a kept connection silently after this request number
        self.headers = []
        self.closed_peers = 0
        api = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = protocol

            def do_GET(self):
                with api.lock:
                    api.requests += 1
                    number = api.requests
                    api.peers.add(self.client_address)
                    api.headers.append(self.headers.get("X-Follow-Status"))
                if self.path != f"/api/sessions/{SESSION}/follow-input":
                    self.send_error(404)
                    return
                time.sleep(api.delay.get(number, 0))
                body = json.dumps(dict(seq=number, pad="x" * (5000 if number in api.oversized else 0))).encode()
                self.send_response(api.status.get(number, 200))
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                if api.drop_after == number:
                    self.close_connection = True

            def finish(self):
                super().finish()
                with api.lock:
                    api.closed_peers += 1

            def log_message(self, *args):
                pass

        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.httpd.daemon_threads = True
        self.httpd.handle_error = lambda *args: None  # late replies to a client that gave up
        Thread(target=self.httpd.serve_forever, daemon=True).start()

    def close(self):
        self.httpd.shutdown()
        self.httpd.server_close()


class PollerTests(unittest.TestCase):
    def setUp(self):
        self.api = None
        self.poller = None

    def tearDown(self):
        if self.poller is not None:
            self.poller.close()
        if self.api is not None:
            self.api.close()

    def start(self, protocol="HTTP/1.1", **behaviour):
        self.api = Api(protocol)
        for key, value in behaviour.items():
            setattr(self.api, key, value)
        self.poller = RecordingPoller(self.api.httpd.server_port, SESSION)

    def collect(self, seconds):
        time.sleep(seconds)
        with self.poller.lock:
            return list(self.poller.samples)

    def test_keep_alive_api_is_polled_over_one_connection(self):
        self.start()
        samples = self.collect(0.6)
        self.assertGreaterEqual(len(samples), 8)
        self.assertTrue(all(s[0] is not None and s[3]["error"] is None for s in samples))
        self.assertEqual(len(self.api.peers), 1)
        self.assertEqual(self.poller.connections, 1)
        self.assertTrue(all(s[3]["connection_reused"] for s in samples[1:]))

    def test_http10_api_still_gets_a_new_connection_each_poll(self):
        self.start("HTTP/1.0")
        samples = self.collect(0.5)
        self.assertGreaterEqual(len(samples), 6)
        self.assertTrue(all(s[0] is not None for s in samples))
        self.assertEqual(len(self.api.peers), self.api.requests)
        self.assertFalse(any(s[3]["connection_reused"] for s in samples))

    def test_timeout_discards_the_connection_and_never_returns_the_late_reply(self):
        self.start(delay={3: 0.35})
        samples = self.collect(1.0)
        failed = [s for s in samples if s[0] is None]
        self.assertTrue(failed and failed[0][3]["error"] in ("TimeoutError", "timeout"))
        seqs = [s[0]["seq"] for s in samples if s[0] is not None]
        self.assertNotIn(3, seqs)
        self.assertEqual(seqs, sorted(seqs))
        self.assertEqual(len(seqs), len(set(seqs)))
        self.assertGreaterEqual(self.poller.connections, 2)
        # Polls after the timeout resume on the new connection.
        self.assertGreater(seqs[-1], 3)

    def test_each_reply_belongs_to_the_request_of_the_same_poll(self):
        self.start(delay={2: 0.25, 5: 0.25})
        samples = self.collect(1.0)
        for observation, started, received, diagnostic in samples:
            self.assertLess(started, received)
            if observation is not None:
                self.assertNotIn(observation["seq"], (2, 5))

    def test_peer_closing_a_kept_connection_is_retried_once_without_a_failed_poll(self):
        self.start(drop_after=3)
        samples = self.collect(0.6)
        self.assertTrue(all(s[0] is not None for s in samples), [s[3] for s in samples if s[0] is None])
        self.assertGreaterEqual(self.poller.connections, 2)

    def test_error_status_fails_the_poll_and_reconnects(self):
        self.start(status={2: 503})
        samples = self.collect(0.6)
        failed = [s for s in samples if s[0] is None]
        self.assertEqual(len(failed), 1)
        self.assertEqual(failed[0][3]["status"], 503)
        self.assertEqual(self.poller.connections, 2)

    def test_oversized_reply_fails_the_poll_and_reconnects(self):
        self.start(oversized={2})
        samples = self.collect(0.6)
        failed = [s for s in samples if s[0] is None]
        self.assertEqual([f[3]["error"] for f in failed], ["ValueError"])
        self.assertEqual(self.poller.connections, 2)
        self.assertNotIn(2, [s[0]["seq"] for s in samples if s[0] is not None])

    def test_unreachable_api_fails_every_poll(self):
        self.api = Api()
        port = self.api.httpd.server_port
        self.api.close()
        self.api = None
        self.poller = RecordingPoller(port, SESSION)
        samples = self.collect(0.4)
        self.assertTrue(samples)
        self.assertTrue(all(s[0] is None and s[3]["error"] for s in samples))

    def test_status_report_is_sent_on_the_kept_connection(self):
        self.start()
        self.poller.report(dict(instance="i", sequence=4, armed=False))
        self.collect(0.3)
        sent = [h for h in self.api.headers if h is not None]
        self.assertTrue(sent)
        self.assertEqual(json.loads(sent[-1])["sequence"], 4)
        self.assertEqual(len(self.api.peers), 1)

    def test_close_stops_polling_and_releases_the_connection(self):
        self.start()
        self.collect(0.2)
        self.poller.close()
        self.assertFalse(self.poller.thread.is_alive())
        time.sleep(0.1)
        self.assertEqual(self.api.closed_peers, 1)
        count = self.api.requests
        time.sleep(0.2)
        self.assertEqual(self.api.requests, count)
        self.poller = None


if __name__ == "__main__":
    unittest.main()
