"""Serve LaserScan and TF locally on a ROS 2 host. Bind to loopback and use SSH forwarding."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from time import time_ns

from ..settings import read_yaml
from .scan import RosScans, ScanBuffer, bridge_payload, load_source

IDLE_TIMEOUT_S = 2.0


def make_handler(buffer, robot_id, idle_timeout_s=IDLE_TIMEOUT_S):
    class Handler(BaseHTTPRequestHandler):
        # HTTP/1.1 lets the AI poller keep one connection instead of a new tunnel channel per scan.
        # Every reply carries Content-Length; send_error replies close the connection. The server
        # is threaded so a kept connection cannot hold the port for other clients, and a client
        # that sends nothing for 2 s is disconnected (PF-15). Each reply reads the newest scan and
        # the robot clock at reply time, as before.
        protocol_version = "HTTP/1.1"
        timeout = idle_timeout_s
        # Headers and body are separate writes. On a kept connection Nagle holds the body until the
        # client acknowledges the headers, and delayed ACK makes that about 40 ms per reply.
        disable_nagle_algorithm = True

        def do_GET(self):
            if self.path != "/scan":
                self.send_error(404)
                return
            with buffer.condition:
                scan = buffer.scans[-1] if buffer.scans else None
            payload = bridge_payload(scan, robot_id)
            payload.update(robot_clock_ns=time_ns(), robot_clock_domain="unix_realtime_ns")
            body = json.dumps(payload, allow_nan=False).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_):
            pass

    return Handler


def make_server(port, buffer, robot_id, idle_timeout_s=IDLE_TIMEOUT_S):
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(buffer, robot_id, idle_timeout_s))
    server.daemon_threads = True
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--source", help="Source ID when the file lists multiple sources")
    parser.add_argument("--port", type=int, default=5091)
    args = parser.parse_args()
    sources = read_yaml(args.config)["sources"]
    matches = [source for source in sources if args.source is None or source["id"] == args.source]
    if len(matches) != 1:
        parser.error("Select exactly one source using --source")
    cfg = load_source(matches[0], args.config)
    buffer = ScanBuffer(cfg)

    with make_server(args.port, buffer, cfg["robot_id"]) as server:
        source = RosScans(cfg, buffer)
        try:
            server.serve_forever()
        finally:
            source.close()


if __name__ == "__main__":
    main()
