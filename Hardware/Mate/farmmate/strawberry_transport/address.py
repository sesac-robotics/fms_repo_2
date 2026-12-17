"""Resolve UDP destinations asynchronously and refresh them after address changes."""
import logging
import socket
import threading

LOG = logging.getLogger(__name__)


class Destination:
    def __init__(self, host, port, interval=5):
        self.host, self.port, self.interval = host, port, interval
        self.address = None
        self.stopped = threading.Event()
        self.refresh = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True, name="udp-address")
        self.thread.start()

    def _run(self):
        failed = False
        while not self.stopped.is_set():
            try:
                address = socket.getaddrinfo(self.host, self.port, socket.AF_INET, socket.SOCK_DGRAM)[0][4]
            except (OSError, IndexError) as exc:
                self.address = None
                if not failed:
                    LOG.warning("UDP address lookup failed for %s:%s: %s", self.host, self.port, exc)
                failed = True
            else:
                if failed or address != self.address:
                    LOG.info("UDP destination %s:%s resolved to %s", self.host, self.port, address[0])
                self.address = address
                failed = False
            self.refresh.wait(self.interval)
            self.refresh.clear()

    def invalidate(self):
        self.address = None

    def close(self):
        self.stopped.set()
        self.refresh.set()
        self.thread.join(1)
