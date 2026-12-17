"""Forward dedicated strawberry UDP packets without decoding JPEG."""
import argparse
import logging
import socket
import time
from .protocol import HEADER, MAGIC, PAYLOAD
from Hardware.Mate.farmmate.strawberry_transport.address import Destination

LOG = logging.getLogger(__name__)


def open_receiver(bind, receive_buffer=4 * 1024 * 1024):
    if receive_buffer <= 0:
        raise ValueError('receive_buffer must be positive')
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        rx.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, receive_buffer)
        rx.bind(bind)
        rx.settimeout(1)
    except BaseException:
        rx.close()
        raise
    return rx


def run(bind, target, receive_buffer=4 * 1024 * 1024):
    destination = Destination(*target)
    rx = tx = None
    packets = octets = 0; started = time.monotonic(); report = started
    try:
        while True:
            if rx is None:
                try:
                    rx = open_receiver(bind, receive_buffer)
                    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                except OSError as exc:
                    if rx: rx.close(); rx = None
                    LOG.error("Strawberry UDP relay bind failed for %s: %s; retrying in 5s", bind, exc)
                    time.sleep(5)
                    continue
                print({'receive_buffer_requested': receive_buffer,
                       'receive_buffer_effective': rx.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)}, flush=True)
            try:
                data, _ = rx.recvfrom(PAYLOAD + 1)
            except socket.timeout:
                data = None
            except OSError as exc:
                LOG.error("Strawberry UDP receive failed: %s; reopening", exc)
                rx.close(); tx.close(); rx = tx = None
                continue
            if data and HEADER.size < len(data) <= PAYLOAD and data[:4] == MAGIC:
                address = destination.address
                if address:
                    try:
                        tx.sendto(data, address); packets += 1; octets += len(data)
                    except OSError as exc:
                        LOG.warning("Strawberry UDP send failed to %s: %s", address, exc)
                        destination.invalidate()
            now = time.monotonic()
            if now - report >= 10:
                print({'packets': packets, 'bytes': octets, 'elapsed_s': round(now-started, 1)}, flush=True); report = now
    finally:
        if rx: rx.close()
        if tx: tx.close()
        destination.close()

if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('--bind', default='0.0.0.0'); p.add_argument('--port', type=int, default=5100); p.add_argument('--target', required=True); p.add_argument('--target-port', type=int, default=5101); p.add_argument('--receive-buffer', type=int, default=4 * 1024 * 1024, help='requested socket receive buffer in bytes')
    a = p.parse_args(); run((a.bind, a.port), (a.target, a.target_port), a.receive_buffer)
