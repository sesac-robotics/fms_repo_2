"""Forward dedicated strawberry UDP packets without decoding JPEG."""
import argparse
import socket
import time
from .protocol import HEADER, MAGIC, PAYLOAD


def run(bind, target):
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(bind); rx.settimeout(1)
    packets = octets = 0; started = time.monotonic(); report = started
    try:
        while True:
            try: data, _ = rx.recvfrom(PAYLOAD + 1)
            except socket.timeout: data = None
            if data and HEADER.size < len(data) <= PAYLOAD and data[:4] == MAGIC:
                tx.sendto(data, target); packets += 1; octets += len(data)
            now = time.monotonic()
            if now - report >= 10:
                print({'packets': packets, 'bytes': octets, 'elapsed_s': round(now-started, 1)}, flush=True); report = now
    finally: rx.close(); tx.close()

if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('--bind', default='0.0.0.0'); p.add_argument('--port', type=int, default=5100); p.add_argument('--target', required=True); p.add_argument('--target-port', type=int, default=5101)
    a = p.parse_args(); run((a.bind, a.port), (a.target, a.target_port))
