import socket
import time
from unittest.mock import patch

from Hardware.Mate.farmmate.strawberry_transport.address import Destination
from strawberry_transport.protocol import packetize
from strawberry_transport.receiver import Receiver


def wait_for(predicate, timeout=3):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        if predicate():
            return
        time.sleep(.02)
    raise AssertionError("condition did not become true")


def test_dns_failure_recovers_and_refreshes_address():
    current = [None]
    calls = []

    def lookup(host, port, *args):
        calls.append((host, port))
        if current[0] is None:
            raise socket.gaierror("unavailable")
        return [(socket.AF_INET, socket.SOCK_DGRAM, 0, "", (current[0], port))]

    with patch("socket.getaddrinfo", side_effect=lookup):
        dest = Destination("farmmate.local", 5100, interval=.05)
        try:
            wait_for(lambda: bool(calls))
            assert dest.address is None
            current[0] = "192.0.2.1"
            wait_for(lambda: dest.address == ("192.0.2.1", 5100))
            current[0] = "192.0.2.2"
            wait_for(lambda: dest.address == ("192.0.2.2", 5100))
        finally:
            dest.close()


def test_relay_recovers_when_port_was_occupied():
    import subprocess
    import sys
    import uuid

    receiver = Receiver("127.0.0.1", 0, robot_id=1).start()
    occupied = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    occupied.bind(("127.0.0.1", 0))
    port = occupied.getsockname()[1]
    relay = subprocess.Popen([sys.executable, "-u", "-m", "strawberry_transport.relay",
                              "--bind", "127.0.0.1", "--port", str(port),
                              "--target", "127.0.0.1", "--target-port", str(receiver.sock.getsockname()[1])],
                             stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        time.sleep(.4)
        assert relay.poll() is None
        occupied.close()
        data = b"jpeg"
        packets = list(packetize(data, {"stream_id": str(uuid.uuid4()), "frame_id": 1, "robot_id": 1}))
        end = time.monotonic() + 8
        while time.monotonic() < end and not receiver.get():
            for packet in packets:
                sender.sendto(packet, ("127.0.0.1", port))
            time.sleep(.15)
        assert receiver.get()[1] == data
    finally:
        relay.terminate()
        _, errors = relay.communicate(timeout=3)
        sender.close()
        occupied.close()
        receiver.close()
    assert b"bind failed" in errors


def test_relay_retries_after_udp_send_error(monkeypatch):
    import strawberry_transport.relay as relay

    packet = b"FSV1" + b"x" * 40
    calls = []

    class Receiver:
        def getsockopt(self, *args):
            return 4096

        def recvfrom(self, size):
            if len(calls) == 2:
                raise StopIteration
            return packet, ("127.0.0.1", 123)

        def close(self):
            pass

    class Sender:
        def sendto(self, data, address):
            calls.append(address)
            if len(calls) == 1:
                raise OSError("network unavailable")

        def close(self):
            pass

    class Lookup:
        address = ("127.0.0.1", 5101)
        invalidations = 0

        def __init__(self, *args):
            pass

        def invalidate(self):
            self.invalidations += 1

        def close(self):
            pass

    destination = Lookup()
    monkeypatch.setattr(relay, "Destination", lambda *args: destination)
    monkeypatch.setattr(relay, "open_receiver", lambda *args: Receiver())
    monkeypatch.setattr(relay.socket, "socket", lambda *args: Sender())
    import pytest
    with pytest.raises(StopIteration):
        relay.run(("127.0.0.1", 5100), ("farmmate-ai.local", 5101))
    assert len(calls) == 2 and destination.invalidations == 1


def test_bad_sender_configuration_keeps_vehicle_process_running(tmp_path):
    import os
    import subprocess
    from pathlib import Path

    ros = tmp_path / "ros2"
    ros.write_text("#!/bin/bash\nif [ \"$1\" = pkg ]; then echo /tmp; else exec sleep 60; fi\n")
    ros.chmod(0o755)
    script = Path(__file__).resolve().parents[2] / "Hardware/Mate/farmmate/src/farmmate_bringup/scripts/start_mate"
    env = {**os.environ, "PATH": str(tmp_path) + os.pathsep + os.environ["PATH"],
           "MATE_NS": "invalid", "PARTS": "report", "MATE_FARMMATE_DIR": str(tmp_path)}
    process = subprocess.Popen(["bash", str(script)], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True, start_new_session=True)
    try:
        time.sleep(4)
        assert process.poll() is None
    finally:
        process.terminate()
        output, _ = process.communicate(timeout=12)
    assert "송신기 설정 또는 경로 오류" in output
