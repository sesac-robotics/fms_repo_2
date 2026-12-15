"""Lifecycle of the isolated inference process."""
from __future__ import annotations
import fcntl
import json
import socket
import subprocess
import time
from pathlib import Path


class EngineProcess:
    def __init__(self, command, status_path: Path, cwd: Path, timeout=120.0, shutdown_timeout=45.0):
        self.command, self.status_path, self.cwd = command, Path(status_path), Path(cwd)
        self.timeout, self.shutdown_timeout = timeout, shutdown_timeout
        self.process = None
        self._lock = None

    def start(self):
        self.status_path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = (self.status_path.parent / '.engine.lock').open('a')
        try:
            fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self._lock.close(); self._lock = None
            raise RuntimeError('another strawberry engine owns this runs directory')
        try:
            self.status_path.unlink(missing_ok=True)
            self.process = subprocess.Popen(self.command, cwd=self.cwd, start_new_session=True, pass_fds=(self._lock.fileno(),))
            end = time.monotonic() + self.timeout
            while time.monotonic() < end:
                status = self.status()
                if status.get('state') == 'ready':
                    return
                if status.get('state') == 'failed' or self.process.poll() is not None:
                    raise RuntimeError('strawberry engine failed: ' + str(status.get('error', 'process exited')))
                time.sleep(0.1)
            raise TimeoutError('strawberry engine startup timed out')
        except BaseException:
            self.stop()
            raise

    def status(self):
        try:
            status = json.loads(self.status_path.read_text())
        except (OSError, ValueError):
            status = {'state': 'starting'}
        if self.process is not None and self.process.poll() is not None:
            return {**status, 'state': 'failed', 'exit_code': self.process.returncode}
        return status

    def stop(self):
        try:
            if self.process is not None and self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=self.shutdown_timeout)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
                    raise RuntimeError('strawberry engine shutdown timed out; recovery is required')
        finally:
            if self._lock is not None:
                self._lock.close()
                self._lock = None

    def send_command(self, payload):
        if self.process is None or self.process.poll() is not None:
            raise RuntimeError('engine is not running')
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(5)
            sock.connect(str(self.status_path.parent / 'engine.sock'))
            sock.sendall(json.dumps(payload).encode() + b'\n')
            with sock.makefile('rb') as stream:
                response = json.loads(stream.readline(65537))
        if 'error' in response:
            raise ValueError(response['error'])
        return response
