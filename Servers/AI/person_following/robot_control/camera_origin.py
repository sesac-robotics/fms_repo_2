"""Authenticate the capture metadata emitted by the selected robot camera."""
import hmac


def capture_signature(key, robot_id, stamp):
    return hmac.digest(key, f"{robot_id}:{stamp}".encode("ascii"), "sha256").hex()


def camera_key(path):
    key = path.read_bytes()
    if len(key) != 32:
        raise ValueError("The camera key must contain exactly 32 random bytes")
    return key
