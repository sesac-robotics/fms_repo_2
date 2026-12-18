import cv2
import torch
from cctv_ros_transport_stable import RosPanTilt
import time
import json
import signal
import math
import logging
import os
import uuid
from cctv_fms_bridge import FmsBridge
from cctv_live_overlay import LiveOverlay
from pathlib import Path
from datetime import datetime
from ultralytics import YOLOE

def stop_on_signal(signum, frame):
    raise KeyboardInterrupt

signal.signal(signal.SIGTERM, stop_on_signal)

# ===== Settings =====
PORT = "/dev/ttyUSB0"
BAUD = 115200

PAN_MIN = 10
PAN_MAX = 150
TILT_MIN = 60
TILT_DEFAULT = 130
TILT_MAX = 165

SCAN_MOVE_INTERVAL = 0.15
TRACK_MOVE_INTERVAL = 0.12
LOST_TIME = 3.0
CONF = 0.15
CONFIRM_FRAMES = 3

DEAD_X = 20
DEAD_Y = 20

PAN_RIGHT = "a"
PAN_LEFT = "d"
TILT_UP = "w"
TILT_DOWN = "s"

SAVE_DIR = Path.home() / "ai_cctv" / "events"
SAVE_DIR.mkdir(parents=True, exist_ok=True)

# ===== YOLOE =====
device = 0 if torch.cuda.is_available() else "cpu"

model = YOLOE("yoloe-26s-seg.pt")
names = ["wild pig", "person"]
model.set_classes(names, model.get_text_pe(names))

# ===== ESP32 command =====
def send(cmd):
    return ser.send(cmd)

def tracking_command(ex, ey, pan, tilt, last_axis):
    """Choose one calibrated step; alternate axes when both need correction."""
    pan_key = PAN_RIGHT if ex > 0 else PAN_LEFT
    tilt_key = TILT_DOWN if ey > 0 else TILT_UP
    pan_allowed = pan > PAN_MIN if pan_key == "a" else pan < PAN_MAX
    tilt_allowed = tilt > TILT_MIN if tilt_key == "w" else tilt < TILT_MAX
    pan_needed = abs(ex) > DEAD_X and pan_allowed
    tilt_needed = abs(ey) > DEAD_Y and tilt_allowed
    if pan_needed and (not tilt_needed or last_axis != "pan"):
        return pan_key, "pan"
    if tilt_needed:
        return tilt_key, "tilt"
    return None, last_axis

# ===== Target association =====
def center_distance(a, b):
    return math.hypot(
        a["cx"] - b["cx"],
        a["cy"] - b["cy"]
    )

def associate(target, candidates):
    matches = [
        d for d in candidates
        if d["label"] == target["label"]
        and center_distance(target, d) < 100
    ]

    return min(
        matches,
        key=lambda d: center_distance(target, d),
        default=None
    )

# ===== Detection event =====
def evidence_frame(frame, target, pan, tilt, fps, zone, motor_fault):
    """Keep the original diagnostic overlay on the stored evidence JPEG."""
    output = frame.copy()
    h, w = frame.shape[:2]
    x1, y1, x2, y2 = target["box"]
    cx, cy = target["cx"], target["cy"]
    cv2.rectangle(output, (x1, y1), (x2, y2), (0, 0, 255), 2)
    cv2.putText(output, f'{target["label"]} {target["conf"]:.2f}',
                (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    cv2.circle(output, (cx, cy), 5, (0, 0, 255), -1)
    cv2.line(output, (w // 2, h // 2), (cx, cy), (0, 255, 255), 2)
    cv2.drawMarker(output, (w // 2, h // 2), (0, 255, 0), cv2.MARKER_CROSS, 20, 2)
    ex, ey = cx - w // 2, cy - h // 2
    alignment = "ALIGNED" if abs(ex) <= DEAD_X and abs(ey) <= DEAD_Y else "ALIGNING"
    lines = [
        "MODE: MOTOR FAULT" if motor_fault else "MODE: TRACK",
        f"CMD PAN: {pan}  TILT: {tilt}",
        f"FPS: {fps:.1f}",
        f"ZONE: {zone} deg",
        "ZONE PAUSED",
        f"{alignment}  DX:{ex} DY:{ey}",
    ]
    if motor_fault:
        lines.append("VIDEO ONLY - RESTART REQUIRED")
    for i, text in enumerate(lines):
        cv2.putText(output, text, (10, 25 + i * 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)
    return output


def save_event(target, image, pan, tilt):
    now = datetime.now().astimezone()
    stamp = now.strftime("%Y%m%d_%H%M%S_%f")
    path = SAVE_DIR / f"{stamp}.jpg"

    saved = cv2.imwrite(str(path), image)

    event = {
        "event_id": str(uuid.uuid4()),
        "camera_id": bridge.camera_id if bridge else "CAM-01",
        "event": (
            "WILD_BOAR_DETECTED"
            if target["label"] == "wild pig"
            else "PERSON_DETECTED"
        ),
        "object": target["label"],
        "confidence": round(target["conf"], 3),
        "timestamp": now.isoformat(),
        "pan": pan,
        "tilt": tilt,
        "image": str(path) if saved else None
    }

    if bridge is not None:
        try:
            bridge.record_detection(event, target, (image.shape[1], image.shape[0]), snapshot_path=path if saved else None)
        except Exception:
            logging.exception("FMS outbox save failed; local event retained, operator check required")

    with open(SAVE_DIR / "events.jsonl", "a") as f:
        f.write(json.dumps(event) + "\n")

    print("[EVENT]", json.dumps(event), flush=True)

# ===== Camera =====
cap = cv2.VideoCapture("/dev/video2", cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 30)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

ser = None
motor_fault = None

def stop_motor_control(exc):
    global ser, motor_fault

    motor_fault = str(exc)
    print("[MOTOR FAULT]", motor_fault, flush=True)

    if ser is not None:
        try:
            ser.close()
        except Exception as e:
            print("[STOP ERROR]", e, flush=True)
        finally:
            ser = None

bridge = None
stop_request = os.environ.get('CCTV_STOP_REQUEST')
stop_path = Path(stop_request) if stop_request else None
ready_path = stop_path.with_suffix('.ready') if stop_path else None

try:
    logging.basicConfig(level=logging.INFO)
    bridge = FmsBridge.from_env()
    if bridge is not None:
        print(f"FMS output enabled: CCTV {bridge.camera_id}", flush=True)
    if not cap.isOpened():
        raise RuntimeError("Camera open failed")

    live_overlay = LiveOverlay()
    ser = RosPanTilt()

    pan, tilt = send("c")

    scan_angles = [10, 65, 150]
    scan_index = 0
    scan_since = None
    tilt_down = True
    scan_phase = "MOVE_TO_ZONE"
    remaining = 10.0
    last_move = time.monotonic()
    last_seen = 0

    locked = None
    pending = None
    count = 0
    last_track_axis = "tilt"

    print("AUTO CCTV START")
    print("Q: Exit")

    if ready_path is not None:
        ready_path.touch()
    while True:
        if stop_path is not None and stop_path.exists():
            stop_path.unlink(missing_ok=True)
            break
        if ser is not None:
            try:
                ser.check_health()
            except RuntimeError as exc:
                stop_motor_control(exc)
        start = time.monotonic()

        ret, frame = cap.read()
        if not ret:
            raise RuntimeError("Camera frame failed")

        frame = cv2.rotate(frame, cv2.ROTATE_180)
        h, w = frame.shape[:2]

        result = model.predict(
            frame,
            conf=CONF,
            imgsz=640,
            device=device,
            verbose=False
        )[0]

        candidates = []

        for row in result.boxes.data.cpu().tolist():
            x1, y1, x2, y2, score, cls = row[:6]

            candidates.append({
                "label": names[int(cls)],
                "conf": score,
                "cx": int((x1 + x2) / 2),
                "cy": int((y1 + y2) / 2),
                "box": tuple(map(int, (x1,y1,x2,y2)))
            })

        now = time.monotonic()
        mode = "SCAN"
        target = None
        new_event = False

        # ===== Track one selected object =====
        if locked is not None:
            target = associate(locked, candidates)

            if target is not None:
                locked = target
                last_seen = now
                mode = "TRACK"

            elif now - last_seen < LOST_TIME:
                mode = "HOLD"

            else:
                locked = None
                pending = None
                count = 0

        # ===== Confirm new target =====
        if locked is None:
            if candidates:
                match = (
                    associate(pending, candidates)
                    if pending is not None else None
                )

                if match is not None:
                    pending = match
                    count += 1
                else:
                    pending = max(
                        candidates,
                        key=lambda d: d["conf"]
                    )
                    count = 1

                mode = "CONFIRM"

                if count >= CONFIRM_FRAMES:
                    locked = pending
                    target = locked
                    last_seen = now
                    mode = "TRACK"
                    new_event = True

            else:
                pending = None
                count = 0

        if mode != "SCAN":
            scan_since = None
            remaining = 10.0

        # ===== Servo control =====
        move_interval = TRACK_MOVE_INTERVAL if mode == "TRACK" else SCAN_MOVE_INTERVAL
        if ser is not None and now - last_move >= move_interval:

            cmd = None

            if mode == "TRACK":

                ex = target["cx"] - w // 2
                ey = target["cy"] - h // 2

                cmd, last_track_axis = tracking_command(ex, ey, pan, tilt, last_track_axis)
                # Coarse 5° steps when far from the centre, fine 1° near it.
                if cmd and abs(ex if last_track_axis == "pan" else ey) > 80:
                    cmd = cmd.upper()

            elif mode == "SCAN":
                goal = scan_angles[scan_index]
                if scan_since is None and tilt != TILT_DEFAULT:
                    # Reset to the top of the sweep before moving to a new PAN position.
                    cmd = "s" if tilt < TILT_DEFAULT else "w"
                    scan_phase = "MOVE_TO_ZONE"
                elif pan != goal:
                    cmd = "d" if pan < goal else "a"
                    scan_since = None
                    scan_phase = "MOVE_TO_ZONE"
                    remaining = 10.0
                else:
                    if scan_since is None:
                        scan_since = now
                        tilt_down = True
                    remaining = max(0.0, 10.0 - (now - scan_since))
                    if remaining == 0:
                        scan_index = (scan_index + 1) % len(scan_angles)
                        scan_since = None
                        scan_phase = "MOVE_TO_ZONE"
                        remaining = 10.0
                    else:
                        scan_phase = "SCAN"
                        if tilt >= TILT_MAX:
                            tilt_down = False
                        elif tilt <= TILT_DEFAULT:
                            tilt_down = True
                        cmd = "s" if tilt_down else "w"

            if cmd:
                try:
                    pan, tilt = send(cmd)
                except RuntimeError as exc:
                    stop_motor_control(exc)

            last_move = time.monotonic()

        if new_event:
            # Keep the detailed overlays on the archived evidence frame.
            fps = 1 / max(time.monotonic() - start, 0.001)
            evidence = evidence_frame(frame, target, pan, tilt, fps,
                                      scan_angles[scan_index], motor_fault)
            save_event(target, evidence, pan, tilt)

        live_overlay.draw(frame, mode=mode, pan=pan, tilt=tilt,
                          zone=scan_angles[scan_index], remaining=remaining,
                          moving=scan_phase == "MOVE_TO_ZONE",
                          target=target, motor_fault=motor_fault)

        if bridge is not None:
            bridge.submit_frame(frame)

        cv2.imshow("YOLOE AUTO CCTV", frame)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

except KeyboardInterrupt:
    print("CCTV stopped")

finally:
    if ready_path is not None:
        ready_path.unlink(missing_ok=True)
    cap.release()
    cv2.destroyAllWindows()

    if ser is not None:
        ser.close()

    if bridge is not None:
        bridge.close()

    print("Automatic commands stopped")
