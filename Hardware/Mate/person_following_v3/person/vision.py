"""Camera side: box tests, FOLLOW command, box -> bearing/distance, clothing colour."""
import math

EDGE = 0.02   # frame margin: a box inside it on all sides is a full view


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, m):
    return max(-m, min(m, v))


def full_view(b):
    return all(EDGE < v < 1 - EDGE for v in b)


def iou(a, b):
    inter = max(0., min(a[2], b[2]) - max(a[0], b[0])) * max(0., min(a[3], b[3]) - max(a[1], b[1]))
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.


def same_target(p, b):
    """IoU match, or a near center with similar size (small boxes jump between frames)."""
    ph, h, pw, w = p[3] - p[1], b[3] - b[1], p[2] - p[0], b[2] - b[0]
    return iou(p, b) >= 0.3 or (math.hypot((b[0] + b[2] - p[0] - p[2]) / 2, (b[1] + b[3] - p[1] - p[3]) / 2)
                                < 0.6 * ph and 0.67 < h / ph < 1.5 and 0.67 < w / pw < 1.5)


def command(box, a):
    """FOLLOW: box height -> forward speed, box center -> turn. -> (lin, ang, reason)."""
    x1, y1, x2, y2 = box
    h, err = y2 - y1, (x1 + x2) / 2 - 0.5
    ang = 0. if abs(err) < a.center_deadband else clamp(-a.k_ang * err, a.max_ang)
    gap, head_cut = a.stop_height - h, y1 <= EDGE + 0.01
    if head_cut and (gap <= a.height_deadband or y2 >= 1 - EDGE - 0.01):
        return 0., ang, f'close(head at top) h={h:.2f}'      # visible height is only a lower bound
    if gap <= a.height_deadband:
        return 0., ang, f'arrived h={h:.2f}'
    if abs(err) > 0.25:
        return 0., ang, f'turn_first err={err:+.2f}'
    return min(a.max_lin, a.k_lin * gap), ang, f'approach{"(head cut)" if head_cut else ""} h={h:.2f}'


def box_from(bearing, dist, a):
    """--fms: the AI server's sighting (bearing rad left +, distance m) -> the box this camera would see, so FOLLOW
    runs the same code as with our own YOLO. Centered vertically, never cut (height capped at 0.9)."""
    h = min(0.9, a.person_height * a.fy / (max(dist, 0.01) * 480))
    cx, w = 0.5 - math.tan(bearing) * a.fx / 640, 0.3 * h
    return [cx - w / 2, 0.5 - h / 2, cx + w / 2, 0.5 + h / 2]


def observe(box, a, sensors):
    """Box -> (bearing rad left +, distance m, source, cut). LiDAR only when it agrees with the camera."""
    x1, y1, x2, y2 = box
    bearing, cut = -math.atan(((x1 + x2) / 2 - 0.5) * 640 / a.fx), y1 <= EDGE + 0.01 or y2 >= 1 - EDGE
    d_cam = a.person_height * a.fy / (max(y2 - y1, 0.05) * 480)
    d = None if a.distance_mode == 'camera' else sensors.range_at(bearing)   # photo: a thin card may miss LiDAR
    if d is not None and not cut and 0.7 * d_cam <= d <= 1.3 * d_cam:
        return bearing, d, 'lidar', cut
    if d is not None and cut and 0.3 <= d < d_cam:   # head/feet cut: camera value is only an upper bound
        return bearing, d, 'lidar(cut box)', cut
    return bearing, d_cam, 'camera', cut


def appearance(frame, box):
    """Median Lab colour of upper body and lower body (center 40 % of the width), or None if too small."""
    import cv2
    import numpy as np
    H, W = frame.shape[:2]
    x1, y1, x2, y2 = box[0] * W, box[1] * H, box[2] * W, box[3] * H
    w, h, out = x2 - x1, y2 - y1, []
    for top, bot in ((0.20, 0.45), (0.60, 0.85)):
        crop = frame[int(y1 + top * h):int(y1 + bot * h), int(x1 + 0.3 * w):int(x2 - 0.3 * w)]
        if w < 8 or h < 20 or crop.size == 0:
            return None
        out.append(np.median(cv2.cvtColor(crop, cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(float), axis=0))
    return out


def appearance_dist(ref, sig):
    """Colour difference, brightness half-weighted. Same person ~4-10, other things 25+."""
    if ref is None or sig is None:
        return 99.
    return sum(math.sqrt((0.5 * (r[0] - s[0])) ** 2 + (r[1] - s[1]) ** 2 + (r[2] - s[2]) ** 2)
               for r, s in zip(ref, sig)) / 2
