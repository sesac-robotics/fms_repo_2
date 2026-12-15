"""Steady camera decisions (009).

2026-12-11 webcam check: the floor mask stayed at 59 % of the image and the model score at 0.82-0.88,
yet the decision went GO 61 / BLOCKED 15 / AVOID 1 in 77 frames. One image row near a box foot had a
floor break just at the 2 cm limit, and a single such row made an obstacle. So:
  * an obstacle needs OBSTACLE_MIN_ROWS split rows in a frame,
  * it appears after OBSTACLE_ON_FRAMES frames in a row and goes away after OBSTACLE_OFF_FRAMES
    (at 7.5 fps: 0.27 s and 0.4 s; at 6 cm/s 1.6 and 2.4 cm; the camera sees the floor from 15 cm),
  * while it is held, the last measurement that showed it is used,
  * going from a stop to moving needs MOVE_CONFIRM_FRAMES frames in a row; stopping is immediate.
"""
from dataclasses import replace

OBSTACLE_MIN_ROWS = 2
OBSTACLE_ON_FRAMES = 2
OBSTACLE_OFF_FRAMES = 3
MOVE_CONFIRM_FRAMES = 2
MOVING = ('GO', 'AVOID', 'PASS', 'NUDGE', 'FUSE')


class CameraStabilizer:
    def __init__(self):
        self.active = False
        self.on = 0
        self.off = 0
        self.held = None          # last measurement with an obstacle
        self.moving_frames = 0
        self.last_state = None

    def measurement(self, m):
        """Filtered measurement for one new camera frame."""
        seen = len(m.splits) >= OBSTACLE_MIN_ROWS
        if seen:
            self.on, self.off, self.held = self.on + 1, 0, m
        else:
            self.on, self.off = 0, self.off + 1
        if not self.active and self.on >= OBSTACLE_ON_FRAMES:
            self.active = True
        elif self.active and self.off >= OBSTACLE_OFF_FRAMES:
            self.active = False
        if not self.active:
            return replace(m, splits=[]) if m.splits else m
        if seen:
            return m
        return self.held   # obstacle held: its last view, for at most OBSTACLE_OFF_FRAMES - 1 frames

    def state(self, state, linear, angular, new_frame):
        """Hold a stop until moving has been decided on MOVE_CONFIRM_FRAMES frames in a row."""
        if state not in MOVING:
            self.moving_frames = 0
            self.last_state = state
            return state, linear, angular, False
        if self.last_state is None or self.last_state in MOVING:
            self.last_state = state
            return state, linear, angular, False
        if new_frame:
            self.moving_frames += 1
        if self.moving_frames >= MOVE_CONFIRM_FRAMES:
            self.last_state = state
            return state, linear, angular, False
        return self.last_state, 0.0, 0.0, True

    def status(self):
        return f'cam_obs={"on" if self.active else "off"}({self.on}/{self.off})'
