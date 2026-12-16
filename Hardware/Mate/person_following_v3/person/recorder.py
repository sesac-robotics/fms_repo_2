"""What a person sees: annotated image for the browser view (--view) and the terminal line. Does not affect driving.
CSV + snapshots: run_log.py, only if that file is there (experiments; left out of git)."""
try:
    from run_log import RunLog
except ImportError:
    RunLog = None
KEY_EVENTS = ('lost', 'relock', 'at last', 'search done', 'pursue t', 'nav2 s', 'nav2 f', 'nav2 r', 'nav2 c', 'search b')


class Recorder:
    def __init__(self, a, start):
        self.a, self.start, self.last_print = a, start, 0.
        self.log = RunLog(start) if RunLog else None
        if a.view:
            import viewer
            viewer.start(a.view)
            print(f'live view: http://<pinky-ip>:{a.view}', flush=True)

    def frame(self, now, t0, frame, dets, fsm, lin, ang, reason, seen):
        t, log = now - self.start, self.log
        if log:
            log.row(now, t0, dets, fsm, lin, ang, reason)
        if self.a.view or (log and log.snap_due(now)):
            import cv2
            import numpy as np
            img = frame.copy() if frame is not None else np.zeros((480, 640, 3), np.uint8)  # --fms: no camera; all boxes red, the target green, status on top, box height at the bottom
            for b, col, w in [(d['bbox_xyxy'], (0, 0, 255), 2) for d in dets] + ([(seen, (0, 255, 0), 3)] if seen else []):
                cv2.rectangle(img, (int(b[0] * 640), int(b[1] * 480)), (int(b[2] * 640), int(b[3] * 480)), col, w)
            cv2.putText(img, f'{t:.1f}s {fsm.state} {reason}'[:70], (8, 24), 0, 0.55, (0, 255, 255), 2)
            cv2.putText(img, f'h={(seen[3] - seen[1]):.2f}' if seen else '', (8, 470), 0, 0.6, (0, 255, 0), 2)
            if self.a.view:
                import viewer
                viewer.update(img)
            if log and log.snap_due(now):
                log.snap(now, img)
        if now - self.last_print > 0.5 or reason.startswith(KEY_EVENTS):
            self.last_print = now
            print(f'{t:5.1f}s {fsm.state:6s} people={len(dets)} lin={lin:.3f} ang={ang:+.2f}  {reason}', flush=True)

    def close(self):
        if self.log:
            self.log.close()
