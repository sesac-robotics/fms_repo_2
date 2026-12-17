"""Apply a source-time expiry before BoT-SORT attempts association."""
from math import inf

from ultralytics.trackers.bot_sort import BOTSORT

TIME_EPSILON = 1e-9


class TimedBoTSORT(BOTSORT):
    def __init__(self, args, hold_seconds):
        super().__init__(args)
        self.max_frames_lost = inf
        self.hold_seconds = hold_seconds
        self.observed_at = {}

    def _keep_recent(self, tracks, cutoff):
        kept = []
        for track in tracks:
            if self.observed_at[track.track_id] >= cutoff:
                kept.append(track)
            else:
                track.mark_removed()
        return kept

    def update_at(self, results, image, timestamp_s):
        # Remove stale active, unconfirmed and lost tracks before they can consume a new detection.
        cutoff = timestamp_s - self.hold_seconds - TIME_EPSILON
        self.tracked_stracks = self._keep_recent(self.tracked_stracks, cutoff)
        self.lost_stracks = self._keep_recent(self.lost_stracks, cutoff)
        rows = super().update(results, image)
        self.observed_at = {
            track.track_id: timestamp_s if track.end_frame == self.frame_id else self.observed_at[track.track_id]
            for track in (*self.tracked_stracks, *self.lost_stracks)
        }
        return rows
