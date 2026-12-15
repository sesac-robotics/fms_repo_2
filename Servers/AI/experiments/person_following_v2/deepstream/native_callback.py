"""Task-owned adapter for post-NvDCF metadata callbacks; no target selection.

Call on the transport event loop with scalar copies from NvDsFrameMeta and
NvDsObjectMeta. Never retain SDK pointers after the pad probe returns.
The caller must provide a verified capture timestamp and its exact clock ID;
buf_pts alone is not a monotonic capture timestamp.
"""
from push import validate


class NativeCallback:
    def __init__(self, mailbox, source, epoch, capture_clock_id):
        self.mailbox, self.source, self.epoch = mailbox, source, epoch
        self.clock_id = capture_clock_id
        self.sequence = 0

    def frame(self, *, frame_sequence, capture_time_ns, publish_time_ns,
              width, height, selected_target_id, lock_generation, records):
        if type(width) is not int or type(height) is not int or min(width, height) <= 0:
            raise ValueError('Invalid frame dimensions')
        # Only caller-owned target lock has selection authority. Prediction-only
        # records cannot establish a current observation.
        matches = [r for r in records if r['track_id'] == selected_target_id
                   and r['detector_associated'] is True]
        record = matches[0] if len(matches) == 1 else None
        box = None
        if record:
            left, top, w, h = record['detector_bbox_ltwh']
            box = [left / width, top / height, (left + w) / width, (top + h) / height]
        observation = dict(schema_version=1, source=self.source, source_epoch=self.epoch,
                           sequence=self.sequence, frame_sequence=frame_sequence,
                           capture_clock_id=self.clock_id, capture_time_ns=capture_time_ns,
                           publish_time_ns=publish_time_ns, target_id=selected_target_id,
                           lock_generation=lock_generation, status='valid' if record else 'lost',
                           bbox_xyxy=box, confidence=record['confidence'] if record else 0.,
                           range_m=None, bearing_rad=None)
        validate(observation)
        self.mailbox.offer(observation)
        self.sequence += 1

    def locked_frame(self, lock, **metadata):
        if lock.retired:
            raise ValueError('Retired operator lock')
        records = metadata.pop('records')
        selected = [dict(r, track_id=lock.target_id) for r in records
                    if r['track_id'] == lock.track_id]
        if not selected:
            lock.retire()
        return self.frame(**metadata, records=selected,
                          selected_target_id=lock.target_id,
                          lock_generation=lock.generation)
