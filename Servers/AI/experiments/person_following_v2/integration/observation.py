"""Lane-local v1 prototype. No observation grants readiness."""
import json
import math
import os
from pathlib import Path
import time


def uint(v):
    return type(v) is int and v >= 0


def finite(v):
    return type(v) in (int, float) and math.isfinite(v)


def parse(payload):
    def pairs(entries):
        result = {}
        for k, v in entries:
            if k in result:
                raise ValueError('duplicate key')
            result[k] = v
        return result
    item = json.loads(payload, object_pairs_hook=pairs)
    required = {'schema_version', 'source', 'source_epoch', 'sequence', 'frame_sequence',
                'capture_clock_id', 'capture_time_ns', 'publish_time_ns', 'target_id',
                'lock_generation', 'status', 'bbox_xyxy', 'confidence'}
    if not isinstance(item, dict) or not required <= item.keys() or item.keys()-required-{'range_m', 'bearing_rad'}:
        raise ValueError('fields')
    for k in ('schema_version', 'source_epoch', 'sequence', 'frame_sequence', 'capture_time_ns', 'publish_time_ns', 'lock_generation'):
        if not uint(item[k]):
            raise ValueError(k)
    if item['schema_version'] != 1 or item['status'] not in ('valid', 'lost', 'invalid'):
        raise ValueError('schema/status')
    for k in ('source', 'capture_clock_id'):
        if not isinstance(item[k], str) or not 0 < len(item[k]) <= 256:
            raise ValueError(k)
    if item['target_id'] is not None and not uint(item['target_id']):
        raise ValueError('target')
    if not finite(item['confidence']) or not 0 <= item['confidence'] <= 1:
        raise ValueError('confidence')
    for k in ('range_m', 'bearing_rad'):
        v = item.get(k)
        if v is not None and (not finite(v) or (k == 'range_m' and v < 0)):
            raise ValueError(k)
    b = item['bbox_xyxy']
    if b is not None and (not isinstance(b, list) or len(b) != 4 or not all(finite(v) and 0 <= v <= 1 for v in b) or b[0] >= b[2] or b[1] >= b[3]):
        raise ValueError('bbox')
    if item['status'] == 'valid' and (b is None or item['target_id'] is None):
        raise ValueError('unlocked valid')
    return item


def reserve_epoch(directory):
    """Persistent per-source reservation ledger; never prune, single writer only."""
    root = Path(directory)
    root.mkdir(parents=True, exist_ok=True)
    epoch = max((int(p.name) for p in root.iterdir() if p.name.isdecimal()), default=-1)+1
    with (root/str(epoch)).open('x') as f:
        f.write('reserved\n')
        f.flush()
        os.fsync(f.fileno())
    fd = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)
    return epoch


class Publisher:
    def __init__(self, source, stale_ns, epoch):
        if not uint(epoch) or not uint(stale_ns) or stale_ns == 0:
            raise ValueError('epoch/stale')
        self.source, self.stale_ns, self.epoch = source, stale_ns, epoch
        self.sequence = 0

    def publish(self, frame_sequence, capture_ns, bbox=None, confidence=0.,
                target_id=None, lock_generation=0, now_ns=None, status='valid'):
        now = time.monotonic_ns() if now_ns is None else now_ns
        if not uint(now) or not uint(capture_ns):
            raise ValueError('timestamp')
        if capture_ns > now or now-capture_ns > self.stale_ns:
            status = 'invalid'
        if (bbox is None or target_id is None) and status == 'valid':
            status = 'lost'
        item = dict(schema_version=1, source=self.source, source_epoch=self.epoch,
            sequence=self.sequence+1, frame_sequence=frame_sequence,
            capture_clock_id='local-monotonic:'+str(self.epoch), capture_time_ns=capture_ns,
            publish_time_ns=now, target_id=target_id, lock_generation=lock_generation,
            status=status, bbox_xyxy=list(bbox) if bbox is not None else None,
            bearing_rad=None, range_m=None, confidence=confidence)
        payload = json.dumps(item, allow_nan=False)
        parse(payload)
        self.sequence += 1
        return payload


class LatestReceiver:
    def __init__(self, stale_ns, source, epoch):
        if not uint(stale_ns) or not stale_ns or not uint(epoch):
            raise ValueError('configuration')
        self.stale_ns, self.source, self.epoch = stale_ns, source, epoch
        self.latest = None
        self.sequence = self.frame_sequence = -1
        self.received_ns = None
        self.connected = True

    def bind(self, epoch):
        """Transport authenticates session and supplies persisted epoch fence."""
        if not uint(epoch) or epoch <= self.epoch:
            raise ValueError('session must advance')
        self.epoch = epoch
        self.sequence = self.frame_sequence = -1
        self.latest = None
        self.received_ns = None
        self.connected = True

    def receive(self, payload, now_ns):
        if not self.connected or not uint(now_ns) or not isinstance(payload, str) or len(payload) > 8192:
            return False
        if self.received_ns is not None and now_ns-self.received_ns > self.stale_ns:
            self.disconnect()
            return False
        try:
            item = parse(payload)
        except (ValueError, TypeError, RecursionError):
            return False
        if (item['source'] != self.source or item['source_epoch'] != self.epoch or
                item['sequence'] <= self.sequence or item['frame_sequence'] <= self.frame_sequence or
                (self.received_ns is not None and now_ns < self.received_ns)):
            return False
        self.sequence, self.frame_sequence = item['sequence'], item['frame_sequence']
        self.latest, self.received_ns = item, now_ns
        return True

    def read(self, now_ns):
        if self.latest is None:
            return None
        item = json.loads(json.dumps(self.latest))
        if not uint(now_ns) or not self.connected or now_ns < self.received_ns or now_ns-self.received_ns > self.stale_ns:
            self.disconnect()
            return None
        item['receive_time_ns'] = self.received_ns
        item['synchronization_uncertainty_ns'] = None
        return item

    def disconnect(self):
        self.connected = False
        self.latest = None
