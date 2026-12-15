"""Lane-local persistent JSONL push; invoke offer from the metadata callback.

Epochs must be monotonically increasing integers persisted by the producer.
No observation grants readiness or control authority.
"""
import asyncio
import json
import time
import math
import copy

MAX_LINE = 4096


def validate(item):
    required = set(('schema_version source source_epoch sequence frame_sequence '
                    'capture_clock_id capture_time_ns publish_time_ns target_id '
                    'lock_generation status bbox_xyxy confidence').split())
    if not isinstance(item, dict) or not required <= item.keys() or item.keys() - required - {'bearing_rad', 'range_m'}:
        raise ValueError('Invalid schema fields')
    for key in ('schema_version', 'source_epoch', 'sequence', 'frame_sequence',
                'capture_time_ns', 'publish_time_ns', 'lock_generation'):
        if type(item[key]) is not int or not 0 <= item[key] < 2**64:
            raise ValueError('Invalid integer')
    if item['schema_version'] != 1 or item['status'] not in ('valid', 'lost', 'invalid'):
        raise ValueError('Invalid version/status')
    for key in ('source', 'capture_clock_id'):
        if not isinstance(item[key], str) or not 0 < len(item[key]) <= 256:
            raise ValueError('Invalid identity')
    target = item['target_id']
    if target is not None and not (type(target) is int and 0 <= target < 2**64):
        raise ValueError('Invalid target')
    def number(x):
        return type(x) in (int, float) and math.isfinite(x)
    if not number(item['confidence']) or not 0 <= item['confidence'] <= 1:
        raise ValueError('Invalid confidence')
    for key in ('range_m', 'bearing_rad'):
        value = item.get(key)
        if value is not None and (not number(value) or (value < 0 if key == 'range_m' else abs(value) > math.pi)):
            raise ValueError('Invalid optional measurement')
    box = item['bbox_xyxy']
    if box is not None and (not isinstance(box, list) or len(box) != 4 or
            not all(number(x) and 0 <= x <= 1 for x in box) or
            box[0] >= box[2] or box[1] >= box[3]):
        raise ValueError('Invalid box')
    if item['status'] == 'valid' and (box is None or target is None):
        raise ValueError('Missing valid target')


class Latest:
    def __init__(self):
        self.queue = asyncio.Queue(maxsize=1)
        self.replaced = 0

    def offer(self, observation):
        validate(observation)
        # Call on the owning event loop; foreign callbacks use call_soon_threadsafe.
        if self.queue.full():
            self.queue.get_nowait()
            self.replaced += 1
        encoded = json.dumps(observation, allow_nan=False).encode() + b'\n'
        if len(encoded) > MAX_LINE:
            raise ValueError('Oversized observation')
        self.queue.put_nowait(encoded)

    async def push(self, writer):
        try:
            while True:
                item = await self.queue.get()
                writer.write(item)
                await asyncio.wait_for(writer.drain(), 1.0)
        finally:
            writer.close()


class Receiver:
    def __init__(self, source, clock_id, clock=time.monotonic_ns, freshness_s=0.5, expected_epoch=None):
        self.expected_epoch = expected_epoch
        self.frame_sequence = -1
        if not math.isfinite(freshness_s) or freshness_s <= 0:
            raise ValueError('Invalid freshness interval')
        self.freshness_s = freshness_s
        self.source, self.clock_id, self.clock = source, clock_id, clock
        self.epoch = self.sequence = -1
        self.latest = None

    def invalidate(self):
        self.latest = None

    def accept(self, item):
        validate(item)
        required = ('schema_version source source_epoch sequence frame_sequence '
                    'capture_clock_id capture_time_ns publish_time_ns target_id '
                    'lock_generation status bbox_xyxy confidence').split()
        if any(k not in item for k in required):
            raise ValueError('Missing v1 field')
        epoch, sequence = item['source_epoch'], item['sequence']
        if self.expected_epoch is not None and epoch != self.expected_epoch:
            return False
        if (item['schema_version'] != 1 or item['source'] != self.source
                or type(epoch) is not int or type(sequence) is not int
                or epoch < 0 or sequence < 0
                or item['status'] not in ('valid', 'lost', 'invalid')):
            raise ValueError('Invalid envelope')
        if epoch < self.epoch or (epoch == self.epoch and sequence <= self.sequence):
            return False
        if epoch == self.epoch and item['frame_sequence'] <= self.frame_sequence:
            return False
        bbox = item['bbox_xyxy']
        if item['status'] == 'valid' and (not isinstance(bbox, list) or len(bbox) != 4
                or not all(isinstance(x, (int, float)) and 0 <= x <= 1 for x in bbox)
                or bbox[0] > bbox[2] or bbox[1] > bbox[3]):
            raise ValueError('Invalid normalized bbox')
        now = self.clock()
        same_clock = item['capture_clock_id'] == self.clock_id
        self.epoch, self.sequence = epoch, sequence
        self.frame_sequence = item['frame_sequence']
        self.latest = dict(copy.deepcopy(item), receive_time_ns=now,
                           receive_clock_id=self.clock_id,
                           capture_to_receive_ns=now-item['capture_time_ns'] if same_clock else None,
                           synchronization_uncertainty_ns=0 if same_clock else None)
        return True

    async def consume(self, reader):
        deadline = asyncio.get_running_loop().time() + self.freshness_s
        try:
            while True:
                remaining = deadline - asyncio.get_running_loop().time()
                if remaining <= 0:
                    return
                line = await asyncio.wait_for(reader.readuntil(b'\n'), remaining)
                if len(line) > MAX_LINE:
                    raise ValueError('Oversized observation')
                if not line:
                    break
                if self.accept(json.loads(line)):
                    deadline = asyncio.get_running_loop().time() + self.freshness_s
        except (asyncio.IncompleteReadError, asyncio.TimeoutError):
            return
        finally:
            self.invalidate()
