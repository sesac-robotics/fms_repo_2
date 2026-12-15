"""Bounded UDP transport for a JPEG and its per-frame metadata.

This is a dedicated protocol/port; it does not change the team's camera header.
"""
import hashlib
import json
import math
import struct
import time
import uuid
from collections import Counter, OrderedDict

MAGIC = b'FSV1'
HEADER = struct.Struct('!4s16sQHHII')  # magic, stream UUID, frame, part, count, total, metadata length
PAYLOAD = 1200
MAX_FRAME = 2 * 1024 * 1024
MAX_META = 4096
MAX_PARTS = math.ceil((MAX_FRAME + MAX_META) / (PAYLOAD - HEADER.size))


def packetize(jpeg, metadata):
    jpeg = bytes(jpeg)
    meta = dict(metadata)
    stream = uuid.UUID(str(meta['stream_id']))
    fid = int(meta['frame_id'])
    if fid < 0 or fid >= 2**64 or not jpeg or len(jpeg) > MAX_FRAME:
        raise ValueError('invalid frame')
    meta['stream_id'] = str(stream)
    meta['frame_id'] = fid
    meta['jpeg_sha256'] = hashlib.sha256(jpeg).hexdigest()
    encoded = json.dumps(meta, ensure_ascii=False, allow_nan=False, separators=(',', ':')).encode()
    if not encoded or len(encoded) > MAX_META:
        raise ValueError('invalid metadata size')
    body = encoded + jpeg
    size = PAYLOAD - HEADER.size
    count = math.ceil(len(body) / size)
    for i in range(count):
        yield HEADER.pack(MAGIC, stream.bytes, fid, i, count, len(body), len(encoded)) + body[i*size:(i+1)*size]


class Reassembler:
    def __init__(self, timeout=0.3, max_pending=64, clock=time.monotonic):
        self.timeout, self.max_pending, self.clock = timeout, max_pending, clock
        self.pending = OrderedDict()
        self.latest = OrderedDict()
        self.stats = Counter()

    def expire(self):
        now = self.clock()
        for key, part in list(self.pending.items()):
            if now - part['time'] > self.timeout:
                del self.pending[key]
                self.stats['expired'] += 1

    def feed(self, packet):
        self.expire()
        self.stats['packets'] += 1
        if len(packet) <= HEADER.size or len(packet) > PAYLOAD:
            self.stats['invalid'] += 1; return None
        magic, sid, fid, idx, count, total, meta_len = HEADER.unpack_from(packet)
        chunk_size = PAYLOAD - HEADER.size
        if (magic != MAGIC or count < 1 or count > MAX_PARTS or idx >= count or
            meta_len < 1 or meta_len > MAX_META or total <= meta_len or total > MAX_FRAME + MAX_META or
            count != math.ceil(total / chunk_size) or
            len(packet) - HEADER.size != min(chunk_size, total - idx * chunk_size)):
            self.stats['invalid'] += 1; return None
        key = (sid, fid)
        if fid <= self.latest.get(sid, -1):
            self.stats['late'] += 1; return None
        part = self.pending.get(key)
        if part is None:
            if len(self.pending) >= self.max_pending:
                self.pending.popitem(last=False); self.stats['evicted'] += 1
            part = {'time': self.clock(), 'count': count, 'total': total, 'meta': meta_len, 'chunks': {}}
            self.pending[key] = part
        if (part['count'], part['total'], part['meta']) != (count, total, meta_len):
            self.stats['invalid'] += 1; return None
        chunk = packet[HEADER.size:]
        if idx in part['chunks']:
            if part['chunks'][idx] != chunk:
                del self.pending[key]; self.stats['invalid'] += 1
            else: self.stats['duplicate'] += 1
            return None
        part['chunks'][idx] = chunk
        if len(part['chunks']) != count: return None
        del self.pending[key]
        body = b''.join(part['chunks'][i] for i in range(count))
        try:
            meta = json.loads(body[:meta_len])
            image = body[meta_len:]
            if (not isinstance(meta, dict) or meta.get('stream_id') != str(uuid.UUID(bytes=sid)) or
                meta.get('frame_id') != fid or meta.get('jpeg_sha256') != hashlib.sha256(image).hexdigest()):
                raise ValueError('metadata or digest mismatch')
        except (ValueError, UnicodeError, TypeError):
            self.stats['invalid'] += 1; return None
        self.latest[sid] = fid
        self.latest.move_to_end(sid)
        if len(self.latest) > self.max_pending: self.latest.popitem(last=False)
        self.stats['frames'] += 1
        return meta, image
