"""CPU-only faults using actual v1 inference output, never motor output."""
import asyncio
import json
from pathlib import Path
import socket
import sys
import time
from push import Latest, Receiver


async def check(path):
    records = [json.loads(x)['message'] for x in (path/'v1_receive.jsonl').read_text().splitlines()]
    q = Latest()
    for item in records:
        q.offer(item)
    a, b = socket.socketpair()
    reader, keepalive = await asyncio.open_connection(sock=a, limit=4096)
    _, writer = await asyncio.open_connection(sock=b, limit=4096)
    receiver = Receiver(records[0]['source'], 'receiver-domain',
                        freshness_s=.05, expected_epoch=records[0]['source_epoch'])
    sender = asyncio.create_task(q.push(writer))
    consumer = asyncio.create_task(receiver.consume(reader))
    await asyncio.sleep(.01)
    assert receiver.latest is not None
    last_sequence = receiver.latest['sequence']
    old = dict(records[-1], source_epoch=records[-1]['source_epoch']-1)
    assert not receiver.accept(old)
    assert not receiver.accept(records[-1])
    start = time.monotonic()
    await consumer
    elapsed = time.monotonic()-start
    assert receiver.latest is None
    sender.cancel()
    try:
        await sender
    except asyncio.CancelledError:
        pass
    writer.transport.abort()
    keepalive.transport.abort()
    result = dict(input_observations=len(records), mailbox_capacity=q.queue.maxsize,
                  burst_replacements=q.replaced, delivered_sequence=last_sequence,
                  idle_expired=True, configured_idle_expiration_ms=50,
                  remaining_idle_wait_observed_ms=elapsed*1000,
                  duplicate_rejected=True, retired_epoch_rejected=True)
    print(json.dumps(result, indent=2))
    (path/'fault_summary.json').write_text(json.dumps(result, indent=2))


if __name__ == '__main__':
    asyncio.run(check(Path(sys.argv[1])))
