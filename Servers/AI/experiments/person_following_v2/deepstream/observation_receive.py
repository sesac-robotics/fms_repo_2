"""One loopback task connection; no readiness/motion authority or reconnect."""
import argparse
import asyncio
import json
from pathlib import Path
from push import Receiver


async def run(args):
    output = Path(args.output)
    output.mkdir(exist_ok=False)
    done = asyncio.Event()
    receiver = Receiver(args.source, 'receiver-linux-monotonic', expected_epoch=args.expected_epoch)
    class Recording(Receiver):
        count = 0
        abort = None
        def accept(self, item):
            accepted = super().accept(item)
            if accepted:
                with (output/'return.jsonl').open('a') as trace:
                    now = self.latest['receive_time_ns']
                    trace.write(json.dumps(dict(message=item, received_ns=now, now_ns=now))+'\n')
                self.count += 1
                if args.disconnect_after and self.count >= args.disconnect_after:
                    self.invalidate()
                    self.abort()
            return accepted
    receiver = Recording(args.source, 'receiver-linux-monotonic', expected_epoch=args.expected_epoch)
    connected = False
    async def consume(reader, writer):
        nonlocal connected
        if connected:
            writer.close()
            return
        connected = True
        receiver.abort = writer.transport.abort
        try:
            if args.pause_ms:
                writer.transport.pause_reading()
                await asyncio.sleep(args.pause_ms/1000)
                writer.transport.resume_reading()
            await receiver.consume(reader)
        except (ConnectionError, OSError):
            pass
        finally:
            writer.close()
            writer.transport.abort()
            done.set()
    # Binding itself verifies the explicit unused port; never evicts another service.
    server = await asyncio.start_server(consume, '127.0.0.1', args.port, limit=4096)
    try:
        await asyncio.wait_for(done.wait(), args.seconds)
    finally:
        server.close()
        await server.wait_closed()
        receiver.invalidate()
        (output/'summary.json').write_text(json.dumps(dict(connected=connected,
                     final_invalidated=receiver.latest is None, motion_authority=False)))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,required=True)
    parser.add_argument('--source',required=True)
    parser.add_argument('--expected-epoch',type=int,required=True)
    parser.add_argument('--output',required=True)
    parser.add_argument('--seconds',type=float,default=15)
    parser.add_argument('--disconnect-after',type=int,default=0)
    parser.add_argument('--pause-ms',type=int,default=0)
    args=parser.parse_args()
    if (args.port==18766 or not 1<=args.port<=65535 or not 0<args.seconds<=30
            or not 0<=args.disconnect_after<=300 or not 0<=args.pause_ms<=2000):
        parser.error('Invalid bounds or forbidden port')
    asyncio.run(run(args))
