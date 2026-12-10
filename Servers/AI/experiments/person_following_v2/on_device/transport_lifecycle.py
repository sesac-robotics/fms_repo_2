"""Explicit transport end and deadline bridge. Neither grants readiness."""
import json


def terminal_packet(publisher, last_frame_sequence, now_ns, target_id=None, generation=0):
    # Terminal ordering watermark, not a newly captured camera frame.
    payload = publisher.publish(last_frame_sequence+1, now_ns, target_id=target_id,
                                lock_generation=generation, now_ns=now_ns, status='invalid')
    item = json.loads(payload)
    item['capture_clock_id'] = 'local-monotonic-terminal-event'
    return json.dumps(item, allow_nan=False)


def finish(publisher, last_frame_sequence, now_ns, send, disconnect,
           target_id=None, generation=0):
    """Emit explicit final invalidation; clear downstream even if send fails."""
    try:
        send(terminal_packet(publisher,last_frame_sequence,now_ns,target_id,generation))
    finally:
        disconnect()


class ControllerTransport:
    """Wrap a controller/receiver with disconnect(); wire EOF is out-of-band.

    Caller invokes eof on reader death/process exit and poll on every control tick.
    A final wire packet is optional for correctness. Receiver deadline is local
    monotonic arrival liveness only, never an assertion of sensor freshness.
    """
    def __init__(self, controller, deadline_ns):
        if type(deadline_ns) is not int or deadline_ns <= 0:
            raise ValueError('positive transport deadline required')
        self.controller, self.deadline_ns = controller, deadline_ns
        self.last_receive_ns = None
        self.ended = False

    def received(self, now_ns):
        if self.ended or type(now_ns) is not int or now_ns < 0:
            return False
        if self.last_receive_ns is not None and (now_ns < self.last_receive_ns or
                now_ns-self.last_receive_ns > self.deadline_ns):
            self.eof()
            return False
        self.last_receive_ns = now_ns
        return True

    def eof(self):
        self.ended = True
        self.controller.disconnect()

    def poll(self, now_ns):
        if (type(now_ns) is not int or now_ns < 0 or self.last_receive_ns is None or
                now_ns < self.last_receive_ns or now_ns-self.last_receive_ns > self.deadline_ns):
            self.eof()
        return not self.ended
