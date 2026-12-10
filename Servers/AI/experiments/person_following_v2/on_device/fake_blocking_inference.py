"""CPU integration fixture only. Separate process can hold its GIL or exit."""
import os
import time


def infer(job):
    if job.get('exit'):
        os._exit(7)
    end = time.monotonic()+job.get('busy_s',0.)
    while time.monotonic()<end:
        pass
    return job['payload']
