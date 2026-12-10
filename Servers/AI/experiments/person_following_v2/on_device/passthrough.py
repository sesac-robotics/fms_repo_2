"""No inference or mutable model state; forward an already-produced v1 packet."""
def infer(job):
    return job['payload']
