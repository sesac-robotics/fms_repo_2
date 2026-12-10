class Phase:
    def __init__(self, start, startup, measurement):
        self.start, self.startup, self.measurement = start, startup, measurement
        self.ready_at = None
    def ready(self, now):
        if now - self.start >= self.startup:
            raise TimeoutError('Engine readiness deadline')
        self.ready_at = now
    def expired(self, now):
        if self.ready_at is None:
            return now - self.start >= self.startup
        return now - self.ready_at >= self.measurement
