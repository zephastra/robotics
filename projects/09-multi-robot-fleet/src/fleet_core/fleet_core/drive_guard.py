"""Wall-clock cutout downstream of the gate. Never generates motion."""
import math


class DriveGuard:
    def __init__(self, require_fleet=True):
        self.required = {"adapter": 3., "dispatch": 3.} if require_fleet else {}
        self.seen = {}
        self.last = None
        self.value = (0., 0.)

    def health(self, source, now, allowed=True):
        if allowed:
            self.seen[source] = now
        else:
            self.seen.pop(source, None)
            self.last = None

    def ready(self, now):
        return all(k in self.seen and 0 <= now-self.seen[k] <= limit
                   for k,limit in self.required.items())

    def command(self, now, linear, angular):
        self.last = None
        if self.ready(now) and math.isfinite(linear) and math.isfinite(angular):
            self.last = now
            self.value = linear, angular

    def output(self, now):
        if self.last is None or not self.ready(now) or not 0 <= now-self.last <= .30:
            self.last = None
            return 0., 0.
        return self.value
