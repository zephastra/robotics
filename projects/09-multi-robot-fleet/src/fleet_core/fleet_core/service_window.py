"""Station dwell uses simulation timestamps, never the passage of host time."""
import math


def service_only(leg_id):
    """A ledger operation verifies the preceding arrival, never leaves the pad."""
    return leg_id.startswith(("pick_service-", "drop_service-", "charge_service-"))


def approach(goal):
    """Stage before a station, never inside the circulation lane or wall buffer."""
    x,y,a = goal
    xx,yy = x-.8*math.cos(a), y-.8*math.sin(a)
    if 3.7 <= abs(xx) <= 6.25 and abs(yy) <= 4.25:
        return xx,yy,a
    return None


def align_goal(goal, amcl, scan):
    """Express a short straight approach in Nav2's current local map estimate."""
    if not amcl or not scan or not all(map(math.isfinite, (*amcl,*scan,*goal))):
        return None
    if math.dist(amcl[:2], scan[:2]) > .2:
        return None
    angle = math.remainder(amcl[2]-scan[2], math.tau)
    if abs(angle) > .12:
        return None
    c,s = math.cos(angle), math.sin(angle)
    dx,dy = goal[0]-scan[0],goal[1]-scan[1]
    result = (amcl[0]+c*dx-s*dy, amcl[1]+s*dx+c*dy, goal[2]+angle)
    return result if math.dist(result[:2], goal[:2]) <= .2 else None


def at_station(goal, pose, age):
    return (pose is not None and 0 <= age <= .4 and
            math.dist(goal[:2],pose[:2]) <= .12 and
            abs(math.remainder(goal[2]-pose[2],math.tau)) <= .16)


class StationRefresh:
    """Bounded no-motion updates. They can never count as physical dwell."""
    def __init__(self):
        self.last = -math.inf
        self.count = 0

    def request(self, now, deadline, *, stopped):
        if not stopped or now >= deadline or self.count >= 3 or now-self.last < .75:
            return False
        self.last = now
        self.count += 1
        return True

    def updated(self, amcl_wall, scan_wall):
        return self.count > 0 and min(amcl_wall, scan_wall) > self.last


class ServiceWindow:
    def __init__(self, duration):
        if not math.isfinite(duration) or duration < 0:
            raise ValueError("invalid service time")
        self.required = math.ceil((1.0+duration)*1e9)
        self.start = self.prev = None

    def update(self, ns, speed, angular):
        if self.prev is not None and not 0 < ns-self.prev <= 100_000_000:
            self.start = None
        self.prev = ns
        if not (abs(speed) <= .03 and abs(angular) <= .05):
            self.start = None
        elif self.start is None:
            self.start = ns
        return self.start is not None and ns-self.start >= self.required
