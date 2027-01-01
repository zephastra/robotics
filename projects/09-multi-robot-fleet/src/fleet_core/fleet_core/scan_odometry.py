"""Short-range scan matching for the 009 warehouse, using only wheel and lidar data.

Known line coordinates are the wall faces of the static warehouse map. This
is a local correction, not global relocalisation or an alternative TF owner.
"""
import math
from collections import deque

from .geometry import compose_2d, wrap_angle


def relative(origin, point):
    dx, dy = point[0]-origin[0], point[1]-origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return dx*c+dy*s, dy*c-dx*s, wrap_angle(point[2]-origin[2])


def fit(prior, points):
    """Robust point-to-line least squares; require both normals and yaw leverage."""
    x, y, a = prior
    if not all(map(math.isfinite, prior)):
        return None
    for width in (.32, .16, .08):
        c, s = math.cos(a), math.sin(a)
        nx = ny = sx = sy = xx = xy = rr = rx = ry = 0.
        for u, v in points:
            if not (math.isfinite(u) and math.isfinite(v)):
                continue
            dx, dy = c*u-s*v, s*u+c*v
            X, Y = x+dx, y+dy
            ex = math.copysign(7., X)-X
            ey = math.copysign(5., Y)-Y
            if abs(Y) >= .65 and abs(X) < .55:
                ex = math.copysign(.1, X)-X
            if min(abs(ex), abs(ey)) > width:
                continue
            if abs(ex) < abs(ey):
                nx += 1
                sx -= dy
                xx += ex
                rr += dy*dy
                rx -= dy*ex
            else:
                ny += 1
                sy += dx
                xy += ey
                rr += dx*dx
                ry += dx*ey
        if min(nx, ny) < 10 or nx+ny < 60:
            return None
        det = rr-sx*sx/nx-sy*sy/ny
        if det < 15:
            return None
        turn = (rx+ry-sx*xx/nx-sy*xy/ny)/det
        x += (xx-sx*turn)/nx
        y += (xy-sy*turn)/ny
        a = wrap_angle(a+turn)
    if math.hypot(x-prior[0], y-prior[1]) > .22 or abs(wrap_angle(a-prior[2])) > .09:
        return None
    return x, y, a


class ScanOdom:
    def __init__(self, spawn):
        self.spawn = spawn
        self.history = deque(maxlen=12)
        self.pose = spawn
        self.last_fix = -math.inf

    def step(self, t, raw):
        if self.history and t < self.history[-1][0]:
            self.__init__(self.spawn)
        if self.history:
            delta = relative(self.history[-1][1], raw)
            # Four-wheel skid steering: real turn / wheel turn ~0.90 on
            # recorded arcs. Laser updates correct the remaining slip.
            self.pose = compose_2d(self.pose, (delta[0], delta[1], .90*delta[2]))
        else:
            self.pose = compose_2d(self.spawn, raw)
        self.history.append((t, raw, self.pose))
        return relative(self.spawn, self.pose)

    def observe(self, t, points):
        if not self.history or t <= self.last_fix or not -.08 <= self.history[-1][0]-t <= .30:
            return False
        stamp, _, old = min(self.history, key=lambda row: abs(row[0]-t))
        if abs(t-stamp) > .08:
            return False
        measured = fit(old, points)
        if measured is None:
            return False
        # Apply a delayed correction at its source, then replay the motion
        # since that scan. Never move a model or reset a Nav2 pose.
        self.pose = compose_2d(measured, relative(old, self.pose))
        self.last_fix = t
        return True
