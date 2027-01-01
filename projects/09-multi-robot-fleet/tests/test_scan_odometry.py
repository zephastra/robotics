import math
import pytest
from fleet_core.scan_odometry import ScanOdom, fit, relative


def walls(pose, clutter=False):
    x, y, a = pose
    out = []
    for i in range(360):
        u = -math.pi + i*math.tau/359
        c, s = math.cos(u+a), math.sin(u+a)
        X, Y = x+.2*math.cos(a), y+.2*math.sin(a)
        distances = []
        if abs(c) > 1e-6:
            distances.append((math.copysign(7, c)-X)/c)
            for b in [-.1, .1]:
                d = (b-X)/c
                if d > 0 and abs(Y+s*d) > .6:
                    distances.append(d)
        if abs(s) > 1e-6:
            distances.append((math.copysign(5, s)-Y)/s)
        d = min(distances)
        if .12 < d < 12 and not (clutter and 80 < i < 130):
            out.append((.2+d*math.cos(u), d*math.sin(u)))
        elif clutter:
            out.append((.2+math.cos(u), math.sin(u)))
    return out


@pytest.mark.parametrize("p", [(-6.,-2.,0.),(6.,-2.,math.pi),(-1.8,0.,.5),(.1,.1,2.9)])
def test_walls_recover_bias_with_occlusion(p):
    from fleet_core.geometry import wrap_angle
    estimate = fit((p[0]+.08, p[1]-.09, p[2]+.035), walls(p, True))
    assert math.dist(p[:2], estimate[:2]) < .025
    assert abs(wrap_angle(p[2]-estimate[2])) < .006


def test_no_fake_fix_with_one_wall_or_bad_scan():
    assert fit((0.,0.,0.), [(7.,.01*j) for j in range(100)]) is None
    assert fit((0.,0.,0.), [(math.nan, math.inf)]*150) is None
    assert relative((1.,2.,math.pi/2), (1.,3.,math.pi/2)) == pytest.approx((1.,0.,0.))


def test_latency_and_reset():
    s = ScanOdom((-6.,-2.,0.))
    s.step(1., (.05,0.,0.))
    s.step(1.05, (.1,0.,0.))
    assert s.observe(1.,walls((-6.,-2.,0.)))
    assert not s.observe(1.,walls((-6.,-2.,0.)))
    assert s.step(1.10,(.15,0.,0.))[0] == pytest.approx(.10, abs=.018)
    assert not s.observe(.3, walls((-5.,-2.,0.)))
    assert s.step(0.,(0.,0.,0.)) == pytest.approx((0.,0.,0.))
