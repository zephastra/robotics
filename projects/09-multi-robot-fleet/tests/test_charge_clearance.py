from fleet_core.legs import charge_exit, cleared_pad, Leg, LegRole
import math


def test_west_and_east_egress_are_outside_staging_and_passage():
    for x in (-5.,5.):
        pad = Leg("charge",1,LegRole.CHARGE_SERVICE,"C",x,-3.8,0.)
        leg = charge_exit(pad)
        assert leg and leg.index == 2 and leg.role is LegRole.EXIT_CHARGER
        assert leg.x*x > 0 and 3.10 <= abs(leg.x) <= 3.45
        assert abs(leg.y+3.8) < .01
        assert cleared_pad(pad,(leg.x,leg.y),True,True)
        assert not cleared_pad(pad,(x,-3.8),True,True)
        assert not cleared_pad(pad,(x-1.,-3.8),True,True)
        assert not cleared_pad(pad,(leg.x,leg.y),False,True)
        assert not cleared_pad(pad,(leg.x,leg.y),True,False)
        assert not cleared_pad(pad,(math.nan,leg.y),True,True)
        assert not cleared_pad(pad,(-leg.x,leg.y),True,True)
    assert not charge_exit(Leg("charge",0,LegRole.CHARGE_SERVICE,"C",0.,-3.8,0.))
