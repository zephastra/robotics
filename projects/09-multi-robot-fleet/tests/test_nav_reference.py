"""Changing the navigation reference must not move a station or shrink a car."""
import math
from pathlib import Path
import pytest
import yaml
from fleet_core.geometry import nav_target, NAV_OFFSET
from fleet_core.legs import charge_exit, cleared_pad, Leg, LegRole


@pytest.mark.parametrize("yaw", [0., 1.1, -math.pi/2, math.pi])
def test_offset_and_physical_corners(yaw):
    x,y,a = nav_target(-5., 2.5, yaw)
    assert (x-NAV_OFFSET*math.cos(a),y-NAV_OFFSET*math.sin(a),a) == pytest.approx((-5.,2.5,yaw))
    path = Path(__file__).resolve().parents[1]/"src/fleet_bringup/config/nav2_params.yaml"
    params = yaml.safe_load(path.read_text())
    assert params["amcl"]["ros__parameters"]["base_frame_id"] == "__NS__/base_footprint"
    path_params = params["controller_server"]["ros__parameters"]["FollowPath"]
    # Slow skid turns consume the lateral budget at the pad. Keep enough
    # speed to steer at 12 cm while preserving the straight-line brake ramp.
    distance = path_params["approach_velocity_scaling_dist"]
    assert path_params["max_linear_vel"] * .12 / distance >= .10
    assert distance >= .30 and path_params["use_collision_detection"]
    for name in ("local_costmap","global_costmap"):
        cost = params[name][name]["ros__parameters"]
        assert cost["robot_base_frame"] == "__NS__/nav_pivot"
        corners = yaml.safe_load(cost["footprint"])
        assert {(round(u+NAV_OFFSET,4),v) for u,v in corners} == {
            (u,v) for u in (-.30,.30) for v in (-.225,.225)}


@pytest.mark.parametrize("x",[-5.,5.])
def test_exit_must_match_the_selected_free_bay(x):
    pad = Leg("pad",1,LegRole.CHARGE_SERVICE,"C",x,-3.8,0.)
    first = charge_exit(pad, waiting=True)
    pin = (first.x,first.y)
    second = charge_exit(pad, [pin])
    assert cleared_pad(pad, pin, True, True, first)
    out = (second.x,second.y)
    assert not cleared_pad(pad, pin, True, True, second)
    assert cleared_pad(pad, out, True, True, second)
    assert charge_exit(pad, [pin,out]) is None
    for k in range(51):
        assert math.dist((x+(second.x-x)*k/50, pad.y+(second.y-pad.y)*k/50),pin) > 1.30
