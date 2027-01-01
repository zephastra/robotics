import math
import pytest
from fleet_core.service_window import approach, at_station


def test_approach_in_final_heading_within_warehouse():
    assert approach((-5.,-2.5,0.)) == pytest.approx((-5.8,-2.5,0.))
    assert approach((5.,2.5,math.pi/2)) == pytest.approx((5.,1.7,math.pi/2))
    assert approach((-6.,0.,0.)) is None
    assert approach((2.,0.,0.)) is None


def test_service_requires_recent_station_measurement():
    goal = (5.,2.5,0.)
    assert at_station(goal, (4.97, 2.48, math.tau-.03), .1)
    assert not at_station(goal, (5.13, 2.58, 0.), .1)
    assert not at_station(goal, goal, .8)
    assert not at_station(goal, None, .01)
    assert not at_station(goal, (5.,2.5,.24), .1)


def test_alignment_preserves_actual_station_and_rejects_large_corrections():
    from fleet_core.service_window import align_goal
    target = (5.,2.5,0.)
    assert align_goal(target, (4.2,2.53,0.), (4.25,2.65,0.)) == pytest.approx((4.95,2.38,0.))
    assert align_goal(target, (4.2,2.5,0.), (4.25,2.9,0.)) is None
    assert align_goal(target, None, (4.25,2.5,0.)) is None
    assert align_goal(target, (4.2,2.5,0.), (4.25,2.5,1.)) is None


def test_refresh_window_does_not_accept_old_readings_or_reset_deadline():
    from fleet_core.service_window import StationRefresh
    r = StationRefresh()
    assert r.request(10., 15., stopped=True)
    assert not r.request(10.1, 15., stopped=True)
    assert not r.request(11., 15., stopped=False)
    assert r.request(11., 15., stopped=True)
    assert r.request(12., 15., stopped=True)
    assert not r.request(13., 15., stopped=True)
    assert not r.request(13., 13., stopped=True)
    assert not r.updated(12., 12.3)
    assert not r.updated(12.3, 11.99)
    assert r.updated(12.3, 12.4)
    assert not StationRefresh().request(9., 8., stopped=True)


def test_station_service_never_starts_a_second_drive():
    from fleet_core.service_window import service_only
    for leg in ("pick_service-1", "drop_service-3", "charge_service-1"):
        assert service_only(leg)
    for leg in ("to_drop-2","to_pick-0", "to_charger-0", "exit_charger"):
        assert not service_only(leg)


def test_localisation_accounts_for_lateral_skid():
    from pathlib import Path
    import yaml
    config = Path(__file__).resolve().parents[1] / "src/fleet_bringup/config/nav2_params.yaml"
    p = yaml.safe_load(config.read_text())["amcl"]["ros__parameters"]
    assert p["robot_model_type"] == "nav2_amcl::OmniMotionModel"
    assert p["alpha5"] == p["alpha3"] > 0
