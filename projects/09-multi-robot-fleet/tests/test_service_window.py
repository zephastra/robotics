from fleet_core.service_window import ServiceWindow


def test_never_complete_on_wall_time_or_discontinuous_samples():
    s = ServiceWindow(2.)
    for i in range(150):
        assert not s.update(i*20_000_000,0,0)
    assert not s.update(3_000_000_000,.031,0)
    assert not s.update(4_000_000_000,0,0)
    assert not s.update(7_000_000_000,0,0)
    for i in range(150):
        assert not s.update(i*20_000_000,0,0)
    assert s.update(3_000_000_000,0,0)
    assert not s.update(3_010_000_000,0,.051)
    assert not s.update(3_020_000_000,0,float("nan"))
