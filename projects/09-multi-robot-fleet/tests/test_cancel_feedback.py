"""Exercise the ROS callback bodies without requiring DDS for the core suite."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
ADAPTER = ROOT / "src/fleet_ros/fleet_ros/nav2_adapter_node.py"


def method(name):
    fn = next(n for n in ast.walk(ast.parse(ADAPTER.read_text()))
              if isinstance(n, ast.FunctionDef) and n.name == name)
    scope = dict(CancelResponse=SimpleNamespace(ACCEPT=True, REJECT=False),
                 AT_REST_MPS=.02, AT_REST_WINDOW_S=1.0)
    exec(compile(ast.Module([fn], type_ignores=[]), str(ADAPTER), "exec"), scope)
    return scope[name]


def test_live_leg_accepts_its_cancel_and_stale_one_cannot_cancel_it():
    node = SimpleNamespace(_live_command="active")
    accept = method("_on_cancel")
    for active, cmd, wanted in ((True, "active", True), (False, "active", False),
                                (True, "retired", False)):
        handle = SimpleNamespace(is_active=active, request=SimpleNamespace(command_id=cmd))
        assert accept(node, handle) is wanted
    server = next(n for n in ast.walk(ast.parse(ADAPTER.read_text()))
                  if isinstance(n, ast.Call) and getattr(n.func, "id", "") == "ActionServer")
    assert any(k.arg == "cancel_callback" and getattr(k.value, "attr", "") == "_on_cancel"
               for k in server.keywords)


@pytest.mark.parametrize("linear,angular,fresh", [(.03, 0., True), (0., .06, True), (0., 0., False)])
def test_rest_window_cannot_survive_motion_or_stale_odometry(linear, angular, fresh):
    update = method("_update_rest")
    node = SimpleNamespace(_speed=linear, _ang=angular, _at_rest_since=1.)
    update(node, 2., fresh)
    assert node._at_rest_since is None
    node._speed = node._ang = 0.
    update(node, 3., True)
    update(node, 4., True)
    assert node._at_rest_since == 3.


def test_resume_retries_only_an_ambiguous_timeout(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    import batch
    calls = []
    def control(*args):
        calls.append(args[-1])
        return (False, "Service call timed out") if len(calls) == 1 else (True, "accepted")
    monkeypatch.setattr(batch, "_gz_service", control)
    assert batch.set_world_paused(False)[0]
    assert calls == ["pause: false", "pause: false"]
    monkeypatch.setattr(batch, "_gz_service", lambda *a: (False, "false"))
    assert not batch.set_world_paused(False)[0]


def test_cpu_split_is_opt_in_and_cannot_overlap_or_escape(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    import batch
    pool = set(range(4, 36))
    assert batch.cpu_groups(pool, False) == {}
    with pytest.raises(ValueError):
        batch.cpu_groups({0, 1}, True)
    groups = batch.cpu_groups(pool, True)
    assert len(groups["recorder"]) == 2
    assert len(groups["gazebo"]) == 6
    assert set().union(*groups.values()) == pool
    assert sum(map(len, groups.values())) == len(pool)


def test_wall_gap_is_still_disqualifying_even_when_sim_time_is_dense(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    import batch
    samples = [dict(truth_mono=10+i*.02+(0 if i < 20 else .11),
                    truth={"r01": [0., 0., 0.]},
                    truth_stamp_ns={"r01": 1000000000+i*20000000},
                    gate={"r01": dict(gate_mono=10., reason="PERMIT_EXPIRED",
                                     commanded_linear_mps=0., commanded_angular_radps=0.)})
               for i in range(-2, 80)]
    report = batch.f10_stop(samples, 10., "r01")
    assert report["motion_settled_sim"] and not report["confirmed"]
    assert report["max_arrival_gap_s"] > .1 > report["max_sim_gap_s"]
