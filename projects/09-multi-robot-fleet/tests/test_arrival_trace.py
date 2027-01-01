import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from audit_arrivals import diagnose


def frames():
    return [dict(mono=10+i*.05, ns=i*50_000_000,
                 poses={"a":[5.1, 1., math.pi/2] if i < 10 else [5.11,1.,math.tau-.02],
                        "b":[6.1,1.,0.]}) for i in range(51)]


def events():
    return [dict(kind="leg_issued", mono=10., subject="t", data=dict(
                leg="to_drop-2", robot="a", station="X")),
            dict(kind="needs_attention", mono=12.5, subject="t",
                 data=dict(why="to_drop-2: station pose or dwell unverified"))]


def run(f=None, e=None):
    return diagnose(frames() if f is None else f, events() if e is None else e,
                    {"X":dict(x=5., y=1.)})


def test_heading_matters_and_evidence_stays_offline():
    d = run()
    a, = d["arrivals"]
    assert a["closest_m"] == pytest.approx(.1)
    assert a["closest_abs_yaw_rad"] == pytest.approx(math.pi/2)
    assert a["end_m"] == pytest.approx(.11)
    assert a["end_abs_yaw_rad"] == pytest.approx(.02)
    assert a["within_pose_bounds_s"] == pytest.approx(2.)
    assert d["longest_close_s"]["a/b"] == pytest.approx(2.5)
    assert "safety_outcome" not in d
    far = frames()
    for f in far[10:]:
        f["poses"]["a"][0] = 5.14
    assert run(far)["arrivals"][0]["within_pose_bounds_s"] == 0.


def test_missing_robot_or_time_jump_breaks_a_run():
    for change in [dict(poses={}),dict(ns=0),dict(mono=12.)]:
        f = frames()
        f[25].update(change)
        d = run(f)
        assert d["longest_close_s"]["a/b"] == pytest.approx(1.2)
        assert d["arrivals"][0]["within_pose_bounds_s"] == pytest.approx(1.2)
    assert run(f=[])["arrivals"][0]["sample_count"] == 0


def test_last_leg_only_and_wrong_task_excluded():
    e = events()
    e.insert(1, dict(e[0], mono=11.))
    assert run(e=e)["arrivals"][0]["sample_count"] == 31
    e[-1]["subject"] = "another"
    assert not run(e=e)["arrivals"]
    e[-1]["subject"] = "t"
    e[-1]["data"] = {"why":"stage_release failed"}
    assert not run(e=e)["arrivals"]
