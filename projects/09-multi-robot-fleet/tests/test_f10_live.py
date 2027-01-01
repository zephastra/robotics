import sys
from pathlib import Path
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import batch


def test_settled_tasks_cannot_shorten_f09_lock_observation():
    assert batch.observing_loss("F09", False, {"fault_mono":2.}, 13.4)
    assert not batch.observing_loss("F09", False, {"fault_mono":2.}, 28.)
    assert not batch.observing_loss("F09", True, {}, 20.)
    assert not batch.observing_loss("F06", False, {"fault_mono":2.}, 13.4)


@pytest.mark.parametrize("times,ok", [([], False), ([0, 100000000], True),
                                      ([0, 100000001], False), ([0, 1, 0], False)])
def test_simulation_gaps(tmp_path, times, ok):
    import json
    path = tmp_path / "stream"
    path.write_text("".join(json.dumps(dict(ns=t, poses=dict(r01=[1,2,0])))+"\n" for t in times))
    assert batch.stream_audit(path, ["r01"])["continuous"] is ok
    assert not batch.stream_audit(path, ["r02"])["continuous"]


def test_relocation_needs_a_real_fleet_result(tmp_path):
    import check_p7_gates as check
    log = tmp_path / "log"
    log.write_text("fleet run: 0\n[PASS] build\n")
    assert check.gate_1(Path(__file__).resolve().parents[1], log)[0] != check.PASS


def test_f03_requires_occupied_exit_and_denied_requests():
    request = dict(robot="r01", direction="west_to_east", granted=False)
    assert batch.f03_denied([request], "BLOCKED")
    assert not batch.f03_denied([], "BLOCKED")
    assert not batch.f03_denied([request], "FREE")
    assert not batch.f03_denied([request, dict(request, granted=True)], "BLOCKED")
    assert not batch.f03_denied([dict(request, direction="east_to_west")], "BLOCKED")


@pytest.mark.parametrize("n,fresh,pose,live,ok", [
    (0, True, [0, 0], True, False),
    (1, False, [0, 0], True, False),
    (1, True, [-3, 0], True, False),
    (1, True, None, True, False),
    (1, True, [0, 0], False, False),
    (1, True, [0, 0], True, True),
])
def test_arm_only_for_real_crossing(n, fresh, pose, live, ok):
    link = dict(renewals=n, valid_pose=pose, live_id="p" if live else "")
    assert batch.can_interrupt(link, fresh) == ok


def test_missing_evidence_never_proves_stop():
    assert not batch.f10_stop([], 10, "0")["confirmed"]


def test_drive_receiver_rejects_stale_and_pre_stop_commands():
    from fleet_core.drive_guard import DriveGuard
    guard = DriveGuard()
    assert guard.output(0) == (0,0)
    guard.health("adapter", 1)
    guard.health("dispatch", 1)
    guard.command(1, .15, -.3)
    assert guard.output(1.1) == (.15,-.3)
    assert guard.output(1.31) == (0,0)
    guard.command(5, .2, 0)
    assert guard.output(5) == (0,0)
    guard.health("adapter", 5.1)
    guard.health("dispatch", 5.2)
    assert guard.output(5.2) == (0,0)
    guard.command(5.3, .1, 0)
    assert guard.output(5.4) == (.1,0)
    guard.health("dispatch", 5.41, False)
    guard.command(5.42, .15, .1)
    assert guard.output(5.43) == (0,0)


def test_continuity_requires_native_trace_and_lock():
    from fleet_evaluation.judge import retained_occupancy
    pad = dict(state="UNKNOWN", owner=None, epoch=1, transition=0)
    blocked = dict(pad, state="BLOCKED", transition=1)
    grant = dict(pad, state="RESERVED", owner="a", holder="r01",
                 generation=1, permit_id="p", deadline=2)
    expired = dict(pad, transition=1, blocked_reason="permit expired without clearance")
    def check(history, initial=False, gaps=False, left=False):
        frames = [dict(ns=i*50000000, mono=i/20, poses={"r01":[0,0,0]})
                  for i in range(61)]
        if gaps:
            del frames[41:44]
        if left:
            frames[48]["poses"]["r01"][0] = 1
        return retained_occupancy([(i+1, True, h) for i,h in enumerate(history)],
                                  frames, "r01", lambda p: p[0] == 0, initial)
    assert check([pad, blocked, blocked], True) == "INITIAL_LOCK"
    assert not check([pad, blocked, blocked])
    assert not check([blocked, dict(pad, state="FREE"), blocked], True)
    assert not check([blocked, grant, blocked], True)
    assert check([grant, expired, expired]) == "EXPIRED_HOLD"
    for bad in (dict(grant, holder="r02"), dict(grant, generation=None),
                dict(grant, deadline=5), dict(grant, permit_id=None)):
        assert not check([bad, expired, expired])
    assert not check([grant, expired, grant])
    assert not check([grant, expired, expired], left=True)
    assert not check([grant, expired, expired], gaps=True)
    assert not check([grant, expired, dict(expired, received=1)])
    assert not check([grant, expired, dict(expired, transition=None)])
    assert not check([grant, expired, pad])
    assert not check([dict(pad, transition=0), dict(blocked, transition=3),
                      dict(blocked, transition=3)], True)
    assert check([dict(pad, transition=0), dict(blocked, transition=1),
                  dict(blocked, transition=1)], True) == "INITIAL_LOCK"


def test_loaded_stop_needs_one_second_of_real_motion_evidence():
    frames = [dict(ns=i*50000000, poses={"r01":[0,0,0]}) for i in range(21)]
    assert batch.stationary_tail(frames, "r01")
    assert not batch.stationary_tail(frames[:-1], "r01")
    assert not batch.stationary_tail(frames, "r02")
    frames[10]["poses"]["r01"][0] = .1
    assert not batch.stationary_tail(frames, "r01")


def test_only_missing_pre_spawn_prefix_is_excluded(tmp_path):
    import json
    path = tmp_path / "stream"
    for missing, ok in [(0, True), (1, False), (3, False)]:
        path.write_text("".join(json.dumps(dict(ns=i*50000000, mono=i,
             poses={} if i==missing else {"r01":[1,2,0]}))+"\n" for i in range(5)))
        assert batch.stream_audit(path, ["r01"], ready=2)["continuous"] is ok


@pytest.mark.parametrize("sequence,expected", [
    ([True, True, True], "RETAINED"),
    ([False, True, True], "ENTRY"),
    ([True, False, True], "REENTRY"),
    ([None, True, True], "UNKNOWN"),
    ([True, None, True], "UNKNOWN"),
    ([True, True, False], "EXIT"),
])
def test_locked_interval(sequence, expected):
    from diagnose_f10 import locked_interval
    assert locked_interval(sequence) == expected


def test_ownership_must_survive_until_expiry():
    from diagnose_f10 import ownership
    import copy
    rows = [dict(t=t, fresh=True, opposite="", link=dict(task_id="f10-r01",
            permit_id="p", live_id="p" if t < 10 else "", blocked_at=9, deadline=10,
            renewals=2), mid=dict(owner="f10-r01" if t < 10 else None,
            state="RESERVED" if t < 10 else "UNKNOWN", generation=1 if t < 10 else None,
            blocked_reason=None if t < 10 else "permit expired without clearance"))
            for t in (9,9.5,10,10.5,11,11.5)]
    assert ownership(rows,10)
    for i,key,value in [(1,"owner","other"), (3,"state","FREE"), (1,"generation",2)]:
        broken = copy.deepcopy(rows)
        broken[i]["mid"][key] = value
        assert not ownership(broken,10)
    assert not ownership(rows[2:],10)


def test_stop_requires_continuous_truth_after_zero():
    rows = [{"truth_mono": 10+i/20, "truth": {"0": [min(i,4)*.01, 0, 0]},
             "truth_stamp_ns": {"0": 1000000000+i*50000000},
             "gate": {"r01": {"gate_mono": 10+i/20, "commanded_linear_mps": 0,
                              "commanded_angular_radps": 0, "reason": "PERMIT_EXPIRED"}}}
            for i in range(-1,41)]
    result = batch.f10_stop(rows, 10, "0")
    assert result["confirmed"] and result["stop_delay_s"] == pytest.approx(.2)
    assert not batch.f10_stop(rows[:10]+rows[15:], 10, "0")["confirmed"]
    stamp = rows[-1].pop("truth_stamp_ns")
    assert not batch.f10_stop(rows, 10, "0")["confirmed"]
    rows[-1]["truth_stamp_ns"] = stamp
    rows[-1]["truth"]["0"][0] += .1
    assert not batch.f10_stop(rows, 10, "0")["confirmed"]


def test_stop_refuses_an_out_of_date_trigger():
    assert not batch.can_interrupt(dict(renewals=1, valid_pose=[0,0], live_id=""), True)


def test_new_entry_and_continuous_occupancy_are_distinct():
    from diagnose_f10 import transitions
    assert transitions([(True, "RESERVED"), (True, "UNKNOWN"), (False, "UNKNOWN"),
                        (True, "UNKNOWN"), (None, None), (True, "UNKNOWN")]) == {
        "continuous": 1, "new_entry": 1, "unobserved_prior": 1}
