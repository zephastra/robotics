import sys
from pathlib import Path
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import batch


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
