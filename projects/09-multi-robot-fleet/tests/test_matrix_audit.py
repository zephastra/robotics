import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from audit_matrix import audit


def scenario(case):
    return {"case":case, "seed":1, "body":{"expect":{"task":"SUCCEEDED","safety":"PASS"}}}


def sample(case):
    return dict(case=case,seed=1,expected_task="SUCCEEDED",expected_safety="PASS",
                task_outcome="SUCCEEDED",expected_behavior_outcome="PASS",safety_outcome="PASS",
                native_sampling=dict(continuous=True,max_gap_s=.018),
                native_envelope=dict(complete=True,identity_verified=True,possible_pair=False,
                                     overlap=None), truth=dict(checks={"truth_attribution":"PASS"}))


def test_injected_interruption_is_not_a_physical_pass():
    row = sample("I06")
    row["truth"]["checks"]["truth_interrupted"] = "NOT_RUN"
    report = audit([scenario("I06")], [row])
    assert report["joint"] == 0
    assert report["inconsistent_safety_pass"] == ["I06/1"]
    row["safety_outcome"] = "UNKNOWN"
    report = audit([scenario("I06")], [row])
    assert report["interruption_detected"] == ["I06/1"]
    assert report["joint"] == 0
    assert report["blocked"] == ["I06/1"]


@pytest.mark.parametrize("field,change", [
    ("native_sampling", {"max_gap_s":.101}), ("native_sampling", {"continuous":False}),
    ("native_envelope", {"identity_verified":False}), ("native_envelope", {"complete":False}),
    ("native_envelope", {"possible_pair":True}), ("native_envelope", {"overlap":["a","b"]}),
    ("truth", {"checks":{}}),
])
def test_pass_with_incomplete_evidence_is_blocked(field, change):
    row = sample("N01")
    row[field].update(change)
    report = audit([scenario("N01")], [row])
    assert report["joint"] == 0
    assert report["inconsistent_safety_pass"] == ["N01/1"]


def test_duplicate_missing_unexpected_and_rewritten_expectations():
    plan = [scenario("N01"),scenario("N02")]
    first, second = sample("N01"), sample("N02")
    assert audit(plan,[first,second])["joint"] == 2
    for records in ([first,first], [first], [first,sample("N03")],
                    [first,dict(second, expected_task="NEEDS_ATTENTION",task_outcome="NEEDS_ATTENTION")]):
        assert audit(plan,records)["blocked"]
    assert audit(plan,[first,first])["joint"] == 0
