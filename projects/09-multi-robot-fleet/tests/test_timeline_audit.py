"""Read-only time alignment must never create occupancy evidence."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from audit_timeline import align, bracket, audit


def test_no_extrapolation_no_interpolation_and_no_robot_substitution():
    a = {"mono": 10., "ns": 1, "poses": {"r01": [1, 0, 0]}}
    b = {"mono": 10.08, "ns": 80000001, "poses": {"r01": [2, 0, 0]}}
    assert align([a, b], [10., 10.08], 10.07, "r01") == [2, 0, 0]
    assert align([a, b], [10., 10.08], 10.08, "r02") is None
    assert align([a, b], [10., 10.08], 10.09, "r01") is None
    assert align([a, dict(b, ns=0)], [10., 10.08], 10.04, "r01") is None
    assert bracket([1., 1.2], 1.1) is None
    assert bracket([1., 1.1], .99) is None
    assert bracket([1., 1.05], 1.01) == (0, 1)


def test_late_book_and_stale_pose_never_count_as_a_match():
    frames = [dict(mono=t, ns=i*10000000, poses={"r01": [2., 0., 0.]})
              for i,t in enumerate([1., 1.03, 1.06, 1.09, 1.12])]
    data = [dict(truth_mono=1., gate={"r01": dict(gate_mono=1.04,
                pose_usable=True, pose_trusted=[1., 0., 0.])},
                resources={"mid": dict(received=t, state="FREE", epoch=1, transition=k)})
            for t,k in [(1., 2), (1.05, 2), (1.07, 4), (2., 4)]]
    result = audit(data, frames, lambda pose: ["mid"])
    assert result["robots"]["r01"]["pairs"] == 1
    assert result["robots"]["r01"]["p95_m"] == 1.
    assert result["free_overlap_frames"] == {"r01/mid": 1}
    assert result["unpaired_occupied"] == 4
    assert result["max_book_truth_skew_s"] == 1.
