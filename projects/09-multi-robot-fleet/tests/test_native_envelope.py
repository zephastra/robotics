from fleet_evaluation.named_trace import envelope
from fleet_core.geometry import Rect


def check(xs, **kw):
    rows = [dict(mono=1+i*.018, ns=i*18000000, poses=dict(a=[x,0,0])) for i,x in enumerate(xs)]
    return envelope(rows, ["a"], [Rect("pad",-.1,-.1,.1,.1)], **kw)


def test_non_entry_needs_whole_interval():
    assert check([1]*10, start=1.02, end=1.14)["clear"]
    assert not check([1]*10, start=.99, end=1.14)["complete"]
    assert not check([1]*10, start=1.02, end=1.17)["complete"]
    assert not check([1]*10, start=None, end=1.1)["complete"]
    assert not check([1]*10, start=1.02, end=1.02)["complete"]


def test_crossing_and_teleport_not_clear():
    assert not check([.42]*10, start=1.02, end=1.14)["clear"]
    assert not check([-1]*5+[1]*5, start=1.02, end=1.14)["complete"]


def test_loss_clock_and_overlap():
    good = [dict(mono=1+i*.02, ns=i*20000000, poses={"a":[1,0,0],"b":[2,0,0]}) for i in range(11)]
    def assess(data):
        return envelope(data, ["a","b"], [Rect("r",-1,-1,0,0)], 1.01, 1.19)
    assert assess(good)["clear"]
    for field in [dict(ns=0),dict(poses={"a":[1,0,0]}),dict(mono=1),dict(ns=202000000)]:
        assert not assess(good[:6]+[{**good[6],**field}]+good[7:])["complete"]
    assert not assess(good[:2]+good[9:])["complete"]
    for row in good:
        row["poses"]["b"][0]=1.5
    assert not assess(good)["clear"]
    assert assess(good)["overlap"]


def test_sweep_does_not_override_other_evidence():
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
    import batch
    result = dict(native_envelope=dict(clear=True, complete=True, identity_verified=True),
                  checks=[dict(check=k,verdict="NOT_RUN",detail="no robot's footprint overlapped")
                          for k in batch.SAFETY_CHECKS])
    def outcome():
        return batch.safety_from_judgement(result)[0]
    assert outcome() == "UNKNOWN"
    result["checks"].append(dict(check="truth_attribution", verdict="PASS"))
    assert outcome() == "PASS"
    result["checks"].append(dict(check="truth_interrupted", verdict="NOT_RUN"))
    assert outcome() == "UNKNOWN"
    result["checks"][0]["verdict"] = "FAIL"
    assert outcome() == "FAIL"


def test_pause_only_covers_identical_frames_inside_confirmed_interval():
    rows = [dict(mono=1+i*.02, ns=t*20_000_000, poses={"a":[1.,0.,0.]})
            for i,t in enumerate([0,1,2,2,2,3,4])]
    def review(pause):
        return envelope(rows, ["a"], [Rect("r",-1,-1,0,0)], 1.01, 1.11, pause=pause)
    assert not review(None)["complete"]
    assert not review((1.02,1.07))["complete"]
    assert review((1.02,1.10))["paused_frames"] == 2
    assert review((1.02,1.10))["clear"]
    rows[3]["poses"]["a"][0] += .0001
    assert not review((1.02,1.10))["complete"]
    rows[3]["poses"]["a"][0] = 1.
    rows[3]["ns"] -= 1
    assert not review((1.02,1.10))["complete"]


def test_native_finish_requires_a_real_last_frame(tmp_path):
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
    from batch import await_native_end
    p = tmp_path / "native.jsonl"
    assert not await_native_end(p, 10., timeout=0.)
    p.write_text('{"mono": 9.9}\n')
    assert not await_native_end(p, 10., timeout=0.)
    p.write_text('{"mono": 9.9}\n{"mono": 10.01}\n')
    assert await_native_end(p, 10., timeout=0.)
