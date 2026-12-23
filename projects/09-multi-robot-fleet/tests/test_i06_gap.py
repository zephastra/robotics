"""I06 must never turn a recorded prefix into a whole-run safety pass."""
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import batch


@pytest.mark.parametrize("prior,want", [("PASS","UNKNOWN"), ("FAIL","FAIL")])
def test_gap_preserves_violations(prior, want):
    result = {"checks": [{"check": key, "verdict": prior} for key in batch.SAFETY_CHECKS]
              + [{"check": "truth_interrupted", "verdict": "NOT_RUN"}]}
    assert batch.safety_from_judgement(result)[0] == want


@pytest.mark.parametrize("ready,alive", [(False, True), (True, False), (True, True)])
def test_stop_own_collector(tmp_path, ready, alive):
    recorder = batch.TruthRecorder(SimpleNamespace(path=tmp_path), ["r01"], "I06")
    stopped = []
    recorder.proc = SimpleNamespace(poll=lambda: 0 if stopped or not alive else None)
    if ready:
        (tmp_path / "truth-ready-I06").write_text("1")
    def stop():
        stopped.append(True)
        return {"samples": 10, "truth_messages": 9, "stopped_by_signal": 15}
    recorder.stop = stop
    ok, _ = batch.fire_step(None, {"do": {"action":"stop_truth_collector"}},
                            SimpleNamespace(path=tmp_path), recorder=recorder)
    assert ok == bool(stopped) == (ready and alive)
    assert (tmp_path / "truth-gap.json").exists() == ok
