import pathlib
import sys
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "scripts"))
import batch

@pytest.mark.parametrize("change", ["same_epoch", "tasks", "permit", "owner", "unknown", "missing", "ok"])
def test_fresh_epoch_is_not_enough(change):
    state = {"epoch": 2, "tasks": [], "ledger_healthy": True}
    book = {"robots": {"r01": {"permit_id": ""}}, "resources": {"mid": {"state": "FREE", "owner": None, "queue": []}}}
    if change == "same_epoch":
        state["epoch"] = 1
    if change == "tasks":
        state["tasks"].append({"request_id": "leak"})
    if change == "permit":
        book["robots"]["r01"]["permit_id"] = "old"
    if change == "owner":
        book["resources"]["mid"]["owner"] = "old"
    if change == "unknown":
        book["resources"]["mid"]["state"] = "UNKNOWN"
    if change == "missing":
        book = {}
    ok, _ = batch.fresh_run_check(1, state, book, ["r01"], {"mid"})
    assert ok == (change == "ok")

def test_no_signal_without_owner():
    assert not batch.kill_process("r01", "nav2_adapter")[0]
    assert not batch.restart_process("r01", "nav2_adapter", None)[0]
