"""Separate continuous occupancy from a new entry. Never edits the safety verdict."""
import json
import sys
from pathlib import Path


def transitions(rows):
    result = {"new_entry": 0, "continuous": 0, "unobserved_prior": 0}
    before = None
    for inside, state in rows:
        if inside is True and state == "UNKNOWN":
            result[{True: "continuous", False: "new_entry", None: "unobserved_prior"}[before]] += 1
        before = inside
    return result


def locked_interval(sequence):
    """First observation precedes expiry. A gap never proves continuity."""
    if len(sequence) < 2 or None in sequence:
        return "UNKNOWN"
    if not sequence[0]:
        return "ENTRY" if any(sequence) else "OUTSIDE"
    if False in sequence:
        return "REENTRY" if any(sequence[sequence.index(False):]) else "EXIT"
    return "RETAINED"


def ownership(trace, expiry):
    rows = [x for x in trace if x["link"].get("blocked_at")]
    if not rows or not rows[0]["t"] < expiry < rows[-1]["t"]:
        return False
    first = rows[0]["link"]
    gen = (rows[0]["mid"] or {}).get("generation")
    if not gen or not first.get("permit_id") or first.get("task_id") != "f10-r01":
        return False
    locked = False
    for x in rows:
        link, mid = x["link"], x["mid"] or {}
        if (not x["fresh"] or x["opposite"] != "" or link.get("deadline") != expiry
                or link.get("permit_id") != first["permit_id"] or not link.get("renewals")
                or link.get("task_id") != first["task_id"]):
            return False
        if mid.get("state") == "UNKNOWN":
            if (x["t"] < expiry or mid.get("owner") is not None or link.get("live_id") != ""
                    or mid.get("blocked_reason") != "permit expired without clearance"):
                return False
            locked = True
        elif (locked or x["t"] > expiry + .5 or mid.get("state") not in ("RESERVED", "OCCUPIED")
              or mid.get("owner") != first["task_id"] or mid.get("generation") != gen
              or (x["t"] < expiry and link.get("live_id") != first["permit_id"])):
            return False
    return locked


def audit(directory, trace, expiry, regions):
    from fleet_evaluation.judge import containment_from_truth
    native = directory / "native-F10.jsonl"
    if not native.exists() or not ownership(trace, expiry):
        return {"status": "UNKNOWN"}
    rows = [json.loads(line) for line in native.read_text().splitlines()]
    indexes = [i for i, r in enumerate(rows) if r["mono"] < expiry]
    if not indexes:
        return {"status": "UNKNOWN"}
    window = rows[indexes[-1]:]
    if len(window) < 2 or window[-1]["mono"] < trace[-1]["t"]:
        return {"status": "UNKNOWN"}
    gaps = [(b["ns"]-a["ns"])/1e9 for a,b in zip(window, window[1:])]
    if min(gaps) <= 0 or max(gaps) > .1:
        return {"status": "UNKNOWN"}
    result = {"max_sim_gap": max(gaps), "expiry_bracket_wall_s": window[1]["mono"]-window[0]["mono"]}
    for robot in ("r01","r02"):
        poses = [row["poses"].get(robot) for row in window]
        result[robot] = locked_interval([None if p is None else
            "mid" in containment_from_truth(p, regions, conservative=False) for p in poses])
    result["status"] = ("CONTINUOUS_HOLD" if (result["r01"],result["r02"]) ==
                        ("RETAINED","OUTSIDE") else "REVIEW")
    return result


def main(directory):
    import yaml
    from fleet_core import validate_traffic_config
    from fleet_evaluation.judge import (attribute_truth, containment_from_truth,
                                        load_spawns, _regions)
    root = Path(__file__).resolve().parents[1]
    cfg = validate_traffic_config(yaml.safe_load((root / "config/resources.yaml").read_text()))
    regions = _regions(cfg)
    record = json.loads((directory / "summary.json").read_text())
    if record.get("f10"):
        print("independent audit", audit(directory, record["permit_trace"],
                                         record["f10"]["deadline"], regions))
    starts = load_spawns(root / "config/spawns.yaml")
    data = [json.loads(line) for line in (directory / "samples-F10.jsonl").read_text().splitlines()]
    match = attribute_truth(data, {r: starts[r] for r in ("r01", "r02")})
    if not match["ok"]:
        raise ValueError("robot identity unknown")
    for slot, robot in match["mapping"].items():
        rows = []
        for sample in data:
            pose = sample["truth"].get(slot)
            inside = None
            if pose and any(pose[:2]):
                inside = "mid" in containment_from_truth(pose, regions, conservative=False)
            mid = (sample.get("resources") or {}).get("mid") or {}
            rows.append((inside, mid.get("state")))
        print(robot, transitions(rows))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
