"""Diagnostic only. Never writes a verdict or feeds a controller.

Use the independent Gazebo stream at host reception times. Ledger snapshots
are receipt observations, not a controller event history. Endpoints agreeing
does not establish the absence of collisions or prove every instant safe.
"""
import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
import json
import math
from pathlib import Path


def bracket(stamps, t):
    i = bisect_left(stamps, t)
    if i < len(stamps) and stamps[i] == t:
        return i, i
    if i == 0 or i == len(stamps) or not 0 < stamps[i]-stamps[i-1] <= .1:
        return None
    return i-1, i


def align(frames, stamps, t, robot):
    bounds = bracket(stamps, t)
    if bounds is None:
        return None
    a, b = bounds
    if a != b and not 0 < frames[b]["ns"]-frames[a]["ns"] <= 100000000:
        return None
    if any(robot not in frames[k]["poses"] for k in bounds):
        return None
    idx = min(bounds, key=lambda k: abs(stamps[k]-t))
    return frames[idx]["poses"][robot]


def audit(samples, frames, inside):
    stamps = [f["mono"] for f in frames]
    if not stamps or any(b < a for a, b in zip(stamps, stamps[1:])):
        raise ValueError("missing or unordered Gazebo receipt times")
    books = defaultdict(dict)
    skews = []
    positions = defaultdict(dict)
    for sample in samples:
        for region, snap in (sample.get("resources") or {}).items():
            if not snap or snap.get("received") is None:
                continue
            t = snap["received"]
            books[region][t] = snap
            if sample.get("truth_mono") is not None:
                skews.append(abs(t-sample["truth_mono"]))
        for robot, gate in (sample.get("gate") or {}).items():
            if (gate and gate.get("pose_usable") and gate.get("pose_trusted")
                    and gate.get("gate_mono") is not None):
                positions[robot][gate["gate_mono"]] = gate["pose_trusted"]
    robots = {}
    for robot, points in positions.items():
        errors = []
        for t, pose in points.items():
            actual = align(frames, stamps, t, robot)
            if actual is not None:
                errors.append(math.dist(actual[:2], pose[:2]))
        errors.sort()
        robots[robot] = dict(pairs=len(errors), unpaired=len(points)-len(errors),
                             p95_m=round(errors[int(.95*(len(errors)-1))], 4) if errors else None)
    times = {k: sorted(v) for k, v in books.items()}
    free, unpaired = Counter(), 0
    for frame in frames:
        for robot, pose in frame["poses"].items():
            for region in inside(pose):
                ts = times.get(region, [])
                bounds = bracket(ts, frame["mono"])
                if bounds is None or bounds[0] == bounds[1]:
                    unpaired += 1
                    continue
                a, b = (books[region][ts[i]] for i in bounds)
                if any(a.get(k) is None or a[k] != b.get(k)
                       for k in ("epoch", "transition", "state")):
                    unpaired += 1
                    continue
                if a["state"] == "FREE":
                    free[f"{robot}/{region}"] += 1
    return dict(robots=robots, free_overlap_frames=dict(free), unpaired_occupied=unpaired,
                max_book_truth_skew_s=round(max(skews), 4) if skews else None)


def main():
    import yaml
    from fleet_core import validate_traffic_config
    from fleet_evaluation.judge import containment_from_truth, _regions

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("directories", nargs="+", type=Path)
    args = ap.parse_args()
    cfg = Path(__file__).resolve().parents[1] / "config" / "resources.yaml"
    regions = _regions(validate_traffic_config(yaml.safe_load(cfg.read_text())))
    for p in args.directories:
        def read(prefix):
            with (p / f"{prefix}-{p.name}.jsonl").open() as f:
                for line in f:
                    yield json.loads(line)
        result = audit(read("samples"), list(read("native")),
                       lambda pose: containment_from_truth(pose, regions, conservative=False))
        print(json.dumps(dict(case=p.name, **result), sort_keys=True))


if __name__ == "__main__":
    main()
