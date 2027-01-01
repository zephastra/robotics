"""Offline diagnostics only. Never publishes data or decides acceptance.

Use named Gazebo poses between the last issued leg and its failure. A close
pair is a geometric observation and cannot prove that a gate vetoed motion.
Durations are contiguous simulation time. Host times only delimit the leg.
"""
import argparse
import itertools
import json
import math
from pathlib import Path


def _valid(p):
    return p is not None and len(p) == 3 and all(map(math.isfinite, p))


def _runs(samples):
    """Measure consecutive observed states, breaking at missing or stale data."""
    best, current = {}, {}
    prev = None
    for frame, active in samples:
        dt = (frame["ns"] - prev["ns"]) / 1e9 if prev else 0.
        if not (0 < dt <= .1 and 0 < frame["mono"] - prev["mono"] <= .1):
            current = {}
        current = {key: current[key] + dt if key in current else 0. for key in active}
        for key, value in current.items():
            best[key] = max(best.get(key, 0.), value)
        prev = frame
    return {k: round(v, 4) for k, v in best.items()}


def _pairs(frame):
    valid = sorted((r, p) for r, p in frame["poses"].items() if _valid(p))
    return [a + "/" + b for (a, p), (b, q) in itertools.combinations(valid, 2)
            if math.dist(p[:2], q[:2]) <= 1.30]


def _arrival(frames, issue, failure, target):
    robot = issue["data"]["robot"]
    goal = (target["x"], target["y"])
    row = dict(task=issue["subject"], robot=robot, station=issue["data"]["station"],
               sample_count=0, closest_m=None, end_m=None)
    samples = []
    for frame in frames:
        if not issue["mono"] <= frame["mono"] <= failure["mono"]:
            continue
        pose = frame["poses"].get(robot)
        if not _valid(pose):
            samples.append((frame, ()))
            continue
        distance = math.dist(goal, pose[:2])
        angle = abs(math.remainder(pose[2] - target.get("yaw", 0.), math.tau))
        if row["closest_m"] is None or distance < row["closest_m"]:
            row.update(closest_m=distance, closest_abs_yaw_rad=angle)
        row.update(end_m=distance, end_abs_yaw_rad=angle)
        row["sample_count"] += 1
        samples.append((frame, ("pose",) if distance <= .12 and angle <= .16 else ()))
    row["within_pose_bounds_s"] = _runs(samples).get("pose", 0.)
    return row


def diagnose(frames, events, stations):
    active, arrivals = {}, []
    for event in events:
        key, kind = event["subject"], event["kind"]
        if kind == "leg_issued":
            active[key] = event
        elif kind in ("needs_attention", "failed"):
            issue = active.pop(key, None)
            data = event["data"]
            if not issue or "station pose or dwell unverified" not in (
                    data.get("why") or data.get("detail") or ""):
                continue
            target = stations.get(issue["data"].get("station"))
            if target:
                arrivals.append(_arrival(frames, issue, event, target))
    return dict(arrivals=arrivals,
                longest_close_s=_runs((f, _pairs(f)) for f in frames))


def main():
    import yaml
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", nargs="+", type=Path)
    parser.add_argument("--fleet", type=Path,
                        default=Path(__file__).resolve().parents[1] / "config/fleet.yaml")
    args = parser.parse_args()
    stations = yaml.safe_load(args.fleet.read_text())["stations"]
    for path in args.directories:
        with (path / ("native-" + path.name + ".jsonl")).open() as raw:
            frames = list(map(json.loads, raw))
        with (path / "runtime/events.jsonl").open() as events:
            report = diagnose(frames, map(json.loads, events), stations)
        print(json.dumps(dict(case=path.name, **report), sort_keys=True))


if __name__ == "__main__":
    main()
