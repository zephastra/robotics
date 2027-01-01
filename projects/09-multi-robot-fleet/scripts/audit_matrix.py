"""Cross-check a complete 009 development batch. Never edits recorded verdicts.

Exit zero only means the recorded task, behavior and channel results agree with
the frozen plan and have the minimum native coverage. It is not a release check.
"""
import argparse
from collections import defaultdict
from contextlib import redirect_stdout
import json
import math
from pathlib import Path
import sys

from check_batch_manifest import load_manifest, planned_runs


def _key(item):
    return f"{item['case']}/{item['seed']}"


def _covered(row):
    sampling = row.get("native_sampling") or {}
    envelope = row.get("native_envelope") or {}
    checks = (row.get("truth") or {}).get("checks") or {}
    gap = sampling.get("max_gap_s")
    return (sampling.get("continuous") is True and type(gap) in (int, float)
            and math.isfinite(gap) and 0 < gap <= .1
            and envelope.get("complete") is True and envelope.get("identity_verified") is True
            and envelope.get("possible_pair") is False and "overlap" in envelope
            and envelope["overlap"] is None and checks.get("truth_attribution") == "PASS"
            and "truth_interrupted" not in checks)


def audit(plan, records):
    expected = {_key(r): r["body"].get("expect", {}) for r in plan}
    if len(expected) != len(plan) or not plan:
        raise ValueError("empty or duplicated plan")
    groups = defaultdict(list)
    for row in records:
        groups[_key(row)].append(row)
    blocked = set(groups) - set(expected)
    inconsistent, interrupted = [], []
    joint = 0
    for key, spec in expected.items():
        if len(groups[key]) != 1:
            blocked.add(key)
            continue
        row = groups[key][0]
        task = spec.get("task", "SUCCEEDED")
        safety = row.get("safety_outcome")
        passing = safety == "PASS" and _covered(row)
        if safety == "PASS" and not passing:
            inconsistent.append(key)
        checks = (row.get("truth") or {}).get("checks") or {}
        if safety == "UNKNOWN" and "truth_interrupted" in checks:
            interrupted.append(key)
        if (row.get("task_outcome") == row.get("expected_task") == task
                and row.get("expected_behavior_outcome") == "PASS"
                and row.get("expected_safety") == spec.get("safety") == "PASS"
                and passing):
            joint += 1
        else:
            blocked.add(key)
    return dict(planned=len(plan), recorded=len(records), joint=joint, blocked=sorted(blocked),
                inconsistent_safety_pass=inconsistent, interruption_detected=interrupted)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("summary", type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    with redirect_stdout(sys.stderr):
        plan = planned_runs(load_manifest(root / "config/scenarios/regression_v1.yaml", root))
    if len(plan) != 38 or len({r["case"] for r in plan}) != 30:
        raise SystemExit("unexpected v1 plan size")
    report = audit(plan, json.loads(args.summary.read_text()))
    print(json.dumps(report, indent=2))
    return 4 if report["blocked"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
