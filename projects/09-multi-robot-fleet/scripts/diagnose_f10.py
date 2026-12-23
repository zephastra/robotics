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


def main(directory):
    import yaml
    from fleet_core import validate_traffic_config
    from fleet_evaluation.judge import (attribute_truth, containment_from_truth,
                                        load_spawns, _regions)
    root = Path(__file__).resolve().parents[1]
    cfg = validate_traffic_config(yaml.safe_load((root / "config/resources.yaml").read_text()))
    regions = _regions(cfg)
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
