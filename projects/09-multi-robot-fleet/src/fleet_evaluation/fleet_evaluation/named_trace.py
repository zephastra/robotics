"""Stable projection from named Gazebo poses to the historical judge format."""
import math


def named_slots(robots, poses, ns):
    slots = {str(i): poses[r] for i, r in enumerate(robots)
             if r in poses and len(poses[r]) == 3 and all(map(math.isfinite, poses[r]))}
    return slots, {k: ns for k in slots}


def envelope(rows, robots, rects, start, end, *, pause=None):
    """Prove separation throughout the recorded interval, even for stationary cases.

    A centre-to-centre segment is expanded by the circumscribed radius at
    *every* heading, plus a full step of travel at 1 m/s (gate limit .35).
    Rects already include the configured protected-zone margin. An ambiguous
    sweep blocks certification; only actual oriented box overlap is a failure.
    """
    from itertools import combinations
    from fleet_core.geometry import footprint_corners

    def incomplete(reason):
        return dict(complete=False, clear=False, overlap=overlap, reason=reason)

    overlap = None
    if not robots or not rects or start is None or end is None or not start < end:
        return incomplete("missing observation interval or scope")
    previous = None
    radius = math.hypot(.30, .225)
    near, pair, count, distance = False, False, 0, 0.
    paused = 0
    for row in rows:
        t, ns, poses = row["mono"], row["ns"], row["poses"]
        if not math.isfinite(t) or type(ns) is not int:
            return incomplete("invalid timestamp")
        if previous is None and t < start and not all(r in poses for r in robots):
            continue
        if any(r not in poses or len(poses[r]) != 3 or not all(map(math.isfinite, poses[r]))
               for r in robots):
            return incomplete("missing or nonfinite model pose")
        if previous is None:
            if t > start:
                return incomplete("late start")
            previous = row
            continue
        dt = (ns-previous["ns"])*1e-9
        if (dt == 0 and pause and pause[0] <= previous["mono"] < t <= pause[1]
                and poses == previous["poses"]):
            # Gazebo republishes the same pose while the world is frozen.
            # This adds no simulated coverage or stopping-time credit.
            paused += 1
            previous = row
            continue
        if not (0 < dt <= .1 and previous["mono"] < t):
            return incomplete("nonmonotonic or discontinuous trace")
        old = previous["poses"]
        for r in robots:
            motion = math.dist(old[r][:2], poses[r][:2])
            if motion > dt + .001:
                return incomplete("implausible displacement")
            distance += motion
            lo = tuple(min(old[r][j], poses[r][j])-radius-dt for j in (0, 1))
            hi = tuple(max(old[r][j], poses[r][j])+radius+dt for j in (0, 1))
            near |= any(rect.overlaps_aabb(lo, hi) for rect in rects)
        for a,b in combinations(robots, 2):
            if math.dist(old[a][:2], old[b][:2]) <= 2*(radius+dt):
                pair = True
                for p in (old, poses):
                    if _intersect(footprint_corners(*p[a], .60, .45),
                                  footprint_corners(*p[b], .60, .45)):
                        overlap = overlap or [a, b, ns]
        count += 1
        previous = row
    if not count or previous["mono"] < end:
        return incomplete("truncated trace")
    return dict(complete=True, clear=not (near or pair), possible_region=near,
                possible_pair=pair, overlap=overlap, steps=count, distance_m=distance,
                paused_frames=paused)


def _intersect(a, b):
    for box in (a, b):
        for p,q in zip(box[:2], box[1:3]):
            dx, dy = q[0]-p[0], q[1]-p[1]
            va = [x*dy-y*dx for x,y in a]
            vb = [x*dy-y*dx for x,y in b]
            if max(va) < min(vb) or max(vb) < min(va):
                return False
    return True


def station_audit(frames, events, stations):
    """Review every ledger transfer against the *preceding* physical dwell."""
    import bisect
    times = [f["mono"] for f in frames]
    report, active = [], {}
    for event in events:
        kind, subject, data = event["kind"], event["subject"], event["data"]
        if kind == "leg_issued":
            active[subject] = event
        if kind not in ("picked", "delivered"):
            continue
        row = dict(task=subject, kind=kind, robot=data.get("robot"), ok=False)
        report.append(row)
        leg = active.pop(subject, {})
        spec = leg.get("data", {})
        target = stations.get(spec.get("station"))
        role = "pick_service-" if kind == "picked" else "drop_service-"
        if (not target or spec.get("robot") != row["robot"]
                or not spec.get("leg", "").startswith(role)):
            continue
        start = bisect.bisect_left(times, leg["mono"])
        stop = bisect.bisect_right(times, event["mono"])
        if stop <= start or stop == len(times):
            continue
        required = 1.0 + (spec.get("service_duration_s") or 2.0)
        row.update(station=spec["station"], required_s=required, rest_s=0.)
        prev = since = None
        for frame in frames[start:stop]:
            ns = frame["ns"]
            p = frame["poses"].get(row["robot"])
            if not p or len(p) != 3 or not all(map(math.isfinite,p)):
                prev = since = None
                continue
            error = math.dist(p[:2], (target["x"],target["y"]))
            yaw = abs(math.remainder(p[2]-target.get("yaw",0.),math.tau))
            row.update(distance_m=error, yaw_rad=yaw)
            if error > .15 or yaw > .20:
                since = None
            elif prev is None:
                since = ns
            else:
                dt = (ns-prev[0])/1e9
                if (since is None or not 0 < dt <= .1
                        or math.dist(p[:2],prev[1][:2]) > dt*.03
                        or abs(math.remainder(p[2]-prev[1][2],math.tau)) > dt*.05):
                    since = ns
            prev = ns,p
        if since is not None:
            row["rest_s"] = (prev[0]-since)/1e9
            row["ok"] = (row["rest_s"] >= required and
                         0 < frames[stop]["ns"]-prev[0] <= 100_000_000)
    return report
