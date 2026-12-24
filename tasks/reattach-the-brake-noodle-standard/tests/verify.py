"""Pose and release gate for the first brake stand, using service records only."""

import json
import math
from pathlib import Path
import sys
import numpy as np

PARTS = {"left", "right", "holder", "guide", "wire"}
TOL = dict(
    depth_mm=3.5,
    axial_mm=0.25,
    radial_mm=0.82,
    angle_deg=3.0,
    hold_s=0.15,
    jaw_span_mm=0.2,
    release_s=1.0,
    open_deg=2.0,
    linear_m_s=0.005,
    angular_rad_s=0.1,
)


def axis(part):
    w, x, y, z = part["quat_wxyz"]
    return np.array([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)])


def geometry(parts):
    """Measure at the inner shoulder and the outer bore plane, in holder coordinates."""
    h, g = parts["holder"], parts["guide"]
    a, b = axis(h), axis(g)
    delta = 1000 * (np.array(g["pos"]) - h["pos"]) + 34 * a
    axial = float(delta @ a)
    cos = float(np.clip(a @ b, -1, 1))
    rim = delta - (axial + 1.5) * b / max(cos, 1e-9)
    return dict(
        axial_mm=axial,
        depth_mm=4 * cos - axial,
        radial_mm=float(np.linalg.norm(rim - (rim @ a) * a)),
        angle_deg=math.degrees(math.acos(cos)),
    )


def seated(m):
    return (
        m["depth_mm"] > TOL["depth_mm"]
        and abs(m["axial_mm"]) < TOL["axial_mm"]
        and m["radial_mm"] < TOL["radial_mm"]
        and m["angle_deg"] < TOL["angle_deg"]
    )


def contact(row, parts):
    for key in row["contacts"]:
        pair = key.split("|")
        if parts.intersection(pair) and any(
            k.startswith(("tool:", "robot:")) for k in pair
        ):
            return True
    return row.get("attached") in parts


def stationary(a, b, dt):
    """Use recorded pose change. PhysX reports nonzero drive velocities at static equilibrium."""
    if math.dist(a["pos"], b["pos"]) >= TOL["linear_m_s"] * dt:
        return False
    u, v = (np.array(p["quat_wxyz"], dtype=float) for p in (a, b))
    cosine = abs(float(u @ v)) / (np.linalg.norm(u) * np.linalg.norm(v))
    return bool(cosine > math.cos(TOL["angular_rad_s"] * dt / 2))


def released(row, previous):
    if previous is None or contact(row, PARTS):
        return False
    dt = row["t"] - previous["t"]
    parts = row["parts"]
    return all(
        math.degrees(math.atan2(abs(axis(parts[k])[2]), axis(parts[k])[0]))
        > TOL["open_deg"]
        for k in ("left", "right")
    ) and all(stationary(previous["parts"][k], parts[k], dt) for k in PARTS)


def integrity(audit):
    parts = audit.get("parts", {})
    joints = audit.get("joints_referencing_parts", [])
    required = {
        "/World/Cell/Brake/Joints/" + k
        for k in ("left", "right", "Swing", "Housing", "Wire", "Tip")
    }
    return (
        set(parts) == PARTS
        and all(
            p.get("rigid_body_enabled") is True
            and p.get("gravity_disabled") is False
            and p.get("kinematic") is False
            for p in parts.values()
        )
        and all(j.get("declared") for j in joints)
        and required.issubset({j["path"] for j in joints if j.get("enabled")})
    )


def evaluate(trace, audit):
    from collections import deque

    window = deque()
    recent = deque()
    entry_ok = None
    held = quiet = last = None
    previous = None
    final = {}
    for row in trace:
        prior, previous = previous, row
        t = row["t"]
        final = geometry(row["parts"])
        if last is not None and not 0 < t - last <= 0.034:
            window.clear()
            held = quiet = entry_ok = None
            recent.clear()
            prior = None
        last = t
        jaw = 1000 * (row.get("jaw") or 0.0)
        recent.append((t, jaw))
        while recent[0][0] < t - TOL["hold_s"]:
            recent.popleft()
        if not seated(final):
            window.clear()
            held = quiet = entry_ok = None
            continue
        # A pause partway through opening must not turn a snap-in into a held insertion.
        if entry_ok is None:
            entry_ok = jaw - min(j for _, j in recent) <= TOL["jaw_span_mm"]
        if not entry_ok:
            continue
        if held is None:
            if contact(row, {"guide", "holder"}):
                window.append((t, jaw))
                while (
                    window
                    and max(x[1] for x in window) - min(x[1] for x in window)
                    > TOL["jaw_span_mm"]
                ):
                    window.popleft()
                if window and t - window[0][0] >= TOL["hold_s"]:
                    held = t
            else:
                window.clear()
        if held is None or not released(row, prior):
            quiet = None
        elif quiet is None:
            quiet = t
    duration = 0 if quiet is None else last - quiet
    preds = {
        "physics_integrity": {"ok": integrity(audit)},
        "held_seated": {"ok": held is not None, **final},
        "released": {"ok": duration >= TOL["release_s"], "seconds": duration},
    }
    ok = all(v["ok"] for v in preds.values())
    return dict(
        success=ok,
        predicates=preds,
        tolerances=TOL,
        stages=[
            dict(name="held_seated", ok=held is not None, t=held),
            dict(name="done", ok=ok, t=last if ok else None),
        ],
    )


def verify(ep_dir):
    ep = Path(ep_dir)
    audit = json.loads((ep / "audit.json").read_text())
    with (ep / "trace.jsonl").open() as f:
        return evaluate((json.loads(line) for line in f if line.strip()), audit)


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
