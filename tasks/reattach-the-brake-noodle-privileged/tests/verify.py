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
    radial_mm=0.95,
    angle_deg=3.0,
    contact_N=0.05,
    release_s=1.0,
    open_deg=2.0,
    linear_m_s=0.005,
    angular_rad_s=0.1,
)


def local_x(quat_wxyz):
    w, x, y, z = quat_wxyz
    return np.array([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)])


def axis(part):
    return local_x(part["quat_wxyz"])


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
    for key, report in row["contacts"].items():
        # PhysX also reports nearby pairs with zero load.
        if report["F"] <= TOL["contact_N"]:
            continue
        pair = key.split("|")
        if parts.intersection(pair) and any(
            k.startswith(("tool:", "robot:")) for k in pair
        ):
            return True
    return row.get("attached") in parts


def stationary(a, b, dt, *, wire=False):
    """Use recorded pose change. PhysX reports nonzero drive velocities at static equilibrium."""
    if math.dist(a["pos"], b["pos"]) >= TOL["linear_m_s"] * dt:
        return False
    u, v = (np.array(p["quat_wxyz"], dtype=float) for p in (a, b))
    if wire:
        # Both joints lie on the capsule's local X axis. Spin leaves its shape
        # and endpoints fixed. Measure the turn of the directed axis instead.
        nu, nv = np.linalg.norm(u), np.linalg.norm(v)
        if not (nu > 0 and nv > 0):
            return False
        x, y = local_x(u / nu), local_x(v / nv)
        angle = math.atan2(np.linalg.norm(np.cross(x, y)), x @ y)
        return angle < TOL["angular_rad_s"] * dt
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
    ) and all(
        stationary(previous["parts"][k], parts[k], dt, wire=k == "wire") for k in PARTS
    )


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
    """Grade the final seated interval, including spring-assisted seating on release."""
    previous = seat_start = quiet_start = None
    final = {}
    for row in trace:
        t = row["t"]
        if previous is not None and not 0 < t - previous["t"] <= 0.034:
            previous = seat_start = quiet_start = None

        final = geometry(row["parts"])
        if not seated(final):
            seat_start = quiet_start = None
        else:
            if seat_start is None:
                seat_start = t
            if not released(row, previous):
                quiet_start = None
            elif quiet_start is None:
                quiet_start = t
        previous = row

    duration = 0 if quiet_start is None else previous["t"] - quiet_start
    preds = {
        "physics_integrity": {"ok": integrity(audit)},
        "seated": {"ok": seat_start is not None, **final},
        "released": {"ok": duration >= TOL["release_s"], "seconds": duration},
    }
    ok = all(v["ok"] for v in preds.values())
    return dict(
        success=ok,
        predicates=preds,
        tolerances=TOL,
        stages=[
            dict(name="seated", ok=seat_start is not None, t=seat_start),
            dict(name="done", ok=ok, t=previous["t"] if ok else None),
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
