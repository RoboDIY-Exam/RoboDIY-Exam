"""Judge net turns of both captive nuts, manifold protection and final release."""

import json
import math
import sys
from pathlib import Path


TOL = {
    "first_deg": 90.0,
    "rotation_deg": 360.0,
    "sustained_N": 150.0,
    "samples": 3,
    "hold_s": 1.0,
    "linear_m_s": 0.01,
    "angular_rad_s": 0.10,
}
NAMES = ("union_a", "union_b")
STAGES = ["one union turns 90 degrees", "one full turn", "both unions loosened", "done"]


def yaw(part):
    w, x, y, z = part["quat_wxyz"]
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def contact_stats(row):
    peak, touching = 0.0, False
    for key, values in row["contacts"].items():
        pair = key.split("|")
        if not any(k.startswith(("tool:", "robot:")) for k in pair):
            continue
        if {"guard", "pipe"}.intersection(pair):
            peak = max(peak, float(values["F"]))
            touching = True
        if set(NAMES).intersection(pair):
            touching = True
    return peak, touching


def integrity(audit):
    parts = audit.get("parts", {})
    joints = audit.get("joints_referencing_parts", [])
    paths = {"/World/Cell/Union" + c + "/ThreadJoint" for c in ("A", "B")}
    ok = (
        set(parts) == set(NAMES)
        and all(
            p["rigid_body_enabled"] and not p["gravity_disabled"] and not p["kinematic"]
            for p in parts.values()
        )
        and len(joints) == 2
        and {j["path"] for j in joints} == paths
        and all(j["declared"] and j["enabled"] and j["kind"] == "task_mechanism" for j in joints)
    )
    return {"ok": ok, "parts": parts, "joints": joints}


def verify(ep_dir):
    d = Path(ep_dir)
    spec = json.loads((d / "scene_spec.json").read_text())
    audit = json.loads((d / "audit.json").read_text())
    rows = [json.loads(line) for line in (d / "trace.jsonl").read_text().splitlines() if line.strip()]
    preds = {"physics_integrity": integrity(audit)}
    times = [float(row["t"]) for row in rows]
    complete = len(times) >= 31 and all(0 < b - a < 0.04 for a, b in zip(times, times[1:]))
    preds["record"] = {"ok": complete, "samples": len(times)}
    stage_times = [None] * 4
    progress = dict.fromkeys(NAMES, 0.0)
    prev = {}
    forces, quiet = [], []
    for row in rows:
        parts = row["parts"]
        for name in NAMES:
            angle = yaw(parts[name])
            hand = spec["unions"][name]["thread_hand"]
            sign = 1 if hand == "right" else -1
            # Wrap only successive differences. Reverse motion subtracts from progress.
            progress[name] += sign * ((angle - prev.get(name, angle) + 180.0) % 360.0 - 180.0)
            prev[name] = angle
        high, low = max(progress.values()), min(progress.values())
        for i, passed in enumerate(
            (high >= TOL["first_deg"], high >= TOL["rotation_deg"], low >= TOL["rotation_deg"])
        ):
            if passed and stage_times[i] is None:
                stage_times[i] = row["t"]
        force, touching = contact_stats(row)
        forces.append(force)
        quiet.append(
            not touching
            and all(
                math.hypot(*parts[n]["angvel"]) < TOL["angular_rad_s"]
                and math.hypot(*parts[n]["linvel"]) < TOL["linear_m_s"]
                for n in NAMES
            )
        )
    for n, deg in progress.items():
        preds[n] = {"ok": deg >= TOL["rotation_deg"], "net_loosened_deg": round(deg, 3)}
    peak = max((sorted(forces[i : i + 3])[1] for i in range(len(forces) - 2)), default=0.0)
    preds["manifold"] = {"ok": peak <= TOL["sustained_N"], "peak_median_N": peak}
    count = 0
    for q in reversed(quiet):
        if not q:
            break
        count += 1
    duration = times[-1] - times[-count] if count else 0.0
    preds["released_and_still"] = {
        "ok": duration >= TOL["hold_s"] - 0.0001,
        "duration_s": round(duration, 4),
    }
    success = all(p["ok"] for p in preds.values())
    if success:
        stage_times[-1] = times[-1]
    stages = [{"name": n, "ok": t is not None, "t": t} for n, t in zip(STAGES, stage_times)]
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL}


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=1))
    sys.exit(0 if result["success"] else 1)
