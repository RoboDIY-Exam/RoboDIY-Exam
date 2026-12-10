#!/usr/bin/env python3
"""Verifier of stir-bar-from-graduated-cylinder: judges the recorded live episode from its files, with no learned judge
and nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the stir bar is on the tray (its centre inside the tray's inner footprint, its lowest point at most 6 mm above
the tray floor) AND the robot and its tool never pressed on the glass cylinder with more than 25 N (median over any
0.1 s window of the 30 Hz contact log) AND, for the last >= 1 s, the bar is on the tray, released (no robot/tool
contact) and still (|v| < 1 cm/s, |w| < 0.1 rad/s, from finite differences of the logged poses) AND the bar never
touched the bench or the floor AND physics integrity (the bar is dynamic with gravity; no joint references it).

Stages (in order, each a state of the world): bar lifted (10 mm or more above where it lay), bar out of the cylinder
(its centre 5 mm or more above the rim), bar on the tray, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"tray_floor_mm": 6.0, "glass_force_N": 25.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0,
       "contact_N": 0.5, "lifted_mm": 10.0, "above_rim_mm": 5.0}
STAGES = ["bar lifted", "bar out of the cylinder", "bar on the tray", "done"]


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def robot_side(k):
    return "tool:" in k or "robot:" in k


def on_tray(row, spec):
    t = spec["tray"]; b = row["parts"]["bar"]; c = np.array(b["pos"]); Rm = R(b["quat_wxyz"]); L, d = spec["bar"]["length"], spec["bar"]["d"]
    lowest = min((c + Rm @ np.array([sx * L / 2, sy * d / 2, sz * d / 2]))[2] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1))
    tx, ty = t["center_xy"]; ix, iy = t["inner"]
    inside = abs(c[0] - tx) <= ix / 2 and abs(c[1] - ty) <= iy / 2
    dz = (lowest - spec["derived"]["tray_floor_z"]) * 1000
    return {"ok": bool(inside and dz <= TOL["tray_floor_mm"]), "inside_footprint": bool(inside), "lowest_above_tray_floor_mm": round(dz, 2),
            "offset_from_tray_centre_mm": [round((c[0] - tx) * 1000, 1), round((c[1] - ty) * 1000, 1)]}


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):           # stillness from the recorded poses
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["bar"]["quat_wxyz"]), np.array(r1["parts"]["bar"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["bar"]["pos"]) - np.array(r0["parts"]["bar"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    p1 = on_tray(trace[-1], spec)
    fs = []
    for r in trace:
        f = max([v["F"] for k, v in r.get("contacts", {}).items() if robot_side(k) and "cylinder" in k] or [0.0]); fs.append((f, r["t"]))
    med = max([sorted(x[0] for x in fs[i:i + 3])[1] for i in range(len(fs) - 2)] or [0.0])
    p2 = {"ok": bool(med <= TOL["glass_force_N"]), "peak_force_N_0p1s_median": round(med, 2), "raw_single_sample_max_N": round(max(f for f, _ in fs), 2)}
    def rel_still(r):
        touching = [k for k in r.get("contacts", {}) if "bar" in k and robot_side(k)]
        return touching, r.get("_lin", 0.0), r.get("_ang", 0.0)
    tch, lin, ang = rel_still(trace[-1])
    p3 = {"ok": bool(not tch), "tool_contacts": tch}
    p4 = {"ok": bool(lin < TOL["still_lin_mps"] and ang < TOL["still_ang_rps"]), "lin_mps": round(lin, 5), "ang_rps": round(ang, 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        t_, l_, a_ = rel_still(r)
        if t_ or l_ >= TOL["still_lin_mps"] or a_ >= TOL["still_ang_rps"] or not on_tray(r, spec)["ok"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": t_, "lin": round(l_, 4), "ang": round(a_, 4)}; break
    p5 = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    bad_touch = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if "bar" in k and ("floor" in k or "bench" in k) and v["F"] > TOL["contact_N"]})
    zmin = min(r["parts"]["bar"]["pos"][2] for r in trace)
    p6 = {"ok": bool(not bad_touch and zmin > spec["worktop_z"] - 0.02), "contacts": bad_touch, "min_z": round(zmin, 4)}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    p7 = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values()) and all(j.get("declared") and not j.get("enabled") for j in joints),
          "parts": parts, "joints": joints}
    preds = {"bar_on_tray": p1, "glassware_intact": p2, "released": p3, "still": p4, "hold_1s_final": p5, "bar_never_on_bench_or_floor": p6, "physics_integrity": p7}
    success = bool(all(v["ok"] for v in preds.values()))
    z0 = trace[0]["parts"]["bar"]["pos"][2]
    conds = [lambda r: r["parts"]["bar"]["pos"][2] >= z0 + TOL["lifted_mm"] / 1000,
             lambda r: r["parts"]["bar"]["pos"][2] >= spec["cylinder"]["rim_z"] + TOL["above_rim_mm"] / 1000,
             lambda r: on_tray(r, spec)["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
