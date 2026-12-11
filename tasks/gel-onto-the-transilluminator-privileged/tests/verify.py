#!/usr/bin/env python3
"""Verifier of gel-onto-the-transilluminator: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: gel_in_glass_mm
(how far inside the glass's edges the gel's corners are, the least; < 0 = a corner off the glass), gel_up_mm (its
underside above the glass), gel_tilt_deg, gel_moved_mm (its middle from where it lay), gel_back_mm (its back edge past
the glass's near edge).

Success = at the end the gel lies flat on the transilluminator's glass (all of it on the glass, its underside within
2 mm of the glass, tilted less than 5 deg) AND the gel was never pressed harder than 20 N (the median over any 0.1 s
window of the 30 Hz contact log of the robot's and its tools' contacts on it, all summed) AND, for the last >= 1 s, all
this holds, nothing of the robot or its tool touches the gel, and the gel is still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND
the gel never touched the bench or the floor AND physics integrity (the gel dynamic with gravity at the end; every
joint on it declared).

Stages (in order, each a state of the world): gel loose (moved 2 mm), gel half out (its back edge within 50 mm of the
glass), gel on the glass, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"in_glass_mm": 0.0, "up_mm": 2.0, "tilt_deg": 5.0, "crush_N": 20.0, "force_window_s": 0.1, "loose_mm": 2.0, "half_mm": -50.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["gel loose", "gel half out", "gel on the glass", "done"]


def robot_on(row, names):
    keys, f = [], 0.0
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k); f += ff
    return keys, f


def on_glass(row):
    return bool(float(row.get("gel_in_glass_mm", -1e3)) >= TOL["in_glass_mm"] and abs(float(row.get("gel_up_mm", 1e3))) <= TOL["up_mm"]
                and float(row.get("gel_tilt_deg", 90.0)) < TOL["tilt_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["gel"]["quat_wxyz"]), np.array(r1["parts"]["gel"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["gel"]["pos"]) - np.array(r0["parts"]["gel"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["gel_on_glass"] = {"ok": on_glass(last), "gel_in_glass_mm": last.get("gel_in_glass_mm"), "gel_up_mm": last.get("gel_up_mm"),
                             "gel_tilt_deg": last.get("gel_tilt_deg")}
    fs = [robot_on(r, ("gel",))[1] for r in trace]; n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["gel_not_crushed"] = {"ok": bool(peak <= TOL["crush_N"]), "peak_median_force_N": round(peak, 2)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_, _ = robot_on(r, ("gel",))
        if k_ or not on_glass(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "gel_in_glass_mm": r.get("gel_in_glass_mm")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "gel" in k.split("|") and ("floor" in k or "bench" in k) and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("gel_moved_mm", 0.0)) >= TOL["loose_mm"], lambda r: float(r.get("gel_back_mm", -1e3)) >= TOL["half_mm"], on_glass]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
