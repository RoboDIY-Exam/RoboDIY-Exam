#!/usr/bin/env python3
"""Verifier of lift-the-dewar-lid: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: lid_lift_mm (its
cap's top above the collar's top), off_neck_mm (its middle from the neck's axis), mat_r_mm (from the mat's middle),
mat_up_mm (its plug's underside above the mat), lid_tilt_deg.

Success = at the end the lid stands on the mat (its middle within 60 mm of the mat's middle, its plug's underside within
3 mm of the mat, tilted less than 10 deg) AND, for the last >= 1 s, it stays so, nothing of the robot or its tool
touches it and it is still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND it never touched the bench (outside the mat) or the floor
AND physics integrity (the lid dynamic with gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): seal broken (the lid 2 mm up), lid off the neck (its plug out: 60 mm up),
lid on the mat, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"mat_r_mm": 60.0, "mat_up_mm": 3.0, "tilt_deg": 10.0, "loose_mm": 2.0, "off_mm": 60.0, "still_lin_mps": 0.01,
       "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["seal broken", "lid off the neck", "lid on the mat", "done"]


def robot_on(row):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "lid" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def on_mat(row):
    return bool(float(row.get("mat_r_mm", 1e3)) <= TOL["mat_r_mm"] and abs(float(row.get("mat_up_mm", 1e3))) <= TOL["mat_up_mm"]
                and float(row.get("lid_tilt_deg", 90.0)) < TOL["tilt_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["lid"]["quat_wxyz"]), np.array(r1["parts"]["lid"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["lid"]["pos"]) - np.array(r0["parts"]["lid"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["lid_on_mat"] = {"ok": on_mat(last), "mat_r_mm": last.get("mat_r_mm"), "mat_up_mm": last.get("mat_up_mm"), "tilt_deg": last.get("lid_tilt_deg")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r)
        if k_ or not on_mat(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "mat_r_mm": r.get("mat_r_mm")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "lid" in k.split("|") and ("floor" in k or "bench" in k) and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("lid_lift_mm", 0.0)) >= TOL["loose_mm"], lambda r: float(r.get("lid_lift_mm", 0.0)) >= TOL["off_mm"], on_mat]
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
