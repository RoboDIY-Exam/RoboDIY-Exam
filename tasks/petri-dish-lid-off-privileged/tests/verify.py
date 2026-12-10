#!/usr/bin/env python3
"""Verifier of petri-dish-lid-off: judges the recorded live episode from its files, with no learned judge and nothing the
agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: dish_lift_mm (the
dish's lowest point above the mat), dish_tilt_deg, dish_moved_mm, lid_off_mm (the lid's centre from the dish's,
horizontally), lid_low_mm (the lid's lowest point above the bench), lid_freed.

Success = the dish never comes more than 2 mm off its mat AND at the end the lid lies on the bench beside the dish
(its centre at least 60 mm from the dish's centre, its lowest point at most 3 mm above the bench) AND the dish stands
where it stood (moved at most 15 mm, tilted less than 5 deg) AND, for the last >= 1 s, all of this holds, nothing of the
robot or its tool touches the lid or the dish, no vacuum holds either, and both are still AND nothing touched the
floor AND physics integrity (both dynamic with gravity at the end; every joint on them declared).

Stages (in order, each a state of the world): lid freed, lid off the dish, lid on the bench, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"dish_lift_mm": 2.0, "lid_off_mm": 60.0, "lid_low_mm": 3.0, "dish_moved_mm": 15.0, "dish_tilt_deg": 5.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.05}
STAGES = ["lid freed", "lid off the dish", "lid on the bench", "done"]
PARTS = ("dish", "lid")


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the lid or the dish that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        names = k.split("|")
        if ("lid" in names or "dish" in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def placed(row):
    return (float(row.get("lid_off_mm", 0.0)) >= TOL["lid_off_mm"] and float(row.get("lid_low_mm", 1e3)) <= TOL["lid_low_mm"]
            and float(row.get("dish_moved_mm", 1e3)) <= TOL["dish_moved_mm"] and float(row.get("dish_tilt_deg", 90.0)) < TOL["dish_tilt_deg"]
            and float(row.get("dish_lift_mm", 1e3)) <= TOL["dish_lift_mm"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    last = trace[-1]; final = {}
    ml = max(float(r.get("dish_lift_mm", 0.0)) for r in trace)
    final["dish_stays_down"] = {"ok": bool(ml <= TOL["dish_lift_mm"]), "max_dish_lift_mm": round(ml, 2)}
    final["lid_beside_the_dish"] = {"ok": bool(placed(last)), "lid_off_mm": last.get("lid_off_mm"), "lid_low_mm": last.get("lid_low_mm"),
                                    "dish_moved_mm": last.get("dish_moved_mm"), "dish_tilt_deg": last.get("dish_tilt_deg")}
    tch = robot_on(last)
    final["released"] = {"ok": bool(not tch and not last.get("attached")), "tool_contacts": tch, "attached": last.get("attached")}
    final["still"] = {"ok": bool(last.get("_lin", 0) < TOL["still_lin_mps"] and last.get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(last.get("_lin", 0), 5), "ang_rps": round(last.get("_ang", 0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("attached") or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not placed(r):
            hold_ok = False; bad = {"t": r["t"], "placed": placed(r), "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if ("lid" in k.split("|") or "dish" in k.split("|")) and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("lid_freed")), lambda r: float(r.get("lid_off_mm", 0.0)) >= TOL["lid_off_mm"], placed]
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
