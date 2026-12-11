#!/usr/bin/env python3
"""Verifier of uncap-the-crimped-vial: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: cap_lift_mm (how
far it has risen from where it sat on the vial), cap_tilt_deg, beaker_r_mm (its centre from the beaker's axis),
beaker_low_mm (its lowest point above the beaker's floor), cap_freed (latched: the crimp let go), cap_off (latched: it
came off the vial).

Success = the crimp let go AND the cap came off the vial AND at the end it lies in the waste beaker (its centre within
34 mm of the beaker's axis, its lowest point at most 3 mm above the beaker's floor; any side up) AND, for the last
>= 1 s, it lies there still and nothing of the robot or its tool touches it AND physics integrity (the cap dynamic with
gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): crimp freed, off the vial, in the beaker, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"beaker_r_mm": 34.0, "low_mm": [-1.0, 3.0], "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0}
STAGES = ["crimp freed", "off the vial", "in the beaker", "done"]


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the cap that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "cap" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def in_beaker(row):
    lo, hi = TOL["low_mm"]
    return float(row.get("beaker_r_mm", 1e3)) <= TOL["beaker_r_mm"] and lo <= float(row.get("beaker_low_mm", 1e3)) <= hi


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["cap"]["quat_wxyz"]), np.array(r1["parts"]["cap"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["cap"]["pos"]) - np.array(r0["parts"]["cap"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    t_f = next((r["t"] for r in trace if r.get("cap_freed")), None)
    final["freed"] = {"ok": t_f is not None, "t": t_f, "max_lift_mm": round(max(float(r.get("cap_lift_mm", 0.0)) for r in trace), 2)}
    t_o = next((r["t"] for r in trace if r.get("cap_off")), None)
    final["off_the_vial"] = {"ok": t_o is not None, "t": t_o}
    final["in_beaker"] = {"ok": bool(in_beaker(last)), "beaker_r_mm": last.get("beaker_r_mm"), "beaker_low_mm": last.get("beaker_low_mm"),
                          "tilt_deg": last.get("cap_tilt_deg")}
    tch = robot_on(last)
    final["released"] = {"ok": bool(not tch and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(last.get("_lin", 0) < TOL["still_lin_mps"] and last.get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(last.get("_lin", 0), 5), "ang_rps": round(last.get("_ang", 0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("attached") or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not in_beaker(r):
            hold_ok = False; bad = {"t": r["t"], "in_beaker": in_beaker(r), "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("cap_freed")), lambda r: bool(r.get("cap_off")), in_beaker]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
