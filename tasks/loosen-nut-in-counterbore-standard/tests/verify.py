#!/usr/bin/env python3
"""Verifier of loosen-nut-in-counterbore: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: nut_turned_deg
(the nut's turn from rest, + = the loosening way), nut_max_deg.

Success = the nut has turned at least 720 deg (two full turns) the loosening way at some time AND, for the last >= 1 s,
nothing of the robot or its tool touches the nut and it is still (angular speed < 0.1 rad/s) AND physics integrity
(the nut dynamic with gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): nut turning (30 deg the loosening way), one turn (360 deg), loose
(720 deg), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"loose_deg": 720.0, "turning_deg": 30.0, "one_turn_deg": 360.0, "still_ang_rps": 0.10, "hold_s": 1.0}
STAGES = ["nut turning", "one turn", "loose", "done"]
PARTS = ("nut",)


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the nut that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "nut" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["nut"]["quat_wxyz"]), np.array(r1["parts"]["nut"]["quat_wxyz"])
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]
    final = {}
    mx = max(float(r.get("nut_turned_deg", 0.0)) for r in trace)
    final["loosened"] = {"ok": bool(mx >= TOL["loose_deg"]), "max_turned_deg": round(mx, 1), "final_turned_deg": last.get("nut_turned_deg")}
    tch = robot_on(last)
    final["released"] = {"ok": bool(not tch), "tool_contacts": tch}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "ang_rps": r.get("_ang"), "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("nut_turned_deg", 0.0)) >= TOL["turning_deg"],
             lambda r: float(r.get("nut_turned_deg", 0.0)) >= TOL["one_turn_deg"],
             lambda r: float(r.get("nut_turned_deg", 0.0)) >= TOL["loose_deg"]]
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
