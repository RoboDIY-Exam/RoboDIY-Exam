#!/usr/bin/env python3
"""Verifier of drawer-without-a-handle: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: drawer_open_mm
(how far the drawer is out), drawer_freed (the declared sticking has let go).

Success = the top drawer is out at least 120 mm at the end AND it was never forced (the robot's and its tool's contact
force on it, the median over any 0.1 s window of the 30 Hz contact log, never above 50 N) AND, for the last >= 1 s, it
is out that far, nothing of the robot or its tool touches it, and it is still (pose finite differences: |v| < 1 cm/s,
|w| < 0.1 rad/s) AND physics integrity (the drawer dynamic with gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): drawer moving (5 mm out), drawer open (120 mm), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"open_mm": 120.0, "moving_mm": 5.0, "max_force_N": 50.0, "force_window_s": 0.1, "still_lin_mps": 0.01,
       "still_ang_rps": 0.10, "hold_s": 1.0}
STAGES = ["drawer moving", "drawer open", "done"]
PARTS = ("drawer",)


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the drawer that carry a force (> 5 mN), and their force sum."""
    keys, f = [], 0.0
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "drawer" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k); f += ff
    return keys, f


def opened(row):
    return float(row.get("drawer_open_mm", 0.0))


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
    final = {}
    final["drawer_open"] = {"ok": bool(opened(trace[-1]) >= TOL["open_mm"]), "open_mm": round(opened(trace[-1]), 2)}
    fs = [robot_on(r)[1] for r in trace]; n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["not_forced"] = {"ok": bool(peak <= TOL["max_force_N"]), "peak_median_force_N": round(peak, 2)}
    tch = robot_on(trace[-1])[0]
    final["released"] = {"ok": bool(not tch and not trace[-1].get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r)[0] or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or opened(r) < TOL["open_mm"]:
            hold_ok = False; bad = {"t": r["t"], "open_mm": opened(r), "contacts": robot_on(r)[0]}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: opened(r) >= TOL["moving_mm"], lambda r: opened(r) >= TOL["open_mm"]]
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
