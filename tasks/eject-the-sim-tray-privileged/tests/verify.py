#!/usr/bin/env python3
"""Verifier of eject-the-sim-tray: judges the recorded live episode from its files, with no learned judge and nothing the
agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: button_in_mm (the
eject button in from its rest), tray_out_mm (the tray's top above the phone's edge), tray_ejected (the button reached the
click), tray_free (pulled 5 mm out), dish_dx_mm / dish_dy_mm (the tray's centre from the dish's middle), tray_low_mm (its
lowest corner above the dish's floor).

Success = the tray was ejected AND pulled all the way out of its pocket (its top 28 mm or more above the edge) AND at the
end it lies in the parts dish (its centre within 33 x 23 mm of the dish's middle, its lowest corner at most 11 mm above
the dish's floor, below the rim) AND the robot never pushed on the phone or the button with more than 40 N (the median,
over any 0.1 s window of the 30 Hz contact log) AND, for the last >= 1 s, it lies there still and nothing of the robot or
its tool touches it AND physics integrity (the tray and the button dynamic with gravity at the end; every joint on them
declared).

Stages (in order, each a state of the world): tray ejected, tray out of the phone, tray in the dish, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"out_mm": 28.0, "dish_dx_mm": 33.0, "dish_dy_mm": 23.0, "low_mm": [-1.0, 11.0], "max_force_N": 40.0,
       "force_window_s": 0.1, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0}
STAGES = ["tray ejected", "tray out of the phone", "tray in the dish", "done"]


def robot_on(row, what):
    """Contact pairs of the robot (or its tool) with `what` that carry a force (> 5 mN), and their force sum."""
    keys, f = [], 0.0
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if what in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k); f += ff
    return keys, f


def in_dish(row):
    lo, hi = TOL["low_mm"]
    return (abs(float(row.get("dish_dx_mm", 1e3))) <= TOL["dish_dx_mm"] and abs(float(row.get("dish_dy_mm", 1e3))) <= TOL["dish_dy_mm"]
            and lo <= float(row.get("tray_low_mm", 1e3)) <= hi)


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["tray"]["quat_wxyz"]), np.array(r1["parts"]["tray"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["tray"]["pos"]) - np.array(r0["parts"]["tray"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    t_e = next((r["t"] for r in trace if r.get("tray_ejected")), None)
    final["ejected"] = {"ok": t_e is not None, "t": t_e, "max_button_in_mm": round(max(float(r.get("button_in_mm", 0)) for r in trace), 3)}
    mo = max(float(r.get("tray_out_mm", 0.0)) for r in trace)
    final["pulled_out"] = {"ok": bool(mo >= TOL["out_mm"]), "max_out_mm": round(mo, 2)}
    final["tray_in_dish"] = {"ok": bool(in_dish(last)), "dish_dx_mm": last.get("dish_dx_mm"), "dish_dy_mm": last.get("dish_dy_mm"),
                             "tray_low_mm": last.get("tray_low_mm")}
    n = max(1, int(round(TOL["force_window_s"] * 30))); peak = {}
    for what in ("phone", "button"):
        fs = [robot_on(r, what)[1] for r in trace]
        peak[what] = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["not_forced"] = {"ok": bool(max(peak.values()) <= TOL["max_force_N"]), "peak_median_force_N": {k: round(v, 2) for k, v in peak.items()}}
    tch = robot_on(last, "tray")[0]
    final["released"] = {"ok": bool(not tch and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(last.get("_lin", 0) < TOL["still_lin_mps"] and last.get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(last.get("_lin", 0), 5), "ang_rps": round(last.get("_ang", 0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r, "tray")[0] or r.get("attached") or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not in_dish(r):
            hold_ok = False; bad = {"t": r["t"], "in_dish": in_dish(r), "contacts": robot_on(r, "tray")[0]}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("tray_ejected")), lambda r: float(r.get("tray_out_mm", 0.0)) >= TOL["out_mm"], in_dish]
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
