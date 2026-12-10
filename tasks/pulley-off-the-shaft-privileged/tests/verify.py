#!/usr/bin/env python3
"""Verifier of pulley-off-the-shaft: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: pulley_lift_mm
(how far it has risen from the collar), pulley_tilt_deg, tray_dx_mm / tray_dy_mm (its centre from the tray's middle),
tray_low_mm (its lowest point above the tray's floor), pulley_freed (latched: the press fit let go), pulley_off
(latched: it came off the top of the shaft).

Success = the press fit let go AND the pulley came off the shaft AND at the end it lies in the parts tray (its centre
within 33 mm along x and 18 mm along y of the tray's middle, its lowest point at most 6 mm above the tray's floor, tilted
at most 15 deg) AND, for the last >= 1 s, it lies there still and nothing of the robot or its tool touches it AND
physics integrity (the pulley dynamic with gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): press fit freed, off the shaft, in the tray, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"tray_dx_mm": 33.0, "tray_dy_mm": 18.0, "low_mm": [-1.0, 6.0], "tilt_deg": 15.0, "still_lin_mps": 0.01,
       "still_ang_rps": 0.10, "hold_s": 1.0}
STAGES = ["press fit freed", "off the shaft", "in the tray", "done"]


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the pulley that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "pulley" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def in_tray(row):
    lo, hi = TOL["low_mm"]
    return (abs(float(row.get("tray_dx_mm", 1e3))) <= TOL["tray_dx_mm"] and abs(float(row.get("tray_dy_mm", 1e3))) <= TOL["tray_dy_mm"]
            and lo <= float(row.get("tray_low_mm", 1e3)) <= hi and float(row.get("pulley_tilt_deg", 90.0)) <= TOL["tilt_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["pulley"]["quat_wxyz"]), np.array(r1["parts"]["pulley"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["pulley"]["pos"]) - np.array(r0["parts"]["pulley"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    t_f = next((r["t"] for r in trace if r.get("pulley_freed")), None)
    final["freed"] = {"ok": t_f is not None, "t": t_f, "max_lift_mm": round(max(float(r.get("pulley_lift_mm", 0.0)) for r in trace), 2)}
    t_o = next((r["t"] for r in trace if r.get("pulley_off")), None)
    final["off_the_shaft"] = {"ok": t_o is not None, "t": t_o}
    final["in_tray"] = {"ok": bool(in_tray(last)), "tray_dx_mm": last.get("tray_dx_mm"), "tray_dy_mm": last.get("tray_dy_mm"),
                        "tray_low_mm": last.get("tray_low_mm"), "tilt_deg": last.get("pulley_tilt_deg")}
    tch = robot_on(last)
    final["released"] = {"ok": bool(not tch and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(last.get("_lin", 0) < TOL["still_lin_mps"] and last.get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(last.get("_lin", 0), 5), "ang_rps": round(last.get("_ang", 0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("attached") or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not in_tray(r):
            hold_ok = False; bad = {"t": r["t"], "in_tray": in_tray(r), "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("pulley_freed")), lambda r: bool(r.get("pulley_off")), in_tray]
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
