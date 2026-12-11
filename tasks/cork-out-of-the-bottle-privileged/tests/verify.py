#!/usr/bin/env python3
"""Verifier of cork-out-of-the-bottle: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: cork_up_mm (its
top above the bottle's lip, along the bottle's axis), cork_saucer_r_mm (its middle from the saucer's middle, across),
cork_saucer_up_mm (its middle above the saucer's floor), cork_tilt_deg, bottle_tilt_deg, bottle_moved_mm.

Success = at the end the cork lies on the saucer (its middle within 50 mm of the saucer's middle, across, and between
2 mm below and 30 mm above its floor) AND, for the last >= 1 s, it stays so, nothing of the robot or its tool touches
it, and it is still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND the bottle stands (tilted less than 10 deg at the end, never
more than 30 deg: no wine spilt) AND the cork never touched the counter or the floor, nor the bottle the floor AND
physics integrity (the cork and the bottle dynamic with gravity at the end; every joint on them declared).

Stages (in order, each a state of the world): cork moving (5 mm up), cork out (46 mm up), cork on the saucer, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"saucer_r_mm": 50.0, "saucer_up_mm": [-2.0, 30.0], "moving_mm": 5.0, "out_mm": 46.0, "bottle_tilt_end_deg": 10.0,
       "bottle_tilt_max_deg": 30.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["cork moving", "cork out", "cork on the saucer", "done"]


def robot_on(row, names):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def on_saucer(row):
    up = float(row.get("cork_saucer_up_mm", 1e3))
    return bool(float(row.get("cork_saucer_r_mm", 1e3)) <= TOL["saucer_r_mm"] and TOL["saucer_up_mm"][0] <= up <= TOL["saucer_up_mm"][1])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["cork"]["quat_wxyz"]), np.array(r1["parts"]["cork"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["cork"]["pos"]) - np.array(r0["parts"]["cork"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["cork_on_saucer"] = {"ok": on_saucer(last), "r_mm": last.get("cork_saucer_r_mm"), "up_mm": last.get("cork_saucer_up_mm")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, ("cork",))
        if k_ or not on_saucer(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    tmax = max(float(r.get("bottle_tilt_deg", 0.0)) for r in trace)
    final["bottle_standing"] = {"ok": bool(float(last.get("bottle_tilt_deg", 90.0)) < TOL["bottle_tilt_end_deg"] and tmax <= TOL["bottle_tilt_max_deg"]),
                                "tilt_end_deg": last.get("bottle_tilt_deg"), "tilt_max_deg": round(tmax, 2)}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if (("cork" in k.split("|") and ("floor" in k.split("|") or "counter" in k.split("|")))
                        or ("bottle" in k.split("|") and "floor" in k.split("|")))
                    and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("cork_up_mm", 0.0)) >= TOL["moving_mm"], lambda r: float(r.get("cork_up_mm", 0.0)) >= TOL["out_mm"], on_saucer]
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
