#!/usr/bin/env python3
"""Verifier of cake-ring-off-the-cake: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: ring_lift_mm
(how far the ring is above where it hung), ring_off_m (its centre's distance from the cake's), ring_tilt_deg,
ring_freed.

Success = at the end the ring stands upright (tilt < 10 deg) on the counter (its bottom within 10 mm of the counter
top) with its centre at least 200 mm from the cake's AND nothing ever touched the cake (no contact of the ring, the
robot or its tool with the cake above 0.05 N) AND, for the last >= 1 s, the ring is like that, nothing of the robot or
its tool touches it, nothing holds it by vacuum and it is still (pose finite differences: |v| < 1 cm/s, |w| < 0.1
rad/s) AND the ring never touched the floor AND physics integrity (the ring dynamic with gravity at the end; every
joint on it declared).

Stages (in order, each a state of the world): ring freed (2 mm up), ring clear of the cake (its bottom above the
cake's top), ring set down (on the counter, 200 mm from the cake), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"clear_m": 0.20, "on_counter_mm": 10.0, "tilt_deg": 10.0, "cake_contact_N": 0.05, "freed_mm": 2.0,
       "clear_lift_mm": 65.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.05}
STAGES = ["ring freed", "ring clear of the cake", "ring set down", "done"]
PARTS = ("ring",)
COUNTER_Z = 0.80


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the ring that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "ring" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def set_down(row):
    p = row["parts"]["ring"]["pos"]
    return (float(row.get("ring_off_m", 0.0)) >= TOL["clear_m"] and (float(p[2]) - COUNTER_Z) * 1000.0 <= TOL["on_counter_mm"]
            and float(row.get("ring_tilt_deg", 90.0)) < TOL["tilt_deg"])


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
    last = trace[-1]
    final = {}
    final["ring_off"] = {"ok": bool(set_down(last)), "off_m": last.get("ring_off_m"), "z": round(float(last["parts"]["ring"]["pos"][2]), 5),
                         "tilt_deg": last.get("ring_tilt_deg")}
    touches = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                      if "cake" in k.split("|") and isinstance(v, dict) and float(v.get("F", 0.0)) > TOL["cake_contact_N"]})
    final["cake_untouched"] = {"ok": bool(not touches), "cake_contacts": touches}
    tch = robot_on(last)
    final["released"] = {"ok": bool(not tch and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(last.get("_lin", 0) < TOL["still_lin_mps"] and last.get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(last.get("_lin", 0), 5), "ang_rps": round(last.get("_ang", 0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("attached") or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not set_down(r):
            hold_ok = False; bad = {"t": r["t"], "off_m": r.get("ring_off_m"), "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "ring" in k.split("|") and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("ring_lift_mm", 0.0)) >= TOL["freed_mm"],
             lambda r: float(r.get("ring_lift_mm", 0.0)) >= TOL["clear_lift_mm"],
             set_down]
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
