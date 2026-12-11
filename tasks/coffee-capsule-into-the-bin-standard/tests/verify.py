#!/usr/bin/env python3
"""Verifier of coffee-capsule-into-the-bin: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: lever_deg (how far
the machine's lever is open), capsule_up_mm (the capsule's foil lid above its place in the chamber),
capsule_bin_dx_mm, capsule_bin_dy_mm (its middle from the bin's middle), capsule_bin_up_mm (its middle above the bin's
floor), capsule_tilt_deg.

Success = at the end the capsule lies in the bin (its middle within 50 mm of the bin's middle in x and in y, and
between 2 mm below and 45 mm above the bin's floor) AND the lever is closed (open less than 3 deg) AND, for the last
>= 1 s, all this holds, nothing of the robot or its tool touches the capsule or the lever, and the capsule is still
(|v| < 1 cm/s, |w| < 0.1 rad/s) AND the capsule never touched the counter or the floor AND physics integrity (the
capsule and the lever dynamic with gravity at the end; every joint on them declared).

Stages (in order, each a state of the world): lever open (80 deg), capsule out (20 mm up), capsule in the bin, lever
closed again, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"bin_xy_mm": 50.0, "bin_up_mm": [-2.0, 45.0], "closed_deg": 3.0, "open_deg": 80.0, "out_mm": 20.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["lever open", "capsule out", "capsule in the bin", "lever closed again", "done"]


def robot_on(row, names):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def in_bin(row):
    up = float(row.get("capsule_bin_up_mm", 1e3))
    return bool(abs(float(row.get("capsule_bin_dx_mm", 1e3))) <= TOL["bin_xy_mm"] and abs(float(row.get("capsule_bin_dy_mm", 1e3))) <= TOL["bin_xy_mm"]
                and TOL["bin_up_mm"][0] <= up <= TOL["bin_up_mm"][1])


def closed(row):
    return bool(float(row.get("lever_deg", 90.0)) < TOL["closed_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["capsule"]["quat_wxyz"]), np.array(r1["parts"]["capsule"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["capsule"]["pos"]) - np.array(r0["parts"]["capsule"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["capsule_in_bin"] = {"ok": in_bin(last), "dx_mm": last.get("capsule_bin_dx_mm"), "dy_mm": last.get("capsule_bin_dy_mm"),
                               "up_mm": last.get("capsule_bin_up_mm")}
    final["lever_closed"] = {"ok": closed(last), "lever_deg": last.get("lever_deg")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, ("capsule", "lever"))
        if k_ or not in_bin(r) or not closed(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "lever_deg": r.get("lever_deg")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "capsule" in k.split("|") and ("floor" in k.split("|") or "counter" in k.split("|"))
                    and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("lever_deg", 0.0)) >= TOL["open_deg"], lambda r: float(r.get("capsule_up_mm", 0.0)) >= TOL["out_mm"],
             in_bin, closed]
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
