#!/usr/bin/env python3
"""Verifier of plate-into-the-reader: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: drawer_in_mm (how
far the drawer is pushed in), plate_dx_mm, plate_dy_mm (the plate's middle from the recess's middle), plate_up_mm (its
underside above the recess's floor), plate_yaw_deg (0 = A1 as marked), plate_tilt_deg, plate_lift_mm (its underside
above the bench).

Success = at the end the plate lies in the drawer's recess (its middle within 2 mm of the recess's middle in x and in
y, its underside within 1 mm of the recess's floor, turned less than 3 deg from A1 as marked, tilted less than 3 deg)
AND the drawer is closed (pushed in at least 147 of its 150 mm) AND, for the last >= 1 s, all this holds, nothing of
the robot or its tool touches the plate or the drawer, and the plate is still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND the
plate never touched the floor AND physics integrity (the plate and the drawer dynamic with gravity at the end; every
joint on them declared).

Stages (in order, each a state of the world): plate lifted (20 mm), plate in the recess, drawer closed, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"xy_mm": 2.0, "up_mm": 1.0, "yaw_deg": 3.0, "tilt_deg": 3.0, "closed_mm": 147.0, "lifted_mm": 20.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["plate lifted", "plate in the recess", "drawer closed", "done"]


def robot_on(row, names):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def seated(row):
    return bool(abs(float(row.get("plate_dx_mm", 1e3))) <= TOL["xy_mm"] and abs(float(row.get("plate_dy_mm", 1e3))) <= TOL["xy_mm"]
                and abs(float(row.get("plate_up_mm", 1e3))) <= TOL["up_mm"] and abs(float(row.get("plate_yaw_deg", 90.0))) < TOL["yaw_deg"]
                and float(row.get("plate_tilt_deg", 90.0)) < TOL["tilt_deg"])


def closed(row):
    return bool(float(row.get("drawer_in_mm", 0.0)) >= TOL["closed_mm"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["plate"]["quat_wxyz"]), np.array(r1["parts"]["plate"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["plate"]["pos"]) - np.array(r0["parts"]["plate"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["plate_in_recess"] = {"ok": seated(last), "dx_mm": last.get("plate_dx_mm"), "dy_mm": last.get("plate_dy_mm"),
                                "up_mm": last.get("plate_up_mm"), "yaw_deg": last.get("plate_yaw_deg"), "tilt_deg": last.get("plate_tilt_deg")}
    final["drawer_closed"] = {"ok": closed(last), "drawer_in_mm": last.get("drawer_in_mm")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, ("plate", "drawer"))
        if k_ or not seated(r) or not closed(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "drawer_in_mm": r.get("drawer_in_mm")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "plate" in k.split("|") and "floor" in k.split("|") and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("plate_lift_mm", 0.0)) >= TOL["lifted_mm"], seated, closed]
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
