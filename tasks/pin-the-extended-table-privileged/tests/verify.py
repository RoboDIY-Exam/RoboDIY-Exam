#!/usr/bin/env python3
"""Verifier of pin-the-extended-table: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: plate_out_mm (how
far the extension is pulled out), pin_hole_r_mm (the pin's axis from the table hole's), pin_head_up_mm (its head's
underside above the plate's top), pin_tilt_deg, pin_lift_mm (above its place in the holder).

Success = at the end the extension is out at least 96 mm (its stop mark at 100, less the pin's play in the two holes)
AND the pin is in (its axis within 3 mm of the table hole's, its head within 2 mm of the plate's top, tilted less than
10 deg) AND, for the last >= 1 s, all this holds, nothing of either arm or its tool touches the plate or the pin, and
both are still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND the pin never touched the floor AND physics integrity (the plate
and the pin dynamic with gravity at the end; every joint on them declared).

Stages (in order, each a state of the world): extension out (90 mm), pin in, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"out_mm": 96.0, "staged_out_mm": 90.0, "hole_r_mm": 3.0, "head_up_mm": 2.0, "tilt_deg": 10.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["extension out", "pin in", "done"]


def robot_on(row, names):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def pin_in(row):
    return bool(float(row.get("pin_hole_r_mm", 1e3)) <= TOL["hole_r_mm"] and abs(float(row.get("pin_head_up_mm", 1e3))) <= TOL["head_up_mm"]
                and float(row.get("pin_tilt_deg", 90.0)) < TOL["tilt_deg"])


def out(row):
    return bool(float(row.get("plate_out_mm", 0.0)) >= TOL["out_mm"])


def speeds(r0, r1, name):
    dt = max(r1["t"] - r0["t"], 1e-6)
    q0, q1 = np.array(r0["parts"][name]["quat_wxyz"]), np.array(r1["parts"][name]["quat_wxyz"])
    lin = float(np.linalg.norm(np.array(r1["parts"][name]["pos"]) - np.array(r0["parts"][name]["pos"]))) / dt
    return lin, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        v = [speeds(r0, r1, n) for n in ("plate", "pin")]
        r1["_lin"] = max(a for a, _ in v); r1["_ang"] = max(b for _, b in v)
    last = trace[-1]; final = {}
    final["extension_out"] = {"ok": out(last), "out_mm": last.get("plate_out_mm")}
    final["pin_in"] = {"ok": pin_in(last), "hole_r_mm": last.get("pin_hole_r_mm"), "head_up_mm": last.get("pin_head_up_mm"),
                       "tilt_deg": last.get("pin_tilt_deg")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, ("plate", "pin"))
        if k_ or not out(r) or not pin_in(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "out_mm": r.get("plate_out_mm")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "pin" in k.split("|") and "floor" in k.split("|") and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("plate_out_mm", 0.0)) >= TOL["staged_out_mm"], pin_in]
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
