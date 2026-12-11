#!/usr/bin/env python3
"""Verifier of relay-from-the-sprung-box: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: lid_deg (how far
the lid is open), relay_in_box, relay_out (latched), relay_tray_r_mm (the relay's middle from the tray's centre),
relay_tray_up_mm (its bottom above the tray's floor), relay_tilt_deg.

Success = at the end the relay stands in the tray (its middle within 30 mm of the tray's centre, its bottom within 5 mm
of the tray's floor, tilted less than 20 deg) AND the lid is closed (open less than 3 deg) AND, for the last >= 1 s, all
this holds, nothing of either arm or its tool touches the relay or the lid, and the relay is still (|v| < 1 cm/s,
|w| < 0.1 rad/s) AND the relay never touched the floor AND physics integrity (both dynamic with gravity at the end;
every joint on them declared).

Stages (in order, each a state of the world): lid open (45 deg), relay out of the box, relay in the tray, lid closed
again, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"tray_r_mm": 30.0, "tray_up_mm": 5.0, "tilt_deg": 20.0, "closed_deg": 3.0, "open_deg": 45.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["lid open", "relay out of the box", "relay in the tray", "lid closed again", "done"]


def robot_on(row, names):
    """Contact pairs of either robot (or its tool) with any of `names` that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def in_tray(row):
    return bool(float(row.get("relay_tray_r_mm", 1e3)) <= TOL["tray_r_mm"] and abs(float(row.get("relay_tray_up_mm", 1e3))) <= TOL["tray_up_mm"]
                and float(row.get("relay_tilt_deg", 90.0)) < TOL["tilt_deg"])


def closed(row):
    return bool(float(row.get("lid_deg", 90.0)) < TOL["closed_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["relay"]["quat_wxyz"]), np.array(r1["parts"]["relay"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["relay"]["pos"]) - np.array(r0["parts"]["relay"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["relay_in_tray"] = {"ok": in_tray(last), "tray_r_mm": last.get("relay_tray_r_mm"), "tray_up_mm": last.get("relay_tray_up_mm"),
                              "tilt_deg": last.get("relay_tilt_deg")}
    final["lid_closed"] = {"ok": closed(last), "lid_deg": last.get("lid_deg")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, ("relay", "lid"))
        if k_ or not in_tray(r) or not closed(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "lid_deg": r.get("lid_deg")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "relay" in k.split("|") and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("lid_deg", 0.0)) >= TOL["open_deg"], lambda r: bool(r.get("relay_out")), in_tray, closed]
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
