#!/usr/bin/env python3
"""Verifier of gpu-out-of-the-slot: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: card_up_mm (the
card's gold-finger tab above its seat in the slot), card_mat_dx_mm, card_mat_dy_mm (the card's middle from the mat's
middle), card_mat_up_mm (the card's middle above the mat), card_tilt_deg, latch_N (both robots' and their tools' push on
the latch), latch_pressed (pushed with at least 3 N).

Success = at the end the graphics card lies (or stands) on the anti-static mat (its middle within 150 mm of the mat's
middle along x and 140 mm along y, at most 70 mm above the mat) AND, for the last >= 1 s, this holds, nothing of
either arm or its tool touches the card, and the card is still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND the card never
touched the bench or the floor AND physics integrity (the card dynamic with gravity at the end; every joint on it
declared).

Stages (in order, each a state of the world): latch pressed, card loose (1.5 mm up), card out (40 mm up), card on the
mat, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"mat_dx_mm": 150.0, "mat_dy_mm": 140.0, "mat_up_mm": 70.0, "loose_mm": 1.5, "out_mm": 40.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["latch pressed", "card loose", "card out", "card on the mat", "done"]


def robot_on(row, names):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def on_mat(row):
    return bool(abs(float(row.get("card_mat_dx_mm", 1e4))) <= TOL["mat_dx_mm"] and abs(float(row.get("card_mat_dy_mm", 1e4))) <= TOL["mat_dy_mm"]
                and -5.0 <= float(row.get("card_mat_up_mm", 1e4)) <= TOL["mat_up_mm"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["card"]["quat_wxyz"]), np.array(r1["parts"]["card"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["card"]["pos"]) - np.array(r0["parts"]["card"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["card_on_mat"] = {"ok": on_mat(last), "card_mat_dx_mm": last.get("card_mat_dx_mm"), "card_mat_dy_mm": last.get("card_mat_dy_mm"),
                            "card_mat_up_mm": last.get("card_mat_up_mm"), "card_tilt_deg": last.get("card_tilt_deg")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, ("card",))
        if k_ or not on_mat(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "card_mat_up_mm": r.get("card_mat_up_mm")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "card" in k.split("|") and ("floor" in k or "bench" in k) and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("latch_pressed", False)), lambda r: float(r.get("card_up_mm", 0.0)) >= TOL["loose_mm"],
             lambda r: float(r.get("card_up_mm", 0.0)) >= TOL["out_mm"], on_mat]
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
