#!/usr/bin/env python3
"""Verifier of key-under-the-herb-pot: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row, for each pot k:
pot{k}_dx_mm, pot{k}_dy_mm (its middle from where it stood), pot{k}_up_mm (its foot above the window box's floor),
pot{k}_tilt_deg; and key_bowl_r_mm (the key's middle from the bowl's middle), key_bowl_up_mm (its underside above the
bowl's floor), key_moved_mm, key_tilt_deg, key_revealed.

Success = at the end the key lies in the key bowl (its middle within 35 mm of the bowl's middle, its underside less
than 10 mm above the bowl's floor) AND the three pots stand where they stood (each one's middle within 15 mm of its
place, its foot on the window box's floor (within 3 mm), tilted less than 5 deg) AND no pot ever tipped over (more
than 30 deg) AND, for the last >= 1 s, all this holds, nothing of the robot or its tool touches a pot or the key, and
they are still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND neither a pot nor the key ever touched the floor AND physics
integrity (the pots and the key dynamic with gravity at the end).

Stages (in order, each a state of the world): a pot lifted (20 mm), the key in sight, the key in the bowl, the pots
back, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"bowl_r_mm": 35.0, "bowl_up_mm": 10.0, "pot_xy_mm": 15.0, "pot_up_mm": 3.0, "pot_tilt_deg": 5.0, "tipped_deg": 30.0,
       "lifted_mm": 20.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["a pot lifted", "the key in sight", "the key in the bowl", "the pots back", "done"]
BODIES = ("pot0", "pot1", "pot2", "key")


def robot_on(row, names):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def key_in_bowl(row):
    return bool(float(row.get("key_bowl_r_mm", 1e4)) <= TOL["bowl_r_mm"] and -2.0 <= float(row.get("key_bowl_up_mm", 1e4)) <= TOL["bowl_up_mm"])


def pot_back(row, k):
    return bool(math.hypot(float(row.get(f"pot{k}_dx_mm", 1e4)), float(row.get(f"pot{k}_dy_mm", 1e4))) <= TOL["pot_xy_mm"]
                and -2.0 <= float(row.get(f"pot{k}_up_mm", 1e4)) <= TOL["pot_up_mm"] and float(row.get(f"pot{k}_tilt_deg", 90.0)) < TOL["pot_tilt_deg"])


def pots_back(row):
    return all(pot_back(row, k) for k in range(3))


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for b in BODIES:
            q0, q1 = np.array(r0["parts"][b]["quat_wxyz"]), np.array(r1["parts"][b]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][b]["pos"]) - np.array(r0["parts"][b]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"] = lin; r1["_ang"] = ang
    last = trace[-1]; final = {}
    final["key_in_bowl"] = {"ok": key_in_bowl(last), "key_bowl_r_mm": last.get("key_bowl_r_mm"), "key_bowl_up_mm": last.get("key_bowl_up_mm")}
    final["pots_back"] = {"ok": pots_back(last), "pots": {k: {f: last.get(f"pot{k}_{f}") for f in ("dx_mm", "dy_mm", "up_mm", "tilt_deg")} for k in range(3)}}
    tipped = sorted({k for r in trace for k in range(3) if float(r.get(f"pot{k}_tilt_deg", 0.0)) > TOL["tipped_deg"]})
    final["nothing_tipped_over"] = {"ok": not tipped, "tipped": tipped}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, BODIES)
        if k_ or not key_in_bowl(r) or not pots_back(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if any(b in k.split("|") for b in BODIES) and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: max(float(r.get(f"pot{k}_up_mm", 0.0)) for k in range(3)) >= TOL["lifted_mm"], lambda r: bool(r.get("key_revealed")),
             key_in_bowl, pots_back]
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
