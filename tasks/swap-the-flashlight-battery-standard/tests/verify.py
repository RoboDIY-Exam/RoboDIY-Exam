#!/usr/bin/env python3
"""Verifier of swap-the-flashlight-battery: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: dead_out
(latched: the dead cell's lower end rose above the rim), dead_in_bin, dead_depth_mm, new_off_mm (the new cell's axis
off the bore's axis, the larger of its two ends), new_depth_mm (its + nub's tip above the contact), new_tilt_deg (0 =
upright, - end up), new_in_bin, dead_low_z / new_low_z (each cell's lower end).

Success = at the end the dead cell lies in the bin AND the new cell stands in the flashlight on the contact (its nub
within 1.5 mm of the contact, its axis within 1 mm of the bore's axis, tilted at most 3 deg with its - end up) AND,
for the last >= 1 s, nothing of the robot or its tool touches either cell, nothing is attached, and the new cell stays
put (it moves at most 1 mm) AND neither cell ever fell below the bench's top AND physics integrity (both cells dynamic
with gravity at the end; every joint on them declared; no suction joint left on).

Stages (in order, each a state of the world): dead cell out, dead cell in the bin, new cell in, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"off_mm": 1.0, "depth_mm": 1.5, "tilt_deg": 3.0, "still_mm": 1.0, "hold_s": 1.0, "worktop_z": 0.78}
STAGES = ["dead cell out", "dead cell in the bin", "new cell in", "done"]
CELLS = ("dead_cell", "new_cell")


def robot_on(row):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in CELLS) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def pos(row, part):
    p = row.get("parts", {}).get(part, {}).get("pos")
    return None if p is None else [float(x) for x in p]


def new_in(row):
    return bool(float(row.get("new_off_mm", 1e3)) <= TOL["off_mm"] and abs(float(row.get("new_depth_mm", 1e3))) <= TOL["depth_mm"]
                and float(row.get("new_tilt_deg", 90.0)) <= TOL["tilt_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["dead_cell_in_bin"] = {"ok": bool(last.get("dead_in_bin")), "dead_depth_mm": last.get("dead_depth_mm")}
    final["new_cell_in"] = {"ok": new_in(last), **{k: last.get(k) for k in ("new_off_mm", "new_depth_mm", "new_tilt_deg")}}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    p0 = pos(win[0], "new_cell"); drift = 0.0
    for r in win:
        p = pos(r, "new_cell")
        if p0 is not None and p is not None:
            drift = max(drift, 1000.0 * math.dist(p, p0))
        if robot_on(r) or r.get("attached"):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "attached": r.get("attached")}; break
    if drift > TOL["still_mm"]:
        hold_ok = False
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "new_cell_moved_mm": round(drift, 2),
                                      "first_violation": bad}
    low = min(min(float(r.get("dead_low_z", 9.0)), float(r.get("new_low_z", 9.0))) for r in trace)
    final["nothing_dropped"] = {"ok": low > TOL["worktop_z"] - 0.005, "lowest_z": round(low, 4)}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("dead_out")), lambda r: bool(r.get("dead_in_bin")), new_in]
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
