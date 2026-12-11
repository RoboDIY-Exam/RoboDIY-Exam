#!/usr/bin/env python3
"""Verifier of swap-the-coin-cell: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: old_r_mm / new_r_mm
(each cell's centre from the holder's centre), old_tilt_deg / new_tilt_deg, new_up_mm (the new cell's underside above
the holder's floor), pad_lift_mm (the clip's pad above its rest: 0.4 with a cell under it), old_out (latched: the old cell
has been 22 mm or more from the holder's centre).

Success = at the end the old cell is out of the holder (its centre 22 mm or more from the holder's centre) AND the new
cell is seated in it (its centre within 1.0 mm of the holder's centre, flat (tilt <= 5 deg) on the holder's floor (its
underside within 0.5 mm of it), the clip's pad resting on it (lifted >= 0.2 mm)) AND, for the last >= 1 s, nothing of the
robot or its tool touches either cell or the clip's pad and both cells stay put (each moves <= 1 mm) AND physics
integrity (the cells and the pad dynamic with gravity at the end; every joint on them declared) AND at no time does the
robot or its tool press either cell with more than 30 N (harder, it would bend the holder's contact springs; a tool
pressed that hard onto a cell's edge also sinks into it in the simulation).

Stages (in order, each a state of the world): old cell out, new cell seated, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"out_mm": 22.0, "seat_r_mm": 1.0, "tilt_deg": 5.0, "up_mm": [-0.3, 0.5], "pad_mm": 0.2, "still_mm": 1.0, "hold_s": 1.0,
       "press_N": 30.0}
STAGES = ["old cell out", "new cell seated", "done"]
PARTS = ("old_cell", "new_cell", "clip")


def robot_on(row):
    """Contact pairs of the robot (or its tool) with a cell or the clip's pad that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        names = k.split("|")
        if any(p in names for p in PARTS) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def seated(row):
    lo, hi = TOL["up_mm"]
    return (float(row.get("new_r_mm", 1e3)) <= TOL["seat_r_mm"] and float(row.get("new_tilt_deg", 90.0)) <= TOL["tilt_deg"]
            and lo <= float(row.get("new_up_mm", 1e3)) <= hi and float(row.get("pad_lift_mm", -1.0)) >= TOL["pad_mm"])


def out(row):
    return float(row.get("old_r_mm", 0.0)) >= TOL["out_mm"]


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["old_out"] = {"ok": bool(out(last)), "old_r_mm": last.get("old_r_mm")}
    final["new_seated"] = {"ok": bool(seated(last)), "new_r_mm": last.get("new_r_mm"), "new_tilt_deg": last.get("new_tilt_deg"),
                           "new_up_mm": last.get("new_up_mm"), "pad_lift_mm": last.get("pad_lift_mm")}
    worst, t_worst = 0.0, None
    for r in trace:
        for k, v in r.get("contacts", {}).items():
            names = k.split("|")
            if ("old_cell" in names or "new_cell" in names) and ("tool:" in k or "robot:" in k):
                ff = float(v.get("F", 0.0)) if isinstance(v, dict) else 0.0
                if ff > worst:
                    worst, t_worst = ff, r["t"]
    final["cells_not_crushed"] = {"ok": worst <= TOL["press_N"], "max_press_N": round(worst, 2), "t": t_worst}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    p0 = {k: win[0]["parts"][k]["pos"] for k in ("old_cell", "new_cell")}
    moved = 0.0
    for r in win:
        for k in ("old_cell", "new_cell"):
            moved = max(moved, 1000.0 * math.dist(r["parts"][k]["pos"], p0[k]))
        if robot_on(r) or r.get("attached") or not seated(r) or not out(r):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "seated": seated(r), "old_out": out(r)}; break
    if moved > TOL["still_mm"]:
        hold_ok = False
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "moved_mm": round(moved, 3),
                                      "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [out, seated]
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
