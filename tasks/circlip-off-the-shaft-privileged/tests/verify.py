#!/usr/bin/env python3
"""Verifier of circlip-off-the-shaft: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: lug_spread_l_mm,
lug_spread_r_mm, spread (latched: both lugs spread 0.7 mm), ring_up_mm, off_shaft (latched), forced (latched),
dish_r_mm, dish_low_mm (the ring's centre from the dish's centre and above its floor), ring_tilt_deg.

Success = at the end the ring lies in the parts dish (its centre within 40 mm of the dish's centre, at most 6 mm above
its floor) AND, for the last >= 1 s, it stays there, nothing of the robot or its tool touches the ring or its lugs, and
it moves less than 2 mm AND physics integrity (the ring and its lugs dynamic with gravity at the end; every joint on
them declared).

Stages (in order, each a state of the world): lugs spread, ring off the shaft, ring in the dish, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"dish_r_mm": 40.0, "dish_low_mm": 6.0, "still_mm": 2.0, "hold_s": 1.0}
STAGES = ["lugs spread", "ring off the shaft", "ring in the dish", "done"]
PARTS = ("ring", "lug_l", "lug_r")


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the ring or its lugs that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        names = k.split("|")
        if any(p in names for p in PARTS) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def in_dish(row):
    return (bool(row.get("off_shaft")) and float(row.get("dish_r_mm", 1e3)) <= TOL["dish_r_mm"]
            and -2.0 <= float(row.get("dish_low_mm", 1e3)) <= TOL["dish_low_mm"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["ring_in_dish"] = {"ok": bool(in_dish(last)), "off_shaft": last.get("off_shaft"), "dish_r_mm": last.get("dish_r_mm"),
                             "dish_low_mm": last.get("dish_low_mm"), "spread": last.get("spread")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    p0 = win[0]["parts"]["ring"]["pos"]; moved = 0.0
    for r in win:
        moved = max(moved, 1000.0 * math.dist(r["parts"]["ring"]["pos"], p0))
        if robot_on(r) or not in_dish(r):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "in_dish": in_dish(r)}; break
    if moved > TOL["still_mm"]:
        hold_ok = False
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "moved_mm": round(moved, 3),
                                      "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints)
                                  and not any(r.get("forced") for r in trace),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("spread")), lambda r: bool(r.get("off_shaft")), in_dish]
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
