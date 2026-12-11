#!/usr/bin/env python3
"""Verifier of cap-off-the-bottle: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: cap_off_mm (the
cap's centre from the bottle's axis), cap_up_mm (its frame above its seat on the mouth), cap_tilt_deg, unseated
(latched: the crimp let go), off (the cap is off the bottle now: its centre 25 mm or more from the bottle's axis, or
20 mm or more below the mouth).

Success = the crimp let go AND at the end the cap is off the bottle AND, for the last >= 1 s, nothing of the robot or
its tool touches it, nothing is attached, and it stays put (moves <= 2 mm) AND physics integrity (the cap dynamic with
gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): unseated, off, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"off_mm": 25.0, "fallen_mm": -20.0, "still_mm": 2.0, "hold_s": 1.0}
STAGES = ["unseated", "off", "done"]
PARTS = ("cap",)


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the cap that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        names = k.split("|")
        if any(p in names for p in PARTS) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def unseated(row):
    return bool(row.get("unseated"))


def off(row):
    return float(row.get("cap_off_mm", 0.0)) >= TOL["off_mm"] or float(row.get("cap_up_mm", 0.0)) <= TOL["fallen_mm"]


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["crimp_let_go"] = {"ok": any(unseated(r) for r in trace)}
    final["cap_off"] = {"ok": bool(off(last)), "cap_off_mm": last.get("cap_off_mm"), "cap_up_mm": last.get("cap_up_mm")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    p0 = win[0]["parts"]["cap"]["pos"]
    moved = 0.0
    for r in win:
        moved = max(moved, 1000.0 * math.dist(r["parts"]["cap"]["pos"], p0))
        if robot_on(r) or r.get("attached") or not off(r):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "off": off(r)}; break
    if moved > TOL["still_mm"]:
        hold_ok = False
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "moved_mm": round(moved, 3),
                                      "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [unseated, off]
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
