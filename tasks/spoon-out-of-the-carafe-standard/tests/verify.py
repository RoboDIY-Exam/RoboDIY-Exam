#!/usr/bin/env python3
"""Verifier of spoon-out-of-the-carafe: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: carafe_tilt_deg,
carafe_tilt_max_deg, spilled (latched: tipped beyond 10 deg), carafe_moved_mm, spoon_inside, spoon_out (latched),
spoon_up_mm (the spoon's centre above the carafe's floor), saucer_r_mm, saucer_up_mm (its centre from the saucer's centre
and above the saucer's floor).

Success = at the end the spoon is out of the carafe and lies on the saucer (its centre of mass over the saucer's
floor: within 80 mm of the saucer's centre, at most 25 mm above the floor) AND the carafe never tipped beyond 10 deg
(spilled) and has moved at most 30 mm AND, for the last >= 1 s, the spoon stays on the saucer, nothing of the robot or
its tool touches it, and it moves less than 2 mm AND physics integrity (the spoon and the carafe dynamic with gravity
at the end). Stages (in order, each a state of the world): spoon lifted (its centre 100 mm above the carafe's floor),
spoon out of the carafe, spoon on the saucer, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"saucer_r_mm": 80.0, "saucer_up_mm": 25.0, "spill_deg": 10.0, "carafe_moved_mm": 30.0, "lifted_mm": 100.0,
       "still_mm": 2.0, "hold_s": 1.0}
STAGES = ["spoon lifted", "spoon out of the carafe", "spoon on the saucer", "done"]


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the spoon that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "spoon" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def on_saucer(row):
    return (not row.get("spoon_inside", True) and float(row.get("saucer_r_mm", 1e3)) <= TOL["saucer_r_mm"]
            and float(row.get("saucer_up_mm", 1e3)) <= TOL["saucer_up_mm"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["spoon_on_saucer"] = {"ok": bool(on_saucer(last)), "spoon_inside": last.get("spoon_inside"),
                                "saucer_r_mm": last.get("saucer_r_mm"), "saucer_up_mm": last.get("saucer_up_mm")}
    tmax = max(float(r.get("carafe_tilt_deg", 0.0)) for r in trace)
    final["carafe_upright"] = {"ok": bool(tmax <= TOL["spill_deg"] and not any(r.get("spilled") for r in trace)
                                          and float(last.get("carafe_moved_mm", 1e3)) <= TOL["carafe_moved_mm"]),
                               "tilt_max_deg": round(tmax, 2), "moved_mm": last.get("carafe_moved_mm")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    p0 = win[0]["parts"]["spoon"]["pos"]; moved = 0.0
    for r in win:
        moved = max(moved, 1000.0 * math.dist(r["parts"]["spoon"]["pos"], p0))
        if robot_on(r) or not on_saucer(r):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "on_saucer": on_saucer(r)}; break
    if moved > TOL["still_mm"]:
        hold_ok = False
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "moved_mm": round(moved, 3),
                                      "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("spoon_up_mm", 0.0)) >= TOL["lifted_mm"] or not r.get("spoon_inside", True),
             lambda r: bool(r.get("spoon_out")) and not r.get("spoon_inside", True), on_saucer]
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
