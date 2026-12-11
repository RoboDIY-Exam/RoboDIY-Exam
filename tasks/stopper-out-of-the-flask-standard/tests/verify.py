#!/usr/bin/env python3
"""Verifier of stopper-out-of-the-flask: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: twist_deg (how far
the stopper's carrier has turned), loose (latched: it has turned 15 deg), stopper_up_mm, stopper_tilt_deg, free
(latched: the stopper has left its seat), cracked (latched: it left its seat while still stuck: the neck cracked),
glass_r_mm (its centre from the watch glass's centre), low_mm (its centre above the watch glass's floor).

Success = the stopper was turned loose AND it came out without cracking the neck (it never left its seat while still
stuck) AND at the end it lies on the watch glass (its centre within 35 mm of the glass's centre and at most 20 mm above
its floor) AND, for the last >= 1 s, nothing of the robot or its tool touches it, nothing is attached, and it stays put
(moves <= 2 mm) AND physics integrity (the stopper and the mouth's links dynamic with gravity at the end; every joint
on them declared).

Stages (in order, each a state of the world): loose, out, on the watch glass, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"loose_deg": 15.0, "glass_r_mm": 35.0, "low_mm": 20.0, "still_mm": 2.0, "hold_s": 1.0}
STAGES = ["loose", "out", "on the watch glass", "done"]
PARTS = ("stopper",)


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the stopper that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        names = k.split("|")
        if any(p in names for p in PARTS) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def loose(row):
    return bool(row.get("loose"))


def out(row):
    return bool(row.get("free")) and not bool(row.get("cracked"))


def on_glass(row):
    return out(row) and float(row.get("glass_r_mm", 1e3)) <= TOL["glass_r_mm"] and float(row.get("low_mm", 1e3)) <= TOL["low_mm"]


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["turned_loose"] = {"ok": any(loose(r) for r in trace), "twist_max_deg": last.get("twist_max_deg")}
    cr = next((r for r in trace if r.get("cracked")), None)
    final["neck_intact"] = {"ok": cr is None, "cracked_at_s": None if cr is None else cr["t"]}
    final["on_watch_glass"] = {"ok": bool(on_glass(last)), "free": last.get("free"), "glass_r_mm": last.get("glass_r_mm"),
                               "low_mm": last.get("low_mm")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    p0 = win[0]["parts"]["stopper"]["pos"]
    moved = 0.0
    for r in win:
        moved = max(moved, 1000.0 * math.dist(r["parts"]["stopper"]["pos"], p0))
        if robot_on(r) or r.get("attached") or not on_glass(r):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "on_glass": on_glass(r)}; break
    if moved > TOL["still_mm"]:
        hold_ok = False
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "moved_mm": round(moved, 3),
                                      "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [loose, out, on_glass]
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
