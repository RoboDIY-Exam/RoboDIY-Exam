#!/usr/bin/env python3
"""Verifier of open-can-with-two-arms: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: pull_deg (how far
the ring pull has turned up about its rivet), pull_max_deg, popped (latched: the score gave way at 35 deg),
can_tilt_deg, can_lift_mm (the middle of the can's bottom above the counter).

Success = the can is open (the score gave way) AND at the end the ring pull stands at least 80 deg up AND from the moment
it opened the can never tilted more than 20 deg (nothing spilled) AND at the end the can stands upright on the counter
(tilt <= 3 deg, its bottom within 2 mm of the counter) AND, for the last >= 1 s, nothing of either arm or its tool
touches the can or the pull, nothing is attached, and the can stays put (it moves <= 2 mm) AND physics integrity (the
can and the pull dynamic with gravity at the end; every joint on them declared).

Stages (in order, each a state of the world): can open, ring up, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"ring_up_deg": 80.0, "spill_tilt_deg": 20.0, "upright_deg": 3.0, "on_counter_mm": 2.0, "still_mm": 2.0, "hold_s": 1.0}
STAGES = ["can open", "ring up", "done"]


def robot_on(row):
    """Contact pairs of either arm (or its tool) with the can or the pull that carry a force (> 5 mN); the left arm's
    bodies are named robot:L.<link> / tool:L.<tool>."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        names = k.split("|")
        if ("can" in names or "pull" in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def can_pos(row):
    p = row.get("parts", {}).get("can", {}).get("pos")
    return None if p is None else [float(x) for x in p]


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    t_open = next((r["t"] for r in trace if r.get("popped")), None)
    final["opened"] = {"ok": t_open is not None, "t": t_open,
                       "pull_max_deg": round(max(float(r.get("pull_deg", 0.0)) for r in trace), 2)}
    final["ring_up"] = {"ok": float(last.get("pull_deg", 0.0)) >= TOL["ring_up_deg"], "pull_deg": last.get("pull_deg")}
    after = [r for r in trace if t_open is not None and r["t"] >= t_open]
    worst = max((float(r.get("can_tilt_deg", 0.0)) for r in after), default=None)
    final["not_spilled"] = {"ok": t_open is not None and worst is not None and worst <= TOL["spill_tilt_deg"],
                            "max_tilt_after_open_deg": None if worst is None else round(worst, 2)}
    final["standing"] = {"ok": float(last.get("can_tilt_deg", 90.0)) <= TOL["upright_deg"] and abs(float(last.get("can_lift_mm", 99.0))) <= TOL["on_counter_mm"],
                         "can_tilt_deg": last.get("can_tilt_deg"), "can_lift_mm": last.get("can_lift_mm")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    p0 = can_pos(win[0]); drift = 0.0
    for r in win:
        p = can_pos(r)
        if p0 is not None and p is not None:
            drift = max(drift, 1000.0 * math.dist(p, p0))
        if robot_on(r) or r.get("attached"):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "attached": r.get("attached")}; break
    if drift > TOL["still_mm"]:
        hold_ok = False
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "can_moved_mm": round(drift, 2),
                                      "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("popped")), lambda r: float(r.get("pull_deg", 0.0)) >= TOL["ring_up_deg"]]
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
