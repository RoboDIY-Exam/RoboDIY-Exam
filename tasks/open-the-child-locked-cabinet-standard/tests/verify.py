#!/usr/bin/env python3
"""Verifier of open-the-child-locked-cabinet: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: door_open_deg,
tab_down_mm (the latch tab pressed down from its rest), latch_caught (the latch's catch holds the door), latch_released
(latched: the tab has been pressed far enough once), latch_passed (latched: the door has been 1 deg past the catch while
the latch was released).

Success = the door got past the latch AND at the end it stands at least 60 deg open AND the robot never pressed on the
latch tab with more than 15 N (the median, over any 0.1 s window of the 30 Hz contact log) AND, for the last >= 1 s, the
door stands so, still, and nothing of the robot or its tool touches the door or the tab AND physics integrity (the door
and the tab dynamic with gravity at the end; every joint on them declared).

Stages (in order, each a state of the world): latch released, past the latch, door open, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"open_deg": 60.0, "tab_force_N": 15.0, "force_window_s": 0.1, "still_ang_rps": 0.10, "hold_s": 1.0}
STAGES = ["latch released", "past the latch", "door open", "done"]


def robot_on(row, what):
    """Contact pairs of the robot (or its tool) with `what` that carry a force (> 5 mN), and their force sum."""
    keys, f = [], 0.0
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if what in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k); f += ff
    return keys, f


def is_open(row):
    return float(row.get("door_open_deg", 0.0)) >= TOL["open_deg"]


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["door"]["quat_wxyz"]), np.array(r1["parts"]["door"]["quat_wxyz"])
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    t_p = next((r["t"] for r in trace if r.get("latch_passed")), None)
    final["past_the_latch"] = {"ok": t_p is not None, "t": t_p,
                               "t_released": next((r["t"] for r in trace if r.get("latch_released")), None),
                               "max_tab_down_mm": round(max(float(r.get("tab_down_mm", 0.0)) for r in trace), 3)}
    final["door_open"] = {"ok": bool(is_open(last)), "open_deg": last.get("door_open_deg")}
    n = max(1, int(round(TOL["force_window_s"] * 30)))
    fs = [robot_on(r, "tab")[1] for r in trace]
    peak = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["tab_not_forced"] = {"ok": bool(peak <= TOL["tab_force_N"]), "peak_median_force_N": round(peak, 2)}
    tch = robot_on(last, "door")[0] + robot_on(last, "tab")[0]
    final["released"] = {"ok": bool(not tch and not last.get("attached")), "tool_contacts": tch}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        c = robot_on(r, "door")[0] + robot_on(r, "tab")[0]
        if c or r.get("attached") or r.get("_ang", 0) >= TOL["still_ang_rps"] or not is_open(r):
            hold_ok = False; bad = {"t": r["t"], "open_deg": r.get("door_open_deg"), "ang_rps": r.get("_ang"), "contacts": c}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("latch_released")), lambda r: bool(r.get("latch_passed")), is_open]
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
