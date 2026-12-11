#!/usr/bin/env python3
"""Verifier of open-the-snap-cap-tube: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: lid_deg (how far
the red lid is open), popped (latched: its latch gave), past_upright (latched: it was opened past 90 deg).

Success = at the end the red lid is open at least 100 deg AND it was never pushed with more than 15 N (median over any
0.1 s window of the 30 Hz contact log, robot and tools on the lid) AND, for the last >= 1 s, it stays open at least 100
deg, nothing of the robot or its tool touches it, and it turns less than 1 deg AND physics integrity (the lid dynamic
with gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): lid popped, lid past upright, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"open_deg": 100.0, "max_force_N": 15.0, "force_window_s": 0.1, "still_deg": 1.0, "hold_s": 1.0}
STAGES = ["lid popped", "lid past upright", "done"]


def robot_on(row, names):
    """Contact pairs of the robot (or its tool) with any of `names` that carry a force (> 5 mN), and their force sum."""
    keys, f = [], 0.0
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k); f += ff
    return keys, f


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["lid_open"] = {"ok": bool(float(last.get("lid_deg", 0.0)) >= TOL["open_deg"]), "lid_deg": last.get("lid_deg"),
                         "popped": bool(last.get("popped"))}
    fs = [robot_on(r, ("lid",))[1] for r in trace]; n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["lid_not_forced"] = {"ok": bool(peak <= TOL["max_force_N"]), "peak_median_force_N": round(peak, 2)}
    tch, _ = robot_on(last, ("lid",))
    final["released"] = {"ok": bool(not tch and not last.get("vacuum") and not last.get("attached")), "tool_contacts": tch}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    a0 = float(win[0].get("lid_deg", 0.0))
    for r in win:
        k_, _ = robot_on(r, ("lid",)); a = float(r.get("lid_deg", 0.0))
        if k_ or a < TOL["open_deg"] or abs(a - a0) >= TOL["still_deg"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "lid_deg": a}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("popped")), lambda r: bool(r.get("past_upright"))]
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
