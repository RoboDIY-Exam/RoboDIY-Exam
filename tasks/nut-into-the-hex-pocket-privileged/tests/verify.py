#!/usr/bin/env python3
"""Verifier of nut-into-the-hex-pocket: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: nut_up_mm (its
underside above the pocket's floor), nut_off_mm (its middle off the bore's axis), nut_tilt_deg, nut_rel_deg (its turn
from the pocket's, -30..30), seated (latched).

Success = at the end the nut sits in its pocket (its underside within 0.5 mm of the pocket's floor, tilted at most
3 deg) AND, for the last >= 1 s, nothing of the robot or its tool touches the nut and nothing is attached AND physics
integrity (the nut dynamic with gravity at the end; no joint on it).

Stages (in order, each a state of the world): nut turned to the pocket (within 6 deg), nut seated, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"up_mm": 0.5, "tilt_deg": 3.0, "turn_deg": 6.0, "hold_s": 1.0}
STAGES = ["nut turned to the pocket", "nut seated", "done"]


def robot_on(row):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "nut" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def seated(row):
    return bool(float(row.get("nut_up_mm", 1e3)) <= TOL["up_mm"] and float(row.get("nut_tilt_deg", 90.0)) <= TOL["tilt_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["nut_seated"] = {"ok": seated(last), **{k: last.get(k) for k in ("nut_up_mm", "nut_tilt_deg", "nut_rel_deg", "nut_off_mm")}}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("attached"):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "attached": r.get("attached")}; break
    final["released_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: abs(float(r.get("nut_rel_deg", 90.0))) <= TOL["turn_deg"], seated]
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
