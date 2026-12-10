#!/usr/bin/env python3
"""Verifier of cap-from-under-bread-bin: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: cap_out_mm (how
far the cap's centre is in front of the bread bin's front face; negative = under it).

Success = at the end the cap is out from under the bread bin (its centre at least 15 mm in front of the front face),
on the counter (its bottom within 10 mm of the counter top) AND, for the last >= 1 s, it is that far out, nothing of
the robot or its tool touches it, nothing holds it by vacuum and it is still (pose finite differences: |v| < 1 cm/s,
|w| < 0.1 rad/s) AND the cap never touched the floor AND physics integrity (the cap dynamic with gravity at the end;
no undeclared joint on it).

Stages (in order, each a state of the world): cap moving (10 mm from where it lay), cap out (15 mm in front of the
front face), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"out_mm": 15.0, "on_counter_mm": 10.0, "moving_mm": 10.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10,
       "hold_s": 1.0, "floor_contact_N": 0.02}
STAGES = ["cap moving", "cap out", "done"]
PARTS = ("cap",)
COUNTER_Z = 0.80


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the cap that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "cap" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def out(row):
    return float(row.get("cap_out_mm", -1e9))


def on_counter(row):
    return abs(float(row["parts"]["cap"]["pos"][2]) - COUNTER_Z) * 1000.0 <= TOL["on_counter_mm"]


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    last = trace[-1]
    final = {}
    final["cap_out"] = {"ok": bool(out(last) >= TOL["out_mm"] and on_counter(last)), "out_mm": round(out(last), 2),
                        "z": round(float(last["parts"]["cap"]["pos"][2]), 5)}
    tch = robot_on(last)
    final["released"] = {"ok": bool(not tch and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(last.get("_lin", 0) < TOL["still_lin_mps"] and last.get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(last.get("_lin", 0), 5), "ang_rps": round(last.get("_ang", 0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if (robot_on(r) or r.get("attached") or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]
                or out(r) < TOL["out_mm"] or not on_counter(r)):
            hold_ok = False; bad = {"t": r["t"], "out_mm": out(r), "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "cap" in k.split("|") and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    p0 = np.array(trace[0]["parts"]["cap"]["pos"][:2])
    conds = [lambda r: float(np.linalg.norm(np.array(r["parts"]["cap"]["pos"][:2]) - p0)) * 1000.0 >= TOL["moving_mm"],
             lambda r: out(r) >= TOL["out_mm"]]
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
