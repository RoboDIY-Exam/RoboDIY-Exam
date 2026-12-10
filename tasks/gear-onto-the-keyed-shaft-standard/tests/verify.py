#!/usr/bin/env python3
"""Verifier of gear-onto-the-keyed-shaft: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row:
gear_above_shoulder_mm (the gear's underside above the shaft's shoulder), gear_off_axis_mm (its centre's distance from
the shaft's axis).

Success = the gear sits home on the shaft (its underside within 1.5 mm of the shoulder, its centre within 1.5 mm of the
shaft's axis, its axis within 3 deg of vertical: only possible with a keyway on the key) AND, for the last >= 1 s, it
sits there, nothing of the robot or its tool touches it, and it is still (pose finite differences: |v| < 1 cm/s,
|w| < 0.1 rad/s) AND it never touched the floor AND physics integrity (the gear dynamic with gravity at the end; no
joint on it).

Stages (in order, each a state of the world): gear on the shaft (its bore around the shaft, 3 mm down), gear home on
the shoulder, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"home_mm": 1.5, "axis_mm": 1.5, "tilt_deg": 3.0, "on_shaft_mm": 3.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10,
       "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["gear on the shaft", "gear home on the shoulder", "done"]
PARTS = ("gear",)


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def rel(row, spec):
    g = row["parts"]["gear"]; p = np.array(g["pos"], float); sh = spec["shaft"]
    return (p[2] - sh["shoulder_top_z"]) * 1000, math.hypot(p[0] - sh["center_xy"][0], p[1] - sh["center_xy"][1]) * 1000, tilt_deg(g["quat_wxyz"])


def on_shaft(row, spec):
    up, off, tl = rel(row, spec)
    sh = spec["shaft"]
    return off <= TOL["axis_mm"] + 1.0 and up <= (sh["top_z"] - sh["shoulder_top_z"]) * 1000 - TOL["on_shaft_mm"]


def home(row, spec):
    up, off, tl = rel(row, spec)
    return {"ok": bool(-0.5 <= up <= TOL["home_mm"] and off <= TOL["axis_mm"] and tl <= TOL["tilt_deg"]),
            "underside_above_shoulder_mm": round(up, 2), "off_axis_mm": round(off, 2), "tilt_deg": round(tl, 2)}


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the gear that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "gear" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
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
    final = {}
    final["home"] = home(trace[-1], spec)
    tch = robot_on(trace[-1])
    final["released"] = {"ok": bool(not tch), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not home(r, spec)["ok"]:
            hold_ok = False; bad = {"t": r["t"], "home": home(r, spec)["ok"], "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "gear" in k.split("|") and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: on_shaft(r, spec), lambda r: home(r, spec)["ok"]]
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
