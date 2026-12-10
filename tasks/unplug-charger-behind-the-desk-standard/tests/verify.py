#!/usr/bin/env python3
"""Verifier of unplug-charger-behind-the-desk: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: charger_out_mm
(how far the charger is out of its outlet), charger_pulled (the socket's grip let go), charger_free (the pins have left
the outlet).

Success = the charger has come out of the socket (its pins left the outlet) AND it stands on the cork mat (its centre
inside the mat's footprint, its lowest point within 3 mm of the mat's top) AND, for the last >= 1 s, this holds, nothing
of the robot or its tool touches the charger, no vacuum hold, and the charger is still (pose finite differences:
|v| < 1 cm/s, |w| < 0.1 rad/s) AND the charger never touched the floor AND physics integrity (the charger dynamic with
gravity at the end; every joint on it is declared).

Stages (in order, each a state of the world): charger out of the socket, charger above the desk, charger on the mat,
done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"mat_rest_mm": 3.0, "above_desk_mm": 5.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["charger out of the socket", "charger above the desk", "charger on the mat", "done"]
CHG = (0.026, 0.044, 0.056)
PARTS = ("charger",)


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def low_z(c):
    """Lowest point of the charger's body (a box centred on its pose), any orientation."""
    R = rot(c["quat_wxyz"]); p = np.array(c["pos"], float)
    return float(min((p + R @ np.array([sx * CHG[0] / 2, sy * CHG[1] / 2, sz * CHG[2] / 2]))[2] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)))


def on_mat(row, spec):
    c = row["parts"]["charger"]; p = np.array(c["pos"], float); m = spec["mat"]; M = np.array(m["center_xy"])
    low = low_z(c)
    inside = abs(p[0] - M[0]) <= m["size"][0] / 2 and abs(p[1] - M[1]) <= m["size"][1] / 2 and p[2] > m["top_z"]
    return {"ok": bool(inside and abs(low - m["top_z"]) <= TOL["mat_rest_mm"] / 1000),
            "offset_from_mat_centre_mm": [round((p[0] - M[0]) * 1000, 1), round((p[1] - M[1]) * 1000, 1)],
            "lowest_point_above_mat_mm": round((low - m["top_z"]) * 1000, 2)}


def robot_contacts(row):
    """Contact pairs of the robot (or its tool) with the charger that carry a force (> 5 mN)."""
    out = []
    for k, v in row.get("contacts", {}).items():
        f = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(p in k for p in PARTS) and ("tool:" in k or "robot:" in k) and f > 0.005:
            out.append(k)
    return out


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
    t_free = next((r["t"] for r in trace if r.get("charger_free")), None)
    final["charger_unplugged"] = {"ok": t_free is not None, "t": t_free, "max_out_mm": round(max(float(r.get("charger_out_mm", 0.0)) for r in trace), 2)}
    final["charger_on_mat"] = on_mat(trace[-1], spec)
    tch = robot_contacts(trace[-1])
    final["released"] = {"ok": bool(not tch and not trace[-1].get("vacuum") and not trace[-1].get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_contacts(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not on_mat(r, spec)["ok"]:
            hold_ok = False; bad = {"t": r["t"], "on_mat": on_mat(r, spec)["ok"], "contacts": robot_contacts(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if any(p in k for p in PARTS) and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints, "declared_joint_changes": audit.get("declared_joint_changes")}
    success = bool(all(v["ok"] for v in final.values()))
    top = spec["desk"]["top_z"]
    conds = [lambda r: bool(r.get("charger_free")),
             lambda r: low_z(r["parts"]["charger"]) >= top + TOL["above_desk_mm"] / 1000,
             lambda r: on_mat(r, spec)["ok"]]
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
