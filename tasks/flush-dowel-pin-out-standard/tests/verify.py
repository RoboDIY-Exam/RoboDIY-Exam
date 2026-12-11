#!/usr/bin/env python3
"""Verifier of flush-dowel-pin-out: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: pin_down_mm (the
pin's bottom below its pressed-in place), pin_freed (the press fit has let go).

Success = the pin has come all the way out of the plate (both its ends at least 1 mm below the plate's underside) AND
it lies in the catch tray (its centre inside the tray's walls and below their tops) AND, for the last >= 1 s, it lies
there, nothing of the robot or its tool touches it, and it is still (pose finite differences: |v| < 1 cm/s, |w| < 0.1
rad/s) AND it never touched the floor AND physics integrity (the pin dynamic with gravity at the end; every joint on
it declared).

Stages (in order, each a state of the world): pin out of the plate, pin in the tray, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"out_mm": 1.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["pin out of the plate", "pin in the tray", "done"]
PARTS = ("pin",)


def rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def ends(row, spec):
    """The pin's two end centres (world)."""
    b = row["parts"]["pin"]; p = np.array(b["pos"], float)
    return p, p + rotm(b["quat_wxyz"]) @ np.array([0.0, 0.0, spec["pin"]["length"]])


def out_of_plate(row, spec):
    """Both of the pin's ends below the plate's underside (by TOL out_mm)."""
    e0, e1 = ends(row, spec)
    return max(float(e0[2]), float(e1[2])) <= spec["plate"]["bottom_z"] - TOL["out_mm"] / 1000.0


def in_tray(row, spec):
    e0, e1 = ends(row, spec); p = (e0 + e1) / 2; t = spec["tray"]; T = np.array(t["center_xy"])
    c, s = math.cos(math.radians(t["yaw_deg"])), math.sin(math.radians(t["yaw_deg"]))
    dx, dy = p[0] - T[0], p[1] - T[1]
    lx, ly = c * dx + s * dy, -s * dx + c * dy                    # in the tray's frame
    ix, iy = t["size"][0] / 2 - 0.003, t["size"][1] / 2 - 0.003    # inside the walls
    inside = abs(lx) <= ix and abs(ly) <= iy
    dz = (p[2] - t["floor_z"]) * 1000
    return {"ok": bool(inside and dz <= t["size"][2] * 1000),
            "offset_from_tray_centre_mm": [round(lx * 1000, 1), round(ly * 1000, 1)], "centre_above_tray_floor_mm": round(dz, 2)}


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the pin that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "pin" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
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
    t_o = next((r["t"] for r in trace if out_of_plate(r, spec)), None)
    final["out_of_plate"] = {"ok": t_o is not None, "t": t_o}
    final["in_tray"] = in_tray(trace[-1], spec)
    tch = robot_on(trace[-1])
    final["released"] = {"ok": bool(not tch), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not in_tray(r, spec)["ok"]:
            hold_ok = False; bad = {"t": r["t"], "in_tray": in_tray(r, spec)["ok"], "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "pin" in k.split("|") and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: out_of_plate(r, spec), lambda r: in_tray(r, spec)["ok"]]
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
