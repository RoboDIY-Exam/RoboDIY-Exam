#!/usr/bin/env python3
"""Verifier of bushing-out-of-the-bore: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: bushing_up_mm (the
bushing's underside above its pressed-in place), bushing_freed (the press fit has let go).

Success = the bushing has come all the way out of the bore (its underside above the housing's top face) AND it stands
upright in the parts tray (its axis within 15 deg of vertical, its centre inside the tray's floor, its underside within
3 mm of the floor) AND, for the last >= 1 s, it stands there, nothing of the robot or its tool touches it, and it is
still (pose finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s) AND it never touched the floor AND physics integrity
(the bushing dynamic with gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): bushing out of the bore, bushing in the tray, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"out_mm": 1.0, "tilt_deg": 15.0, "tray_rest_mm": 3.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0,
       "floor_contact_N": 0.5}
STAGES = ["bushing out of the bore", "bushing in the tray", "done"]
PARTS = ("bushing",)


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def out_of_bore(row, spec):
    """The bushing's underside above the housing's top face (by TOL out_mm)."""
    return float(row["parts"]["bushing"]["pos"][2]) >= spec["housing"]["top_z"] + TOL["out_mm"] / 1000.0


def in_tray(row, spec):
    b = row["parts"]["bushing"]; p = np.array(b["pos"], float); t = spec["tray"]; T = np.array(t["center_xy"])
    tl = tilt_deg(b["quat_wxyz"])
    c, s = math.cos(math.radians(t["yaw_deg"])), math.sin(math.radians(t["yaw_deg"]))
    dx, dy = p[0] - T[0], p[1] - T[1]
    lx, ly = c * dx + s * dy, -s * dx + c * dy                    # in the tray's frame
    ix, iy = t["size"][0] / 2 - 0.004, t["size"][1] / 2 - 0.004    # inside the walls
    inside = abs(lx) <= ix and abs(ly) <= iy
    dz = (p[2] - t["floor_z"]) * 1000
    return {"ok": bool(inside and tl < TOL["tilt_deg"] and -1.0 <= dz <= TOL["tray_rest_mm"]),
            "offset_from_tray_centre_mm": [round(lx * 1000, 1), round(ly * 1000, 1)],
            "underside_above_tray_floor_mm": round(dz, 2), "tilt_deg": round(tl, 2)}


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the bushing that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "bushing" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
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
    t_o = next((r["t"] for r in trace if out_of_bore(r, spec)), None)
    final["out_of_bore"] = {"ok": t_o is not None, "t": t_o}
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
                    if "bushing" in k.split("|") and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: out_of_bore(r, spec), lambda r: in_tray(r, spec)["ok"]]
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
