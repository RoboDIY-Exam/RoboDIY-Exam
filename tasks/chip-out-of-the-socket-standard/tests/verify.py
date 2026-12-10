#!/usr/bin/env python3
"""Verifier of chip-out-of-the-socket: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: chip_up_mm (the
chip's underside above the socket), chip_tilt_deg, pins_bent (it tilted more than 8 deg while less than 3 mm out).

Success = the chip has come out of the socket (its underside 4 mm above it) AND its pins never bent (it never tilted more
than 8 deg while less than 3 mm out) AND it lies on the anti-static foam (its centre inside the foam's top, tilted less
than 10 deg, its underside within 2 mm of the foam's top) AND, for the last >= 1 s, it lies there, nothing of the robot
or its tool touches it, and it is still (pose finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s) AND it never touched
the floor AND physics integrity (the chip dynamic with gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): chip out of the socket, chip on the foam, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"out_mm": 4.0, "bent_deg": 8.0, "bent_mm": 3.0, "tilt_deg": 10.0, "foam_rest_mm": 2.0, "still_lin_mps": 0.01,
       "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["chip out of the socket", "chip on the foam", "done"]
PARTS = ("chip",)


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def out_of_socket(row, spec):
    return float(row["parts"]["chip"]["pos"][2]) >= spec["socket"]["top_z"] + TOL["out_mm"] / 1000.0


def in_socket(row, spec):
    """The chip's pins still in the socket: its centre over the socket and its underside less than 3 mm above it."""
    p = row["parts"]["chip"]["pos"]; s = spec["socket"]
    return (math.hypot(p[0] - s["center_xy"][0], p[1] - s["center_xy"][1]) < 0.010
            and float(p[2]) < s["top_z"] + TOL["bent_mm"] / 1000.0)


def on_foam(row, spec):
    c = row["parts"]["chip"]; p = np.array(c["pos"], float); f = spec["foam"]; F = np.array(f["center_xy"])
    tl = tilt_deg(c["quat_wxyz"])
    co, si = math.cos(math.radians(f["yaw_deg"])), math.sin(math.radians(f["yaw_deg"]))
    dx, dy = p[0] - F[0], p[1] - F[1]
    lx, ly = co * dx + si * dy, -si * dx + co * dy                # in the foam's frame
    inside = abs(lx) <= f["size"][0] / 2 and abs(ly) <= f["size"][1] / 2
    dz = (p[2] - f["top_z"]) * 1000
    return {"ok": bool(inside and tl < TOL["tilt_deg"] and -1.0 <= dz <= TOL["foam_rest_mm"]),
            "offset_from_foam_centre_mm": [round(lx * 1000, 1), round(ly * 1000, 1)],
            "underside_above_foam_mm": round(dz, 2), "tilt_deg": round(tl, 2)}


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the chip that carry a force (> 5 mN)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "chip" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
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
    t_o = next((r["t"] for r in trace if out_of_socket(r, spec)), None)
    final["out_of_socket"] = {"ok": t_o is not None, "t": t_o}
    insock = [r for r in trace if in_socket(r, spec)]
    bent = [r for r in insock if tilt_deg(r["parts"]["chip"]["quat_wxyz"]) > TOL["bent_deg"]]
    mt = max((tilt_deg(r["parts"]["chip"]["quat_wxyz"]) for r in insock), default=0.0)
    final["pins_straight"] = {"ok": not bent, "max_tilt_in_socket_deg": round(mt, 2), "first_bend_t": bent[0]["t"] if bent else None}
    final["on_foam"] = on_foam(trace[-1], spec)
    tch = robot_on(trace[-1])
    final["released"] = {"ok": bool(not tch), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not on_foam(r, spec)["ok"]:
            hold_ok = False; bad = {"t": r["t"], "on_foam": on_foam(r, spec)["ok"], "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "chip" in k.split("|") and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: out_of_socket(r, spec), lambda r: on_foam(r, spec)["ok"]]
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
