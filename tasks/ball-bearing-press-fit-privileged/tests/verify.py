#!/usr/bin/env python3
"""Verifier of ball-bearing-press-fit: judges the recorded live episode from its files, with no learned judge and nothing the
agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the bearing is seated in the housing bore (its lower face within 0.3 mm of the bore shoulder, its axis within
0.5 mm of the bore axis, tilt < 0.5 deg) AND no brinelling (the axial force the robot or a tool put on the bearing within
16 mm of its axis, normal + friction, never exceeded 40 N as a mean over any 1/30 s window: impulse / time, so blows count
by their impulse) AND, for the last >= 1 s, the bearing is released (no robot/tool contact), still (|v| < 1 cm/s,
|w| < 0.1 rad/s) and seated AND it never touched the floor AND physics integrity (dynamic with gravity, no undeclared
joint on it).

Stages (in order, each a state of the world): bearing lifted (>= 10 mm above where it lay), bearing in the bore (its lower
face below the housing top face, axis within 1 mm of the bore axis), bearing seated (the seat condition above), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"seat_mm": 0.3, "axis_mm": 0.5, "tilt_deg": 0.5, "inner_ring_radius_mm": 16.0, "inner_ring_axial_N": 40.0,
       "inner_ring_window_s": 1 / 30, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5,
       "lifted_mm": 10.0, "in_bore_axis_mm": 1.0}
B_W = 0.014
STAGES = ["bearing lifted", "bearing in the bore", "bearing seated", "done"]


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def geometry(row, spec):
    """Lower-face centre height above the shoulder (mm), axis offset from the bore axis (mm), tilt (deg)."""
    h = spec["housing"]; b = row["parts"]["bearing"]; c = np.array(b["pos"]); R = rot(b["quat_wxyz"])
    bottom = c - R @ np.array([0, 0, B_W / 2])
    dz = (bottom[2] - h["shoulder_z"]) * 1000
    lat = math.hypot(c[0] - h["center_xy"][0], c[1] - h["center_xy"][1]) * 1000
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
    return dz, lat, tilt, bottom


def seated(row, spec):
    dz, lat, tilt, _ = geometry(row, spec)
    return {"ok": bool(abs(dz) <= TOL["seat_mm"] and lat <= TOL["axis_mm"] and tilt < TOL["tilt_deg"]),
            "above_shoulder_mm": round(dz, 3), "axis_offset_mm": round(lat, 3), "tilt_deg": round(tilt, 3)}


def robot_contacts(row):
    return [k for k in row.get("contacts", {}) if "bearing" in k and ("tool:" in k or "robot:" in k)]


def stages_of(trace, spec, success):
    z0 = trace[0]["parts"]["bearing"]["pos"][2]
    top = spec["housing"]["top_z"]
    conds = [
        lambda r: r["parts"]["bearing"]["pos"][2] >= z0 + TOL["lifted_mm"] / 1000,
        lambda r: geometry(r, spec)[3][2] < top and geometry(r, spec)[1] <= TOL["in_bore_axis_mm"],
        lambda r: seated(r, spec)["ok"],
    ]
    out, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        out.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    out.append({"name": "done", "ok": bool(success and t_prev is not None), "t": trace[-1]["t"] if success and t_prev is not None else None})
    return out


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):                 # bearing velocities by finite differences of the logged pose
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["bearing"]["quat_wxyz"]), np.array(r1["parts"]["bearing"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["bearing"]["pos"]) - np.array(r0["parts"]["bearing"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt

    # 1. seated at the end
    p_seat = seated(trace[-1], spec)

    # 2. no brinelling: mean axial force on the inner ring over any 1/30 s window = the inner-ring axial impulse of one
    #    30 Hz log row / its duration (sustained pushes and short blows both count by their impulse; a longer window
    #    let a fast punch stroke through the shoes average out below the limit, measured)
    imp = [float(r.get("inner_ring_axial_impulse_Ns", 0.0)) for r in trace]
    means = [imp[i] / max(trace[i]["t"] - trace[i - 1]["t"], 1e-6) for i in range(1, len(imp))]
    mean = max(means or [0.0]); imax = int(np.argmax(means)) + 1 if means else 0
    peak = max(float(r.get("inner_ring_axial_N", 0.0)) for r in trace)
    p_brin = {"ok": bool(mean <= TOL["inner_ring_axial_N"]), "inner_ring_axial_N_window_mean": round(mean, 2),
              "at_t": trace[imax]["t"] if means else None, "single_step_peak_N": round(peak, 2),
              "impulse_logged": bool(any("inner_ring_axial_impulse_Ns" in r for r in trace))}

    # 3-5. released, still, and both (and seated) for the last >= 1 s
    last = trace[-1]
    p_rel = {"ok": not robot_contacts(last), "tool_contacts": robot_contacts(last)}
    p_still = {"ok": bool(last.get("_lin", 0.0) < TOL["still_lin_mps"] and last.get("_ang", 0.0) < TOL["still_ang_rps"]),
               "lin_mps": round(last.get("_lin", 0.0), 5), "ang_rps": round(last.get("_ang", 0.0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        c = robot_contacts(r)
        if c or r.get("_lin", 0.0) >= TOL["still_lin_mps"] or r.get("_ang", 0.0) >= TOL["still_ang_rps"] or not seated(r, spec)["ok"]:
            hold_ok = False
            bad = {"t": r["t"], "contacts": c, "lin_mps": round(r.get("_lin", 0.0), 4), "ang_rps": round(r.get("_ang", 0.0), 4)}
            break
    p_hold = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}

    # 6. never dropped
    ftouch = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if "bearing" in k and "floor" in k and v["F"] > TOL["floor_contact_N"]})
    p_drop = {"ok": bool(not ftouch and min(r["parts"]["bearing"]["pos"][2] for r in trace) > spec["worktop_z"] - 0.02),
              "floor_contacts": ftouch}

    # 7. physics integrity: the bearing is dynamic with gravity; no joint references it (none is declared on it)
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    p_int = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
             and all(j.get("declared") and not j.get("enabled") for j in joints), "parts": parts, "joints": joints}

    preds = {"bearing_seated": p_seat, "no_brinelling": p_brin, "released": p_rel, "still": p_still, "hold_1s_final": p_hold,
             "never_dropped": p_drop, "physics_integrity": p_int}
    success = all(p["ok"] for p in preds.values())
    return {"success": success, "predicates": preds, "stages": stages_of(trace, spec, success), "tolerances": TOL,
            "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
