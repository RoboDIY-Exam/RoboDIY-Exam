#!/usr/bin/env python3
"""Verifier of cpu-into-the-socket: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: cpu_dx_mm,
cpu_dy_mm (the CPU's middle from the socket's middle), cpu_bed_mm (its underside above the socket's pin bed),
cpu_yaw_deg (0 = its gold triangle on the socket's marked corner), cpu_tilt_deg, cpu_up_mm (above the tray's floor),
plate_deg (how far the load plate is open; 0 = closed).

Success = at the end the CPU is seated in the socket (its middle within 0.5 mm of the socket's middle in x and in y,
its underside within 0.3 mm of the pin bed, turned less than 2 deg from the marked way, tilted less than 1 deg) AND
the load plate is closed (open less than 3 deg) AND the CPU never came down onto the pins faster than 0.15 m/s (while
over the socket: its middle within 5 mm of the socket's, its underside less than 1 mm above the pins) AND, for the last
>= 1 s, all this holds, nothing of the robot or its tool touches the CPU or the plate, and the CPU is still (|v| < 1
cm/s, |w| < 0.1 rad/s) AND the CPU never touched the bench, the board or the floor AND physics integrity (the CPU and the
plate dynamic with gravity at the end; every joint on them declared; no suction joint left on).

Stages (in order, each a state of the world): CPU lifted (10 mm), CPU seated, plate closed, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"xy_mm": 0.5, "bed_mm": 0.3, "yaw_deg": 2.0, "tilt_deg": 1.0, "plate_deg": 3.0, "pin_speed_mps": 0.15, "over_mm": 5.0,
       "near_bed_mm": 1.0, "lifted_mm": 10.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["CPU lifted", "CPU seated", "plate closed", "done"]


def robot_on(row, names):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def seated(row):
    return bool(abs(float(row.get("cpu_dx_mm", 1e3))) <= TOL["xy_mm"] and abs(float(row.get("cpu_dy_mm", 1e3))) <= TOL["xy_mm"]
                and abs(float(row.get("cpu_bed_mm", 1e3))) <= TOL["bed_mm"] and abs(float(row.get("cpu_yaw_deg", 180.0))) < TOL["yaw_deg"]
                and float(row.get("cpu_tilt_deg", 90.0)) < TOL["tilt_deg"])


def closed(row):
    return bool(float(row.get("plate_deg", 180.0)) < TOL["plate_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        p0, p1 = np.array(r0["parts"]["cpu"]["pos"]), np.array(r1["parts"]["cpu"]["pos"])
        q0, q1 = np.array(r0["parts"]["cpu"]["quat_wxyz"]), np.array(r1["parts"]["cpu"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(p1 - p0)) / dt
        r1["_vz"] = float(p1[2] - p0[2]) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["cpu_seated"] = {"ok": seated(last), **{k: last.get(k) for k in ("cpu_dx_mm", "cpu_dy_mm", "cpu_bed_mm", "cpu_yaw_deg", "cpu_tilt_deg")}}
    final["plate_closed"] = {"ok": closed(last), "plate_deg": last.get("plate_deg")}
    fast = [{"t": r["t"], "vz_mps": round(r["_vz"], 3)} for r in trace
            if "_vz" in r and math.hypot(float(r.get("cpu_dx_mm", 1e3)), float(r.get("cpu_dy_mm", 1e3))) <= TOL["over_mm"]
            and float(r.get("cpu_bed_mm", 1e3)) < TOL["near_bed_mm"] and r["_vz"] < -TOL["pin_speed_mps"]]
    final["pins_safe"] = {"ok": not fast, "too_fast": fast[:5]}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, ("cpu", "plate"))
        if k_ or not seated(r) or not closed(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "cpu_bed_mm": r.get("cpu_bed_mm"), "plate_deg": r.get("plate_deg")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "cpu" in k.split("|") and ("floor" in k or "bench" in k or "board" in k.split("|"))
                    and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("cpu_up_mm", 0.0)) >= TOL["lifted_mm"], seated, closed]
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
