#!/usr/bin/env python3
"""Verifier of the-full-cryo-box: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row, for each box k:
box{k}_ship_dx_mm, box{k}_ship_dy_mm (its middle from the shipper's middle), box{k}_floor_mm (its underside above the
shipper's floor), box{k}_up_mm (its underside above the bench), box{k}_tilt_deg; and full_box (which one holds the
samples).

Success = at the end the full box lies in the shipper (its middle within 15 mm of the shipper's middle in x and in y,
its underside within 5 mm of the shipper's floor, tilted less than 10 deg) AND the other two stand on the bench outside
the shipper (their undersides within 5 mm of the bench, tilted less than 10 deg) AND no box ever tipped over (more
than 45 deg) AND, for the last >= 1 s, all this holds, nothing of the robot or its tool touches a box, and the boxes are
still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND no box ever touched the floor AND physics integrity (the boxes dynamic with
gravity at the end).

Stages (in order, each a state of the world): a box lifted (10 mm), the full box in the shipper, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"ship_xy_mm": 15.0, "floor_mm": 5.0, "tilt_deg": 10.0, "tipped_deg": 45.0, "outside_mm": 110.0, "lifted_mm": 10.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["a box lifted", "the full box in the shipper", "done"]
BOXES = ("box0", "box1", "box2")


def robot_on(row, names):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def in_shipper(row, k):
    return bool(abs(float(row.get(f"box{k}_ship_dx_mm", 1e4))) <= TOL["ship_xy_mm"] and abs(float(row.get(f"box{k}_ship_dy_mm", 1e4))) <= TOL["ship_xy_mm"]
                and -2.0 <= float(row.get(f"box{k}_floor_mm", 1e4)) <= TOL["floor_mm"] and float(row.get(f"box{k}_tilt_deg", 90.0)) < TOL["tilt_deg"])


def on_bench_outside(row, k):
    return bool(-2.0 <= float(row.get(f"box{k}_up_mm", 1e4)) <= TOL["floor_mm"] and float(row.get(f"box{k}_tilt_deg", 90.0)) < TOL["tilt_deg"]
                and (abs(float(row.get(f"box{k}_ship_dx_mm", 0.0))) > TOL["outside_mm"] or abs(float(row.get(f"box{k}_ship_dy_mm", 0.0))) > TOL["outside_mm"]))


def placed(row):
    f = int(row.get("full_box", -1))
    return f in (0, 1, 2) and in_shipper(row, f) and all(on_bench_outside(row, k) for k in range(3) if k != f)


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for b in BOXES:
            q0, q1 = np.array(r0["parts"][b]["quat_wxyz"]), np.array(r1["parts"][b]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][b]["pos"]) - np.array(r0["parts"][b]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"] = lin; r1["_ang"] = ang
    last = trace[-1]; final = {}; f = int(last.get("full_box", -1))
    final["full_box_in_shipper"] = {"ok": f in (0, 1, 2) and in_shipper(last, f), "full_box": f,
                                    **{k: last.get(f"box{f}_{k}") for k in ("ship_dx_mm", "ship_dy_mm", "floor_mm", "tilt_deg")}}
    final["others_on_the_bench"] = {"ok": f in (0, 1, 2) and all(on_bench_outside(last, k) for k in range(3) if k != f),
                                    "boxes": {k: {"up_mm": last.get(f"box{k}_up_mm"), "tilt_deg": last.get(f"box{k}_tilt_deg")} for k in range(3) if k != f}}
    tipped = sorted({k for r in trace for k in range(3) if float(r.get(f"box{k}_tilt_deg", 0.0)) > TOL["tipped_deg"]})
    final["nothing_tipped_over"] = {"ok": not tipped, "tipped": tipped}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, BOXES)
        if k_ or not placed(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if any(b in k.split("|") for b in BOXES) and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: max(float(r.get(f"box{k}_up_mm", 0.0)) for k in range(3)) >= TOL["lifted_mm"],
             lambda r: int(r.get("full_box", -1)) in (0, 1, 2) and in_shipper(r, int(r["full_box"]))]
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
