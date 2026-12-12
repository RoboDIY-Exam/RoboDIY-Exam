#!/usr/bin/env python3
"""Verifier of toast-out-of-the-toaster: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: toast_free
(latched: it rose 3 mm), toast_out (latched: its lowest point rose above the toaster's top), toast_inside,
toast_plate_r_mm (its middle from the plate's centre), toast_above_plate_mm (its lowest point above the plate),
toast_low_z.

Success = at the end the slice is out of the toaster and lies on the plate (its middle within 100 mm of the plate's
centre, its lowest point at most 3 mm above the plate's floor, touching the plate) AND it never touched the counter
(dropped) AND, for the last >= 1 s, nothing of the robot or its tool touches it, nothing is attached, and it stays put
(it moves at most 1 mm) AND physics integrity (the slice dynamic with gravity at the end; only declared joints on it).

Stages (in order, each a state of the world): slice out of the toaster, slice on the plate, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"plate_r_mm": 100.0, "up_mm": 3.0, "still_mm": 1.0, "hold_s": 1.0, "counter_N": 0.05}
STAGES = ["slice out of the toaster", "slice on the plate", "done"]


def robot_on(row):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "toast" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def on_counter(row):
    for k, v in row.get("contacts", {}).items():
        names = k.split("|")
        if "toast" in names and ("counter" in names or "floor" in names) and (float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0) > TOL["counter_N"]:
            return True
    return False


def pos(row):
    p = row.get("parts", {}).get("toast", {}).get("pos")
    return None if p is None else [float(x) for x in p]


def on_plate(row):
    touch = any("toast" in k.split("|") and "plate" in k.split("|") for k in row.get("contacts", {}))
    return bool(not row.get("toast_inside", True) and float(row.get("toast_plate_r_mm", 1e3)) <= TOL["plate_r_mm"]
                and float(row.get("toast_above_plate_mm", 1e3)) <= TOL["up_mm"] and touch)


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["slice_on_the_plate"] = {"ok": on_plate(last), **{k: last.get(k) for k in ("toast_plate_r_mm", "toast_above_plate_mm", "toast_inside")}}
    hit = next((r["t"] for r in trace if on_counter(r)), None)
    final["never_dropped"] = {"ok": hit is None, "first_t": hit}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    p0 = pos(win[0]); drift = 0.0
    for r in win:
        p = pos(r)
        if p0 is not None and p is not None:
            drift = max(drift, 1000.0 * math.dist(p, p0))
        if robot_on(r) or r.get("attached"):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "attached": r.get("attached")}; break
    if drift > TOL["still_mm"]:
        hold_ok = False
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "moved_mm": round(drift, 2), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("toast_out")), on_plate]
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
