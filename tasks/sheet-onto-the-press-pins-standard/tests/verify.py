#!/usr/bin/env python3
"""Verifier of sheet-onto-the-press-pins: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: sheet_free
(latched: its underside rose 2 mm off the stack), sheet_above_die_mm (its underside's middle above the die's top),
sheet_tilt_deg, hole_off_mm (the larger of its two holes' offsets from the pins), sheet_low_z (its lowest corner).

Success = at the end the sheet lies on the die over both pins (its underside within 0.5 mm of the die's top, tilted at
most 1 deg, each hole's middle within 1.25 mm of a pin's axis) AND it never touched the bench (dropped or dragged) AND,
for the last >= 1 s, nothing of the robot or its tool touches it, nothing is attached, and it stays put (it moves at
most 1 mm) AND physics integrity (the sheet dynamic with gravity at the end; every joint on it declared; no suction
joint left on).

Stages (in order, each a state of the world): sheet off the stack, sheet on the pins, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"z_mm": 0.5, "tilt_deg": 1.0, "hole_mm": 1.25, "still_mm": 1.0, "hold_s": 1.0, "bench_N": 0.05}
STAGES = ["sheet off the stack", "sheet on the pins", "done"]


def robot_on(row):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "sheet" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def on_bench(row):
    for k, v in row.get("contacts", {}).items():
        names = k.split("|")
        if "sheet" in names and ("bench" in names or "floor" in names):
            if (float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0) > TOL["bench_N"]:
                return True
    return False


def pos(row):
    p = row.get("parts", {}).get("sheet", {}).get("pos")
    return None if p is None else [float(x) for x in p]


def on_pins(row):
    return bool(abs(float(row.get("sheet_above_die_mm", 1e3))) <= TOL["z_mm"] and float(row.get("sheet_tilt_deg", 90.0)) <= TOL["tilt_deg"]
                and float(row.get("hole_off_mm", 1e3)) <= TOL["hole_mm"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["sheet_on_the_pins"] = {"ok": on_pins(last), **{k: last.get(k) for k in ("sheet_above_die_mm", "sheet_tilt_deg", "hole_off_mm")}}
    hit = next((r["t"] for r in trace if on_bench(r)), None)
    final["never_on_the_bench"] = {"ok": hit is None, "first_t": hit}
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
    conds = [lambda r: bool(r.get("sheet_free")), on_pins]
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
