#!/usr/bin/env python3
"""Verifier of crucible-out-of-the-furnace: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: cr_lifted
(latched: its foot rose 4 mm off the well's floor), cr_out (latched: it came up out of the well, its foot above the
furnace's top), cr_tilt_deg, cr_tilt_max_deg, cr_up_mm (its foot above the tile's top), cr_off_mm (its foot's middle off the
tile's middle, the larger of x and y), cr_low_z.

Success = at the end the crucible stands on the tile (its foot within 1 mm of the tile's top, its middle within 30 mm
of the tile's middle in x and in y, tilted at most 5 deg) AND it never tilted more than 15 deg (the melt) AND nothing of
the robot itself (only a tool may) ever touched the furnace (it is hot) AND, for the last >= 1 s, nothing of the robot
or its tool touches the crucible, nothing is attached, and it stays put (it moves at most 1 mm) AND physics integrity
(the crucible dynamic with gravity at the end; no joint on it).

Stages (in order, each a state of the world): crucible lifted, crucible out of the furnace, crucible on the tile, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"up_mm": 1.0, "off_mm": 30.0, "tilt_deg": 5.0, "spill_deg": 15.0, "still_mm": 1.0, "hold_s": 1.0}
STAGES = ["crucible lifted", "crucible out of the furnace", "crucible on the tile", "done"]


def robot_on(row):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "crucible" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def robot_on_furnace(row):
    for k, v in row.get("contacts", {}).items():
        names = k.split("|")
        if "furnace" in names and any(n.startswith("robot:") for n in names):
            return k
    return None


def pos(row):
    p = row.get("parts", {}).get("crucible", {}).get("pos")
    return None if p is None else [float(x) for x in p]


def on_tile(row):
    return bool(abs(float(row.get("cr_up_mm", 1e3))) <= TOL["up_mm"] and float(row.get("cr_off_mm", 1e3)) <= TOL["off_mm"]
                and float(row.get("cr_tilt_deg", 90.0)) <= TOL["tilt_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["crucible_on_the_tile"] = {"ok": on_tile(last), **{k: last.get(k) for k in ("cr_up_mm", "cr_off_mm", "cr_tilt_deg")}}
    tmax = max(float(r.get("cr_tilt_deg", 0.0)) for r in trace)
    final["never_spilled"] = {"ok": tmax <= TOL["spill_deg"], "tilt_max_deg": round(tmax, 2)}
    hit = next(((r["t"], robot_on_furnace(r)) for r in trace if robot_on_furnace(r)), None)
    final["robot_kept_off_the_furnace"] = {"ok": hit is None, "first": hit}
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
    conds = [lambda r: bool(r.get("cr_lifted")), lambda r: bool(r.get("cr_out")), on_tile]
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
