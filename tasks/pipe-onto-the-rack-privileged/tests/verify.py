#!/usr/bin/env python3
"""Verifier of pipe-onto-the-rack: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: pipe_tilt_deg
(its axis from level), pipe_tilt_max_deg, pipe_up_mm (its middle above where it rests in the V-blocks),
pipe_rack_dz_mm / pipe_rack_dx_mm (the larger of its axis's offsets from the saddles' rest line at the two saddles,
in height and along x), pipe_dy_mm (its middle off y = 0), lifted (latched).

Success = at the end the pipe lies in both of the rack's saddles (its axis within 3 mm of the saddles' rest height and
within 6 mm of the rack's x at both saddles, its middle within 30 mm of y = 0, tilted at most 1.5 deg) AND it never
tilted more than 5 deg (its sand) AND it never touched the bench (dropped) AND, for the last >= 1 s, nothing of either
arm or its tools touches it, nothing is attached, and it stays put (it moves at most 1 mm) AND physics integrity (the
pipe dynamic with gravity at the end; no joint on it).

Stages (in order, each a state of the world): pipe lifted (20 mm off its V-blocks), over the rack, in the saddles, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"dz_mm": 3.0, "dx_mm": 6.0, "dy_mm": 30.0, "tilt_deg": 1.5, "tilt_max_deg": 5.0, "still_mm": 1.0, "hold_s": 1.0, "bench_N": 0.05}
STAGES = ["pipe lifted", "pipe over the rack", "pipe in the saddles", "done"]


def robot_on(row):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "pipe" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def on_bench(row):
    for k, v in row.get("contacts", {}).items():
        names = k.split("|")
        if "pipe" in names and ("bench" in names or "floor" in names) and (float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0) > TOL["bench_N"]:
            return True
    return False


def pos(row):
    p = row.get("parts", {}).get("pipe", {}).get("pos")
    return None if p is None else [float(x) for x in p]


def on_rack(row):
    return bool(float(row.get("pipe_rack_dz_mm", 1e3)) <= TOL["dz_mm"] and float(row.get("pipe_rack_dx_mm", 1e3)) <= TOL["dx_mm"]
                and abs(float(row.get("pipe_dy_mm", 1e3))) <= TOL["dy_mm"] and float(row.get("pipe_tilt_deg", 90.0)) <= TOL["tilt_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["pipe_in_the_saddles"] = {"ok": on_rack(last), **{k: last.get(k) for k in ("pipe_rack_dz_mm", "pipe_rack_dx_mm", "pipe_dy_mm", "pipe_tilt_deg")}}
    tmax = max(float(r.get("pipe_tilt_deg", 0.0)) for r in trace)
    final["kept_level"] = {"ok": tmax <= TOL["tilt_max_deg"], "tilt_max_deg": round(tmax, 3)}
    hit = next((r["t"] for r in trace if on_bench(r)), None)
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
    conds = [lambda r: bool(r.get("lifted")),
             lambda r: float(r.get("pipe_rack_dx_mm", 1e3)) <= 10.0 and float(r.get("pipe_up_mm", 0.0)) > 150.0, on_rack]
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
