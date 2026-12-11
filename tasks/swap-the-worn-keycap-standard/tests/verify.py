#!/usr/bin/env python3
"""Verifier of swap-the-worn-keycap: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: old_off
(latched: the worn keycap's foot rose 3 mm above the seat), old_in_bin, old_up_mm, new_off_mm (the new keycap's middle
from the seat's axis), new_up_mm (its foot above the seat), new_turn_deg (from the keyboard's), new_tilt_deg,
new_press_N / new_press_peak_N, clicked (latched: the new keycap clicked onto the stem), new_in_bin, old_low_z /
new_low_z (each keycap's lowest point).

Success = at the end the worn keycap lies in the bin AND the new keycap is on its switch: it clicked on (pressed harder
than its hidden press-on force while seated), its middle within 0.6 mm of the seat's axis, its foot within 0.4 mm of
the seat, turned at most 3 deg from the keyboard (its legend the right way round) AND the other keys were spared (the
robot and its tool never pushed on the keyboard harder than 15 N) AND, for the last >= 1 s, nothing of the robot or
its tool touches either keycap and nothing is attached AND neither keycap ever fell below the bench's top AND physics
integrity (both keycaps dynamic with gravity at the end; every joint on them declared; no suction joint left on).

Stages (in order, each a state of the world): worn keycap off, worn keycap in the bin, new keycap on, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"off_mm": 0.6, "up_mm": 0.4, "turn_deg": 3.0, "keys_N": 15.0, "hold_s": 1.0, "worktop_z": 0.78}
STAGES = ["worn keycap off", "worn keycap in the bin", "new keycap on", "done"]
CAPS = ("old_cap", "new_cap")


def robot_on(row):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in CAPS) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def keys_push(row):
    f = 0.0
    for k, v in row.get("contacts", {}).items():
        names = k.split("|")
        if ("keyboard" in names or "switch" in names) and ("tool:" in k or "robot:" in k):
            f = max(f, float(v.get("F", 0.0)) if isinstance(v, dict) else 0.0)
    return f


def new_on(row):
    return bool(row.get("clicked") and float(row.get("new_off_mm", 1e3)) <= TOL["off_mm"] and abs(float(row.get("new_up_mm", 1e3))) <= TOL["up_mm"]
                and abs(float(row.get("new_turn_deg", 90.0))) <= TOL["turn_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["worn_keycap_in_bin"] = {"ok": bool(last.get("old_in_bin")), "old_up_mm": last.get("old_up_mm")}
    final["new_keycap_on"] = {"ok": new_on(last), **{k: last.get(k) for k in ("clicked", "new_off_mm", "new_up_mm", "new_turn_deg")}}
    kmax = max(keys_push(r) for r in trace)
    final["other_keys_spared"] = {"ok": kmax <= TOL["keys_N"], "max_push_N": round(kmax, 2)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("attached"):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "attached": r.get("attached")}; break
    final["released_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    low = min(min(float(r.get("old_low_z", 9.0)), float(r.get("new_low_z", 9.0))) for r in trace)
    final["nothing_dropped"] = {"ok": low > TOL["worktop_z"] - 0.005, "lowest_z": round(low, 4)}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("old_off")), lambda r: bool(r.get("old_in_bin")), new_on]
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
