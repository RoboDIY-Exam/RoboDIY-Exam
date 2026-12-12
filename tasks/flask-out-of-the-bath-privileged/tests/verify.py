#!/usr/bin/env python3
"""Verifier of flask-out-of-the-bath: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: fk_free
(latched: the clamp let go), fk_out (latched: its base rose above the bath's rim), fk_tilt_deg, fk_up_mm (its base
above the mat's top), fk_off_mm (its base's middle off the mat's middle), fk_low_z. The bath's place comes from the
record's scene_spec.json, the hand's from each row (hand_pos: the wrist flange; the hand's lower face 66 mm below it).

Success = at the end the flask stands on the cork mat (its base within 1 mm of the mat's top and within 25 mm of its
middle, tilted at most 3 deg) AND it never tilted more than 20 deg (its medium) AND nothing of the robot itself ever
touched the bath or the other flasks, and the hand's lower face never went below the water's surface over the tank
(the water is hot; only a tool may go in) AND, for the last >= 1 s, nothing of the robot or its tool touches the
flask, nothing is attached, and it stays put (it moves at most 1 mm) AND physics integrity (the flask dynamic with
gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): flask out of its clamp, flask out of the bath, flask on the mat, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"up_mm": 1.0, "off_mm": 25.0, "tilt_deg": 3.0, "spill_deg": 20.0, "still_mm": 1.0, "hold_s": 1.0, "hand_face_m": 0.066}
STAGES = ["flask out of its clamp", "flask out of the bath", "flask on the mat", "done"]


def robot_on(row):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "flask" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k)
    return keys


def robot_in_bath(row, bath):
    for k in row.get("contacts", {}):
        names = k.split("|")
        if ("bath" in names or "other flask" in names) and any(n.startswith("robot:") for n in names):
            return k
    h = row.get("hand_pos")
    if h is not None:
        bx, by = bath["center_xy"]; X, Y = bath["inside"]
        if abs(h[0] - bx) < X / 2 and abs(h[1] - by) < Y / 2 and h[2] - TOL["hand_face_m"] < bath["water_z"]:
            return "hand below the water"
    return None


def pos(row):
    p = row.get("parts", {}).get("flask", {}).get("pos")
    return None if p is None else [float(x) for x in p]


def on_mat(row):
    return bool(abs(float(row.get("fk_up_mm", 1e3))) <= TOL["up_mm"] and float(row.get("fk_off_mm", 1e3)) <= TOL["off_mm"]
                and float(row.get("fk_tilt_deg", 90.0)) <= TOL["tilt_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    spec = json.loads((ep / "scene_spec.json").read_text()) if (ep / "scene_spec.json").exists() else {}
    if len(trace) < 40 or "bath" not in spec:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace), "spec": "bath" in spec}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["flask_on_the_mat"] = {"ok": on_mat(last), **{k: last.get(k) for k in ("fk_up_mm", "fk_off_mm", "fk_tilt_deg")}}
    tmax = max(float(r.get("fk_tilt_deg", 0.0)) for r in trace)
    final["never_spilled"] = {"ok": tmax <= TOL["spill_deg"], "tilt_max_deg": round(tmax, 2)}
    hit = next(((r["t"], robot_in_bath(r, spec["bath"])) for r in trace if robot_in_bath(r, spec["bath"])), None)
    final["robot_kept_out_of_the_water"] = {"ok": hit is None, "first": hit}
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
    conds = [lambda r: bool(r.get("fk_free")), lambda r: bool(r.get("fk_out")), on_mat]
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
