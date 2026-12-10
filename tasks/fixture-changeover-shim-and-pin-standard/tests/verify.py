#!/usr/bin/env python3
"""Verifier of fixture-changeover-shim-and-pin: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the shim is seated in the locator slot (its lowest point within 0.6 mm of the slot floor and no more than
1.0 mm below it, inside the slot, tilt < 3 deg) AND the dowel pin is set (its top 12.0 +- 0.3 mm above the counterbore
floor, its axis within 0.3 mm of the bore axis, tilt < 2 deg) AND, for the last >= 1 s, both are released (no robot or
tool contact, no vacuum hold) and still (|v| < 1 cm/s, |w| < 0.1 rad/s, from finite differences of the logged poses) and
the two conditions above hold AND no part ever touched the floor AND physics integrity (parts dynamic with gravity; no
joint references a part).

Stages (in order, each a state of the world): shim seated, pin in the bore (its lower end below the counterbore floor,
axis within 1 mm of the bore axis), pin set to height, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"shim_floor_mm": 0.6, "shim_below_floor_mm": 1.0, "shim_tilt_deg": 3.0, "pin_height_mm": 0.3, "pin_lateral_mm": 0.3,
       "pin_tilt_deg": 2.0, "in_bore_lateral_mm": 1.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0,
       "floor_contact_N": 0.5}
STAGES = ["shim seated", "pin in the bore", "pin set to height", "done"]
PARTS = ["shim", "pin"]


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_deg(q):
    return math.degrees(math.acos(max(-1., min(1., R(q)[2, 2]))))


def predicates_at(row, spec):
    out = {}
    lc = spec["locator"]; sh = spec["shim"]; Lx, Ty, Hz = sh["size"]
    s = row["parts"]["shim"]; p = np.array(s["pos"]); Rm = R(s["quat_wxyz"])
    corners = [p + Rm @ np.array([sx * Lx / 2, sy * Ty / 2, -Hz / 2]) for sx in (-1, 1) for sy in (-1, 1)]
    bottom = min(c[2] for c in corners)
    dz = (bottom - lc["slot_floor_z"]) * 1000
    cx, cy = lc["center_xy"]
    inside = all(abs(c[0] - cx) <= lc["slot_length"] / 2 + 1e-4 and abs(c[1] - cy) <= lc["slot_width"] / 2 + 3e-4 for c in corners)
    out["shim_seated"] = {"ok": bool(dz <= TOL["shim_floor_mm"] and dz >= -TOL["shim_below_floor_mm"] and inside and tilt_deg(s["quat_wxyz"]) < TOL["shim_tilt_deg"]),
                          "bottom_above_floor_mm": round(dz, 3), "inside_slot": bool(inside), "tilt_deg": round(tilt_deg(s["quat_wxyz"]), 3),
                          "top_below_block_top_mm": round((lc["top_z"] - max((p + Rm @ np.array([0, 0, Hz / 2]))[2], 0)) * 1000, 2)}
    bo = spec["boss"]; pn = row["parts"]["pin"]; c = np.array(pn["pos"]); Rp = R(pn["quat_wxyz"])
    pb = c + Rp @ np.array([0, 0, -spec["pin"]["length"] / 2])
    depth = (bo["cb_floor_z"] - pb[2]) * 1000
    lat = math.hypot(c[0] - bo["center_xy"][0], c[1] - bo["center_xy"][1]) * 1000
    pt = c + Rp @ np.array([0, 0, spec["pin"]["length"] / 2])
    prot = (pt[2] - bo["cb_floor_z"]) * 1000; tgt = 1000 * spec["pin"]["target_protrusion"]
    out["pin_inserted"] = {"ok": bool(abs(prot - tgt) <= TOL["pin_height_mm"] and lat < TOL["pin_lateral_mm"] and tilt_deg(pn["quat_wxyz"]) < TOL["pin_tilt_deg"]),
                           "protrusion_mm": round(prot, 3), "target_mm": tgt, "lateral_mm": round(lat, 3), "tilt_deg": round(tilt_deg(pn["quat_wxyz"]), 3),
                           "in_bore": bool(depth > 0 and lat <= TOL["in_bore_lateral_mm"])}
    touching = [k for k in row.get("contacts", {}) if any(pp in k for pp in PARTS) and ("tool:" in k or "robot:" in k)]
    lin, ang = row.get("_fd_lin", 0.0), row.get("_fd_ang", 0.0)
    out["released"] = {"ok": bool(not touching and not row.get("vacuum") and not row.get("attached")), "tool_contacts": touching}
    out["still"] = {"ok": bool(lin < TOL["still_lin_mps"] and ang < TOL["still_ang_rps"]), "max_lin_mps": round(float(lin), 5), "max_ang_rps": round(float(ang), 5)}
    return out


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    # stillness from the recorded POSES (finite differences between consecutive 30 Hz samples): the PhysX velocity
    # readback of a part clamped by a spring shoe can report a constant non-zero velocity while the pose does not change
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin, ang = 0.0, 0.0
        for k in PARTS:
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_fd_lin"], r1["_fd_ang"] = lin, ang
    final = predicates_at(trace[-1], spec)
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        pr = predicates_at(r, spec)
        if not all(pr[k]["ok"] for k in ["shim_seated", "pin_inserted", "released", "still"]):
            hold_ok = False; bad = {"t": r["t"], **{k: bool(pr[k]["ok"]) for k in pr}}; break
    floor_touch = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if "floor" in k and any(p in k for p in PARTS) and v["F"] > TOL["floor_contact_N"]})
    zmin = {k: min(r["parts"][k]["pos"][2] for r in trace) for k in PARTS}
    dropped = bool(floor_touch) or any(z < spec["worktop_z"] - 0.05 for z in zmin.values())
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    integ = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
             and all(j.get("declared") and not j.get("enabled") for j in joints), "parts": parts, "joints": joints}
    preds = {**{k: final[k] for k in ["shim_seated", "pin_inserted", "released", "still"]},
             "hold_1s_final": {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad},
             "no_part_dropped": {"ok": bool(not dropped), "floor_contacts": floor_touch, "min_z": {k: round(v, 4) for k, v in zmin.items()}},
             "physics_integrity": integ}
    success = bool(all(v["ok"] for v in preds.values()))
    conds = [lambda pr: pr["shim_seated"]["ok"], lambda pr: pr["pin_inserted"]["in_bore"], lambda pr: pr["pin_inserted"]["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(predicates_at(r, spec))), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
