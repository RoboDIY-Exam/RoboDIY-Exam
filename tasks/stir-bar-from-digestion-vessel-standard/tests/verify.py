#!/usr/bin/env python3
"""Verifier of stir-bar-from-digestion-vessel: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the stir bar is in the rinse beaker (its centre 3 mm or more inside the beaker's inner wall, above its floor,
below its rim) AND the lid is closed (on its seat within 0.4 mm, axis within 1 mm, tilt < 1 deg, its slots over the
screws: yaw within 4 deg, mod 180) AND both screws are tightened back to within 30 deg of their seat after having been
loosened (the declared lid clamp was released and re-engaged) AND the robot and its tool never pressed on the vessel
with more than 25 N (median over any 0.1 s window of the 30 Hz contact log; a PTFE-lined bore) AND, for the last >= 1 s,
all of the above holds, nothing of the robot or its tool touches the bar or the lid, no vacuum hold, and both are still
(pose finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s) AND neither ever touched the floor AND physics integrity
(parts dynamic with gravity; every joint on a part is declared).

Stages (in order, each a state of the world): screws loosened (the clamp released), stir bar out of the vessel (its
centre above the vessel top), stir bar in the beaker, lid closed, screws tight, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"cover_seat_mm": 0.4, "cover_axis_mm": 1.0, "cover_tilt_deg": 1.0, "cover_yaw_deg": 4.0, "screw_tight_deg": 30.0, "bar_margin_mm": 3.0,
       "liner_force_N": 25.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["screws loosened", "stir bar out of the vessel", "stir bar in the beaker", "lid closed", "screws tight", "done"]
COVER_T = 0.008


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def bar_pred(row, spec):
    b = spec["beaker"]; p = row["parts"]["bar"]["pos"]
    rad = math.hypot(p[0] - b["center_xy"][0], p[1] - b["center_xy"][1])
    ok = rad <= b["inner_r"] - TOL["bar_margin_mm"] / 1000 and b["floor_z"] <= p[2] <= b["floor_z"] + b["height"]
    return {"ok": bool(ok), "radial_mm": round(1000 * rad, 2), "height_above_beaker_floor_mm": round(1000 * (p[2] - b["floor_z"]), 2)}


def cover_preds(row, spec):
    cv = spec["cover"]; hx, hy = spec["housing"]["center_xy"]; c = row["parts"]["cover"]; p = np.array(c["pos"])
    lat = math.hypot(p[0] - hx, p[1] - hy) * 1000; dz = (p[2] - COVER_T / 2 - cv["seat_z"]) * 1000
    tl = math.degrees(math.acos(max(-1.0, min(1.0, R(c["quat_wxyz"])[2, 2]))))
    dy = (_yaw(c["quat_wxyz"]) - cv["yaw_deg"] + 180.0) % 360.0 - 180.0; dy = min(abs(dy), abs(abs(dy) - 180.0))
    out = {"cover_closed": {"ok": bool(lat <= TOL["cover_axis_mm"] and abs(dz) <= TOL["cover_seat_mm"] and tl < TOL["cover_tilt_deg"] and dy <= TOL["cover_yaw_deg"]),
                            "axis_offset_mm": round(lat, 3), "bottom_above_seat_mm": round(dz, 3), "tilt_deg": round(tl, 3), "yaw_off_deg": round(dy, 2)}}
    sd = row.get("screw_deg", [0.0, 0.0])
    out["screws_tight"] = {"ok": bool(row.get("clamp_released_once") and row.get("clamp") and all(a <= TOL["screw_tight_deg"] for a in sd)),
                           "screw_deg": sd, "screw_max_deg": row.get("screw_max_deg"), "clamp_engaged": row.get("clamp"), "clamp_was_released": row.get("clamp_released_once")}
    return out


def state_preds(row, spec):
    return {"stir_bar_in_beaker": bar_pred(row, spec), **cover_preds(row, spec)}


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in ("bar", "cover"):
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    final = state_preds(trace[-1], spec)
    fs = [max([v["F"] for k, v in r.get("contacts", {}).items() if ("tool:" in k or "robot:" in k) and "vessel" in k] or [0.0]) for r in trace]
    fmax = max([sorted(fs[i:i + 3])[1] for i in range(len(fs) - 2)] or [0.0])
    imax = int(np.argmax([sorted(fs[i:i + 3])[1] for i in range(len(fs) - 2)] or [0])) + 1
    final["liner_intact"] = {"ok": bool(fmax <= TOL["liner_force_N"]), "peak_force_N_0p1s_median": round(fmax, 2), "raw_max_N": round(max(fs or [0.0]), 2),
                             "at_t": trace[imax]["t"] if len(trace) > imax else None}
    def rel(r):
        return [k for k in r.get("contacts", {}) if ("bar" in k or "cover" in k) and ("tool:" in k or "robot:" in k)]
    tch = rel(trace[-1])
    final["released"] = {"ok": bool(not tch and not trace[-1].get("vacuum") and not trace[-1].get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        sp_ = state_preds(r, spec)
        if rel(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not all(v["ok"] for v in sp_.values()):
            hold_ok = False; bad = {"t": r["t"], "failed": [k for k, v in sp_.items() if not v["ok"]], "contacts": rel(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if ("bar" in k or "cover" in k) and "floor" in k and v["F"] > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor and min(r["parts"]["bar"]["pos"][2] for r in trace) > spec["worktop_z"] - 0.02), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("clamp_released_once")), lambda r: r["parts"]["bar"]["pos"][2] > spec["vessel"]["top_z"],
             lambda r: bar_pred(r, spec)["ok"], lambda r: cover_preds(r, spec)["cover_closed"]["ok"],
             lambda r: cover_preds(r, spec)["screws_tight"]["ok"]]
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
