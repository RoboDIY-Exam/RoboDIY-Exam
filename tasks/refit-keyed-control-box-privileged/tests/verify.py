#!/usr/bin/env python3
"""Verifier of refit-keyed-control-box: judges the recorded live episode from its files, with no learned judge and nothing the
agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the lid was taken off (at some time its centre >= 100 mm from its seated position) AND the old
mounting plate is in the scrap tray (its centre inside the tray's inner footprint, below its wall top) AND the new mounting plate is on the 4 standoff pins (every pin within 1.5 mm of a hole centre,
seated within 1 mm of the shoulder height, tilt < 3 deg) AND the terminal plug is in its socket (its lowest corner at
least 8 mm below the socket mouth, its centre within 1 mm of the socket axis, tilt < 3 deg) AND the lid is seated on the
enclosure (height within 2 mm, centre within 3 mm, yaw within 3 deg, mod 180) AND, for the last >= 1 s, all of these
hold, nothing of the robot or its tool touches a part, no vacuum hold, and every part is still (pose finite differences:
|v| < 1 cm/s, |w| < 0.1 rad/s) AND no part ever touched the floor or fell more than 50 mm below the worktop AND physics
integrity (parts dynamic with gravity; the only joints that ever referenced a part are the platform's suction joints,
all disabled at the end).

Stages (in order, each a state of the world): lid off, old plate in the tray, new plate on the pins, plug in the socket, lid closed, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"pin_xy_mm": 1.5, "plate_z_mm": 1.0, "tilt_deg": 3.0, "plug_depth_mm": 8.0, "plug_lateral_mm": 1.0, "lid_z_mm": 2.0,
       "lid_xy_mm": 3.0, "lid_yaw_deg": 3.0, "lid_off_mm": 100.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0,
       "floor_contact_N": 0.5, "drop_below_worktop_m": 0.05}
STAGES = ["lid off", "old plate in the tray", "new plate on the pins", "plug in the socket", "lid closed", "done"]


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_deg(q):
    return math.degrees(math.acos(max(-1., min(1., R(q)[2, 2]))))


def yaw_deg(q):
    m = R(q)
    return math.degrees(math.atan2(m[1, 0], m[0, 0]))


def plate_on_pins(row, spec):
    d = spec["derived"]; pl = row["parts"]["base_plate"]; p = np.array(pl["pos"]); Rm = R(pl["quat_wxyz"])
    holes = [p + Rm @ np.array([hx, hy, 0.0]) for hx, hy in spec["plate"]["hole_local_xy"]]
    errs = [min(math.hypot(h[0] - px, h[1] - py) for h in holes) * 1000 for px, py in d["pin_world_xy"]]
    dz = (p[2] - d["plate_seated_center"][2]) * 1000; tl = tilt_deg(pl["quat_wxyz"])
    return {"ok": bool(max(errs) < TOL["pin_xy_mm"] and abs(dz) <= TOL["plate_z_mm"] and tl < TOL["tilt_deg"]),
            "pin_xy_err_mm": [round(e, 3) for e in errs], "seat_dz_mm": round(dz, 3), "tilt_deg": round(tl, 3)}


def plug_inserted(row, spec):
    d = spec["derived"]; cn = row["parts"]["terminal_plug"]; c = np.array(cn["pos"]); Rc = R(cn["quat_wxyz"])
    sx, sy, sz = spec["connector"]["size"]
    bottom = min((c + Rc @ np.array([a * sx / 2, b * sy / 2, -sz / 2]))[2] for a in (-1, 1) for b in (-1, 1))
    depth = (d["socket_mouth_z"] - bottom) * 1000
    lat = math.hypot(c[0] - d["socket_world_xy"][0], c[1] - d["socket_world_xy"][1]) * 1000; tl = tilt_deg(cn["quat_wxyz"])
    return {"ok": bool(depth >= TOL["plug_depth_mm"] and lat < TOL["plug_lateral_mm"] and tl < TOL["tilt_deg"]),
            "depth_mm": round(depth, 3), "lateral_mm": round(lat, 3), "tilt_deg": round(tl, 3)}


def lid_seated(row, spec):
    ld = row["parts"]["lid"]; l = np.array(ld["pos"]); so = spec["derived"]["lid_seated_origin"]
    yw = yaw_deg(ld["quat_wxyz"]); yerr = min(abs(yw), abs(abs(yw) - 180.0))
    dz = (l[2] - so[2]) * 1000; dxy = math.hypot(l[0] - so[0], l[1] - so[1]) * 1000
    return {"ok": bool(abs(dz) <= TOL["lid_z_mm"] and dxy < TOL["lid_xy_mm"] and yerr < TOL["lid_yaw_deg"]),
            "dz_mm": round(dz, 3), "xy_mm": round(dxy, 3), "yaw_err_deg": round(yerr, 3)}


def lid_off(row, spec):
    l = row["parts"]["lid"]["pos"]; so = spec["derived"]["lid_seated_origin"]
    return math.hypot(l[0] - so[0], l[1] - so[1]) * 1000 >= TOL["lid_off_mm"]


def old_plate_in_tray(row, spec):
    tr = spec["scrap_tray"]; op = np.array(row["parts"]["old_plate"]["pos"]); T_ = np.array(tr["center_xy"])
    inside = abs(op[0] - T_[0]) <= tr["inner"][0] / 2 and abs(op[1] - T_[1]) <= tr["inner"][1] / 2 and op[2] < tr["floor_z"] + tr["wall_h"]
    return {"ok": bool(inside), "offset_from_tray_centre_mm": [round((op[0] - T_[0]) * 1000, 1), round((op[1] - T_[1]) * 1000, 1)],
            "height_above_tray_floor_mm": round((op[2] - tr["floor_z"]) * 1000, 2)}


def touching(row, parts):
    return [k for k in row.get("contacts", {}) if any(p in k for p in parts) and ("tool:" in k or "robot:" in k)]


def goals_at(row, spec):
    g = {}
    if "old_plate" in spec:
        g["old_plate_in_tray"] = old_plate_in_tray(row, spec)
    g["plate_on_pins"] = plate_on_pins(row, spec)
    g["plug_inserted"] = plug_inserted(row, spec)
    g["lid_seated"] = lid_seated(row, spec)
    return g


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    parts = [k for k in ("base_plate", "terminal_plug", "lid", "old_plate") if k in trace[0]["parts"]]
    for r0, r1 in zip(trace[:-1], trace[1:]):              # velocities by finite differences of the logged poses
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in parts:
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    last = trace[-1]
    preds = {}
    if "old_plate" in spec:
        off = next((r["t"] for r in trace if lid_off(r, spec)), None)
        preds["lid_was_off"] = {"ok": off is not None, "first_off_t": off}
    preds.update(goals_at(last, spec))
    tch = touching(last, parts)
    preds["released"] = {"ok": bool(not tch and not last.get("vacuum") and not last.get("attached")), "tool_contacts": tch}
    preds["still"] = {"ok": bool(last.get("_lin", 0.0) < TOL["still_lin_mps"] and last.get("_ang", 0.0) < TOL["still_ang_rps"]),
                      "lin_mps": round(last.get("_lin", 0.0), 5), "ang_rps": round(last.get("_ang", 0.0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        g = goals_at(r, spec); c = touching(r, parts)
        if c or r.get("vacuum") or r.get("attached") or r.get("_lin", 0.0) >= TOL["still_lin_mps"] or r.get("_ang", 0.0) >= TOL["still_ang_rps"] \
                or not all(v["ok"] for v in g.values()):
            hold_ok = False
            bad = {"t": r["t"], "contacts": c, "lin_mps": round(r.get("_lin", 0.0), 4), "ang_rps": round(r.get("_ang", 0.0), 4),
                   **{k: v["ok"] for k, v in g.items()}}
            break
    preds["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    ftouch = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                     if "floor" in k and any(p in k for p in parts) and v["F"] > TOL["floor_contact_N"]})
    zmin = {k: min(r["parts"][k]["pos"][2] for r in trace) for k in parts}
    preds["no_part_dropped"] = {"ok": bool(not ftouch and all(z > spec["worktop_z"] - TOL["drop_below_worktop_m"] for z in zmin.values())),
                                "floor_contacts": ftouch, "min_z": {k: round(v, 4) for k, v in zmin.items()}}
    aparts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(aparts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in aparts.values())
                                  and all(j.get("declared") and j.get("kind") == "suction" and not j.get("enabled") for j in joints),
                                  "parts": aparts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    conds = []
    if "old_plate" in spec:
        conds += [lambda r: lid_off(r, spec), lambda r: old_plate_in_tray(r, spec)["ok"]]
    conds += [lambda r: plate_on_pins(r, spec)["ok"], lambda r: plug_inserted(r, spec)["ok"], lambda r: lid_seated(r, spec)["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": bool(success), "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
