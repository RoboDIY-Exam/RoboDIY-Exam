#!/usr/bin/env python3
"""Grade the recorded bearing-housing service episode.

Use the measured part poses, signed contact loads, material damage and joint audit.
All service stages must occur in order. The assembly must be released and still
for the final second. Run with the episode directory to print the verdict.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"seat_mm": 0.3, "axis_mm": 0.5, "tilt_deg": 0.5, "inner_ring_radius_mm": 16.0, "inner_ring_axial_N": 40.0,
       "inner_ring_window_s": 0.1, "cover_seat_mm": 0.4, "cover_axis_mm": 1.0, "cover_tilt_deg": 1.0, "cover_yaw_deg": 5.5,
       "screw_tight_deg": 30.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5, "touch_N": 0.5,
       "in_bore_axis_mm": 1.0, "drop_below_bench_mm": 20.0}
B_W = 0.014
COVER_T = 0.008
STAGES = ["screws loosened", "bearing in the bore", "bearing seated", "cover closed", "screws tight", "done"]


def rot(q):
    w, x, y, z = np.array(q) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _yaw(q):
    w, x, y, z = np.array(q) / np.linalg.norm(q)
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def within_pose(value, limit):
    """Judge a displacement in mm or an angle in degrees to the nearest tenth."""
    return round(abs(value), 1) <= limit


def geometry(row, spec):
    """Bearing lower-face centre height above the shoulder (mm), axis offset from the bore axis (mm), tilt (deg). The
    bearing is symmetric: whichever face is down is the lower one."""
    h = spec["housing"]; b = row["parts"]["bearing"]; c = np.array(b["pos"]); R = rot(b["quat_wxyz"])
    up = 1.0 if R[2, 2] >= 0 else -1.0
    bottom = c - up * (R @ np.array([0, 0, B_W / 2]))
    dz = (bottom[2] - h["shoulder_z"]) * 1000
    lat = math.hypot(c[0] - h["center_xy"][0], c[1] - h["center_xy"][1]) * 1000
    tilt = math.degrees(math.acos(min(1.0, abs(R[2, 2]))))
    return dz, lat, tilt, bottom


def seated(row, spec):
    dz, lat, tilt, _ = geometry(row, spec)
    return {"ok": bool(within_pose(dz, TOL["seat_mm"]) and within_pose(lat, TOL["axis_mm"])
                       and within_pose(tilt, TOL["tilt_deg"])),
            "above_shoulder_mm": round(dz, 3), "axis_offset_mm": round(lat, 3), "tilt_deg": round(tilt, 3)}


def cover_preds(row, spec):
    cv = spec["cover"]; hx, hy = spec["housing"]["center_xy"]; c = row["parts"]["cover"]; p = np.array(c["pos"])
    lat = math.hypot(p[0] - hx, p[1] - hy) * 1000; dz = (p[2] - COVER_T / 2 - cv["seat_z"]) * 1000
    tl = math.degrees(math.acos(max(-1.0, min(1.0, rot(c["quat_wxyz"])[2, 2]))))
    dy = (_yaw(c["quat_wxyz"]) - cv["yaw_deg"] + 180.0) % 360.0 - 180.0; dy = min(abs(dy), abs(abs(dy) - 180.0))
    out = {"cover_closed": {"ok": bool(within_pose(lat, TOL["cover_axis_mm"]) and within_pose(dz, TOL["cover_seat_mm"])
                                       and within_pose(tl, TOL["cover_tilt_deg"]) and within_pose(dy, TOL["cover_yaw_deg"])),
                            "axis_offset_mm": round(lat, 3), "bottom_above_seat_mm": round(dz, 3), "tilt_deg": round(tl, 3), "yaw_off_deg": round(dy, 2)}}
    sd = row.get("screw_deg", [0.0, 0.0])
    out["screws_tight"] = {"ok": bool(row.get("clamp_released_once") and row.get("clamp") and all(abs(a) <= TOL["screw_tight_deg"] for a in sd)),
                           "screw_deg": sd, "screw_max_deg": row.get("screw_max_deg"), "clamp_engaged": row.get("clamp"),
                           "clamp_was_released": row.get("clamp_released_once")}
    return out


def on_part(key):
    return bool({"bearing", "cover"} & set(key.split("|")))


def robot_contacts(row):
    """Touches of the robot or its tool on the bearing or the cover (a pair that is only near each other is listed with 0)."""
    return [k for k, v in row.get("contacts", {}).items() if on_part(k) and v["N"] >= TOL["touch_N"]
            and any(n.startswith(("tool:", "robot:")) for n in k.split("|"))]


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 2:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]
    tf = last["t"]
    start = tf - TOL["hold_s"]
    # Times are written to five decimal places. A row describes the interval
    # ending at its timestamp. Contact that ended at the boundary is outside.
    stamp_resolution = 1e-5
    win = []
    continuous = True
    for r0, r1 in zip(trace, trace[1:]):
        if r1["t"] <= start + stamp_resolution:
            continue
        dt = r1["t"] - r0["t"]
        if dt <= 0 or dt > 1 / 30 + stamp_resolution:
            continuous = False
            if dt <= 0:
                continue
        lin = ang = 0.0
        for k in ("bearing", "cover"):
            p0, p1 = r0["parts"][k], r1["parts"][k]
            lin = max(lin, np.linalg.norm(np.subtract(p1["pos"], p0["pos"])) / dt)
            q0 = np.array(p0["quat_wxyz"]) / np.linalg.norm(p0["quat_wxyz"])
            q1 = np.array(p1["quat_wxyz"]) / np.linalg.norm(p1["quat_wxyz"])
            if q0 @ q1 < 0:
                q1 = -q1
            turn = 4 * math.atan2(np.linalg.norm(q1 - q0), np.linalg.norm(q1 + q0))
            ang = max(ang, turn / dt)
        r1["_lin"], r1["_ang"] = lin, ang
        win.append(r1)

    preds = {"bearing_seated": seated(trace[-1], spec)}
    # Each 30 Hz sample sums the axial net push on the inner race by contact pair.
    values = [r["inner_pair_axial_N"] for r in trace if "inner_pair_axial_N" in r]
    medians = [sorted(values[i-2:i+1])[1] for i in range(2, len(values))]
    peak = max(medians, default=0.)
    preds["no_brinelling"] = {"ok": len(values) == len(trace) and peak <= TOL["inner_ring_axial_N"],
                              "peak_median_N": peak, "peak_row_N": max(values, default=0.)}
    final = trace[-1]
    peaks = final.get("service_peaks", [])
    for i, (name, limit, units) in enumerate((("carrier", 360.0, "deg"), ("oil_quill", 30.0, "N"), ("cover_lip", 3.0, "deg"),
                                               ("bore_sleeve", 6.0, "N"), ("thrust_shim", 75.0, "N"),
                                               ("thread_0", 2.4, "N·m"), ("thread_1", 2.4, "N·m"),
                                               ("drive_cap_0", .30, "N·m"), ("drive_cap_1", .30, "N·m"),
                                               ("slot_floor_0", 22., "N"), ("slot_floor_1", 22., "N"))):
        measured = all(len(row.get("service_peaks", [])) > i and "service_damage" in row for row in trace)
        first = next((row["t"] for row in trace if name in row.get("service_damage", [])), None)
        preds[name + "_intact"] = {"ok": bool(measured and first is None and peaks[i] <= limit),
                                   "peak": peaks[i] if measured else None, "limit": limit, "units": units,
                                   "first_damage_s": first}
    preds.update(cover_preds(trace[-1], spec))
    tch = robot_contacts(last)
    preds["released"] = {"ok": bool(not tch and not last.get("attached")), "tool_contacts": tch, "vacuum_holds": last.get("attached")}
    preds["still"] = {"ok": bool(last.get("_lin", 0.0) < TOL["still_lin_mps"] and last.get("_ang", 0.0) < TOL["still_ang_rps"]),
                      "lin_mps": round(last.get("_lin", 0.0), 5), "ang_rps": round(last.get("_ang", 0.0), 5)}
    span = min(TOL["hold_s"], tf - trace[0]["t"])
    hold_ok = continuous and span >= TOL["hold_s"] - stamp_resolution
    bad = None
    # Point states must also hold at the start. Its contact/speed readings
    # describe the preceding interval and do not belong to the final second.
    boundary = next((r for r in reversed(trace) if abs(r["t"] - start) <= stamp_resolution), None)
    if boundary is not None and (boundary.get("attached") or not seated(boundary, spec)["ok"]
                                 or not all(v["ok"] for v in cover_preds(boundary, spec).values())):
        hold_ok = False
        bad = {"t": boundary["t"], "reason": "assembly or attachment at start of hold"}
    for r in win:
        c = robot_contacts(r); cp = cover_preds(r, spec)
        if c or r.get("attached") or r.get("_lin", 0.0) >= TOL["still_lin_mps"] or r.get("_ang", 0.0) >= TOL["still_ang_rps"] or not seated(r, spec)["ok"] \
                or not all(v["ok"] for v in cp.values()):
            hold_ok = False
            bad = {"t": r["t"], "contacts": c, "lin_mps": round(r.get("_lin", 0.0), 4), "ang_rps": round(r.get("_ang", 0.0), 4)}
            break
    preds["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    ftouch = []
    for pair in ("bearing|floor", "cover|floor"):
        loads = [r.get("contacts", {}).get(pair, {}).get("N", 0.0) for r in trace]
        if any(sorted(loads[i-2:i+1])[1] > TOL["floor_contact_N"] for i in range(2, len(loads))):
            ftouch.append(pair)
    drop_plane = spec["worktop_z"] - TOL["drop_below_bench_mm"] / 1000
    preds["never_dropped"] = {"ok": bool(not ftouch and min(r["parts"]["bearing"]["pos"][2] for r in trace) > drop_plane),
                              "floor_contacts": ftouch}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": {"cover", "bearing"} <= parts.keys() and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    top = spec["housing"]["top_z"]
    conds = [lambda r: bool(r.get("clamp_released_once")),
             lambda r: geometry(r, spec)[3][2] < top and within_pose(geometry(r, spec)[1], TOL["in_bore_axis_mm"]),
             lambda r: seated(r, spec)["ok"], lambda r: cover_preds(r, spec)["cover_closed"]["ok"],
             lambda r: cover_preds(r, spec)["screws_tight"]["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    success = bool(success and t_prev is not None)
    stages.append({"name": "done", "ok": success, "t": tf if success else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
