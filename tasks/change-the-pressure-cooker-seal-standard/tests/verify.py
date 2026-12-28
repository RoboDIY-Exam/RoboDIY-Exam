#!/usr/bin/env python3
"""Grade the recorded lid repair. The last stage also requires ordered service progress."""
from bisect import bisect_right
import json
import math
import sys
from pathlib import Path

import numpy as np

# Nominal service tolerances. Allow a small pose-reading margin at the boundary.
TOL = {"ring_axis_mm": 0.8, "ring_notch_deg": 3.0, "ring_flat_mm": 0.5, "plate_off_mm": 1.0, "plate_up_mm": 0.5, "plate_tilt_deg": 1.0, "plate_yaw_deg": 10.0, "nut_seat_deg": 30.0,
       "cap_off_mm": 2.0, "cap_up_mm": 0.4, "worn_ring_pull_N": 45.0, "new_ring_press_N": 200.0, "vent_N": 60.0, "force_median_s": 0.1,
       "local_ring_N": 25.0, "ring_skew_mm": 1.5, "valve_side_N": 4.0, "plate_collar_N": 17.0, "cap_skirt_N": 14.0, "vent_flap_N": 8.0, "vent_lip_N": 12.0, "washer_travel_deg": 12.0, "washer_contact_deg": 1.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
MM_MARGIN = 0.02
DEG_MARGIN = 0.02
STAGES = ["sieve cap off", "pea in the drip tray", "clamp plate off", "worn ring in the bin", "new ring laid in", "new ring pressed flat", "clamp plate on, nut at its seat", "sieve cap clicked on", "done"]
# the lid's frame (scene.py): the groove's depth, the ring's thickness and outer radius, the vent, the stud
G_D, R_T, R_RO, VENT_X, BOSS_H, STUD_X = 0.006, 0.004, 0.075, 0.030, 0.0095, -0.042
PARTS = ("vent_flap", "sieve_cap", "clamp_plate", "worn_ring", "new_ring", "pea")
INSTALLED = ("sieve_cap", "clamp_plate", "new_ring")     # must be still; the scrap only has to stay where it is


def yaw_deg(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def axis(q):
    w, x, y, z = q
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


def lid_pose(row, spec, part, x, z):
    """A part against the lid point (x, 0, z): horizontal offset (mm), height (mm), tilt (deg), yaw (deg)."""
    L = spec["lid"]; a = math.radians(L["yaw_deg"]); s = row["parts"][part]; p, q = s["pos"], s["quat_wxyz"]
    off = math.hypot(p[0] - L["center_xy"][0] - x * math.cos(a), p[1] - L["center_xy"][1] - x * math.sin(a))
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, axis(q)[2]))))
    return 1000 * off, 1000 * (p[2] - L["face_z"] - z), tilt, (yaw_deg(q) - L["yaw_deg"] + 180.0) % 360.0 - 180.0


def ring_edges(row, spec):
    """The lowest and the highest point of the new ring's underside above the groove's floor (mm)."""
    s = row["parts"]["new_ring"]; n = axis(s["quat_wxyz"]); n = n if n[2] > 0 else -n
    c = s["pos"][2] - R_T / 2 * n[2] - spec["lid"]["groove_floor_z"]; r = R_RO * math.hypot(n[0], n[1])
    return 1000 * (c - r), 1000 * (c + r)


def state_preds(row, spec):
    out = {}
    margin_m = MM_MARGIN / 1000
    b = spec["bin"]
    p = np.array(row["parts"]["worn_ring"]["pos"])
    d = p[:2] - np.array(b["center_xy"])
    out["worn_ring_in_bin"] = {
        "ok": bool(abs(d[0]) <= b["inner"][0] / 2 + margin_m
                   and abs(d[1]) <= b["inner"][1] / 2 + margin_m
                   and b["floor_z"] - 0.002 <= p[2] <= b["floor_z"] + b["wall_h"] + margin_m),
        "offset_from_bin_centre_mm": (1000 * d).round(1).tolist(),
        "height_above_bin_floor_mm": round(1000 * (p[2] - b["floor_z"]), 1),
    }
    t = spec["drip_tray"]
    p = np.array(row["parts"]["pea"]["pos"])
    d = math.hypot(p[0] - t["center_xy"][0], p[1] - t["center_xy"][1])
    out["vent_clear"] = {
        "ok": bool(d <= t["r"] + margin_m and p[2] <= t["floor_z"] + t["wall_h"] + margin_m),
        "pea_from_tray_centre_mm": round(1000 * d, 1),
        "pea_above_tray_floor_mm": round(1000 * (p[2] - t["floor_z"]), 1),
    }

    off, _, _, dy = lid_pose(row, spec, "new_ring", 0.0, 0.0)
    lo, hi = ring_edges(row, spec)
    flat_mm = TOL["ring_flat_mm"] + MM_MARGIN
    out["new_ring_in_groove"] = {
        "ok": bool(off <= TOL["ring_axis_mm"] + MM_MARGIN
                   and abs(dy) <= TOL["ring_notch_deg"] + DEG_MARGIN
                   and lo >= -flat_mm and hi <= 3.0 + MM_MARGIN),
        "axis_offset_mm": round(off, 3), "notch_off_pin_deg": round(dy, 2),
    }
    out["new_ring_flat"] = {
        "ok": bool(out["new_ring_in_groove"]["ok"] and row.get("ring_home") and hi <= flat_mm),
        "snapped_home": row.get("ring_home"), "lowest_mm": round(lo, 3), "highest_mm": round(hi, 3),
    }

    off, up, tilt, dy = lid_pose(row, spec, "clamp_plate", STUD_X, 0.0)
    out["plate_on"] = {
        "ok": bool(off <= TOL["plate_off_mm"] + MM_MARGIN and abs(up) <= TOL["plate_up_mm"] + MM_MARGIN
                   and tilt <= TOL["plate_tilt_deg"] + DEG_MARGIN and abs(dy) <= TOL["plate_yaw_deg"] + DEG_MARGIN),
        "offset_mm": round(off, 3), "above_lid_mm": round(up, 3),
        "tilt_deg": round(tilt, 3), "yaw_off_deg": round(dy, 2),
    }
    released = row.get("nut_was_off", row.get("nut_max_deg", 0.0) >= spec["nut"].get("loose_deg", 360.0))
    out["nut_seated"] = {
        "ok": bool(row.get("plate_held") and released
                   and row.get("washer_peak_deg", 0) >= TOL["washer_contact_deg"] - DEG_MARGIN
                   and abs(row["nut_deg"]) <= TOL["nut_seat_deg"] + DEG_MARGIN),
        "nut_deg": row.get("nut_deg"), "nut_max_deg": row.get("nut_max_deg"), "on_the_thread": row.get("plate_held"),
    }
    off, up, _, _ = lid_pose(row, spec, "sieve_cap", VENT_X, BOSS_H)
    out["cap_clicked_on"] = {
        "ok": bool(row.get("cap_clicked") and row.get("cap_was_off")
                   and off <= TOL["cap_off_mm"] + MM_MARGIN and abs(up) <= TOL["cap_up_mm"] + MM_MARGIN),
        "offset_mm": round(off, 3), "above_seat_mm": round(up, 3),
        "clicked": row.get("cap_clicked"), "was_off": row.get("cap_was_off"),
    }
    return out


def peak_force(trace, part, wrist):
    """Largest rolling median of the recorded net pushes, including each jaw separately."""
    field = part + "_net_N"
    if any(field not in r for r in trace):
        return {"peak_N_0p1s_median": None, "reason": "individual jaw loads missing from record"}
    fs = [r[field] for r in trace]
    cs = [min(f, r["wrist_N"]) for f, r in zip(fs, trace)] if wrist else fs
    med = lambda x: [sorted(x[i:i + 3])[1] for i in range(len(x) - 2)]   # noqa: E731
    m = med(cs); i = int(np.argmax(m)); at = trace[i:i + 3]
    return {"peak_N_0p1s_median": m[i], "at_t": trace[i + 1]["t"], "contact_N_there": sorted(fs[i:i + 3])[1], "wrist_N_there": sorted(r["wrist_N"] for r in at)[1],
            "contact_only_peak_N_0p1s_median": round(max(med(fs)), 2), "single_row_max_N": round(max(fs), 2), "counts": "min(contact, wrist)" if wrist else "contact"}


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 3:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in INSTALLED:
            a, b = r0["parts"][k], r1["parts"][k]
            lin = max(lin, float(np.linalg.norm(np.array(b["pos"]) - np.array(a["pos"]))) / dt)
            qa, qb = np.asarray(a["quat_wxyz"]), np.asarray(b["quat_wxyz"])
            # The pose service returns single-precision quaternions. Their
            # lengths can differ from one even when the part is at rest.
            dot = abs(float(qa @ qb)) / (np.linalg.norm(qa) * np.linalg.norm(qb))
            ang = max(ang, 2 * math.acos(min(1.0, dot)) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    robot = lambda k: "tool:" in k or "robot:" in k   # noqa: E731
    touching = lambda r: [k for k, v in r.get("contacts", {}).items() if v["F"] > 0.0 and robot(k) and any(p in k.split("|") for p in PARTS + ("nut",))]   # noqa: E731 (a pair that is only near is listed with 0 N)
    still = lambda r: r.get("_lin", 0) < TOL["still_lin_mps"] and r.get("_ang", 0) < TOL["still_ang_rps"]   # noqa: E731
    def released(row):
        return not touching(row) and not row["vacuum"] and not row["attached"]

    last = trace[-1]; final = state_preds(last, spec)
    final["released"] = {"ok": released(last), "tool_contacts": touching(last)}
    final["still"] = {"ok": bool(still(last)), "lin_mps": round(last.get("_lin", 0), 5), "ang_rps": round(last.get("_ang", 0), 5)}
    # Include the state at the start of the hold, even between record times.
    tf = last["t"]
    time_precision = 1e-5
    boundary = tf - TOL["hold_s"] + time_precision
    start = bisect_right([r["t"] for r in trace], boundary) - 1
    win = trace[max(0, start):]
    span = win[-1]["t"] - win[0]["t"]; bad = None
    for r in win:
        failed = [k for k, v in state_preds(r, spec).items() if not v["ok"]]
        # Poses and attachment describe this instant. Contact and speed cover
        # the interval ENDING here, which can precede the whole final hold.
        inside = r["t"] > boundary
        if r["vacuum"] or r["attached"] or (inside and touching(r)):
            failed.append("released")
        if inside and not still(r):
            failed.append("still")
        if failed:
            bad = {"t": r["t"], "failed": failed, "contacts": touching(r)}; break
    final["hold_1s_final"] = {"ok": bool(span >= TOL["hold_s"] - time_precision and bad is None), "window_s": round(span, 3), "first_violation": bad}
    for name, part, lim, wrist in (("worn_ring_not_torn", "worn_ring", "worn_ring_pull_N", False), ("new_ring_not_crushed", "new_ring", "new_ring_press_N", True),
                                   ("vent_not_hit", "vent", "vent_N", True)):
        f = peak_force(trace, part, wrist)
        final[name] = {"ok": bool(f["peak_N_0p1s_median"] is not None and f["peak_N_0p1s_median"] <= TOL[lim]), **f}
    skew = last.get("ring_skew_mm")
    local = last.get("ring_peak_N")
    side = last.get("valve_peak_N")
    final["new_ring_intact"] = {"ok": skew is not None and local is not None and skew <= TOL["ring_skew_mm"] and local <= TOL["local_ring_N"],
                                "max_opposite_depth_mm": skew, "peak_local_N_0p1s_median": local}
    final["safety_valve_intact"] = {"ok": side is not None and side <= TOL["valve_side_N"], "peak_side_N_0p1s_median": side}
    for pred, field, limit in (("plate_collar_intact", "collar_peak_N", "plate_collar_N"),
                               ("cap_skirt_intact", "skirt_peak_N", "cap_skirt_N"),
                               ("vent_flap_intact", "flap_peak_N", "vent_flap_N"),
                               ("vent_lip_intact", "lip_peak_N", "vent_lip_N"),
                               ("nut_washer_intact", "washer_peak_deg", "washer_travel_deg")):
        peak = last.get(field)
        final[pred] = {"ok": peak is not None and peak <= TOL[limit], field: peak}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if "floor" in k.split("|") and any(p in k.split("|") for p in PARTS + ("nut",)) and v["N"] > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    pa = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(pa) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in pa.values())
                                  and all(j.get("declared") for j in joints), "parts": pa, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    sp = lambda r, k: state_preds(r, spec)[k]["ok"]   # noqa: E731
    conds = [lambda r: bool(r.get("cap_was_off")) and lid_pose(r, spec, "sieve_cap", VENT_X, BOSS_H)[0] >= 25.0 - MM_MARGIN, lambda r: sp(r, "vent_clear"),
             lambda r: not r.get("plate_held") and lid_pose(r, spec, "clamp_plate", STUD_X, 0.0)[0] >= 60.0 - MM_MARGIN, lambda r: sp(r, "worn_ring_in_bin"), lambda r: sp(r, "new_ring_in_groove"),
             lambda r: sp(r, "new_ring_flat"), lambda r: sp(r, "plate_on") and sp(r, "nut_seated"), lambda r: sp(r, "cap_clicked_on")]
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
