#!/usr/bin/env python3
"""Grade the recorded extraction, irreversible material damage and final release."""
import json
import math
import sys
from pathlib import Path

import numpy as np

# Fixed tolerances match instruction.md. The two material ratings come from the recorded assembly.
TOL = {"out_mm": 1.0, "tilt_deg": 15.0, "tray_rest_mm": 3.0, "hub_lift_mm": 3.0, "hub_tilt_deg": 5.0, "still_lin_mps": 0.01,
       "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5, "touch_N": 0.5}
HUB_H = 0.056
STAGES = ["bushing out of the hub", "bushing in the tray", "done"]
PARTS = ("bushing", "hub")
# Allow for small pose-estimation and settling errors at a published boundary.
POSE_ALLOWANCE_MM = 0.25
ANGLE_ALLOWANCE_DEG = 0.25
LOAD_ALLOWANCE_N = 0.05  # also used by the physical damage witnesses
SPEED_ALLOWANCE = 1.01  # finite differences of sampled poses
# Start and end of a hold are only visible on the 30 Hz pose record.
HOLD_ALLOWANCE_S = 0.5 / 30 + 0.00001


def hub_axis(q):
    """A part's own z axis (the hub's, the bushing's) in the world."""
    w, x, y, z = np.asarray(q) / np.linalg.norm(q)
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


def out_of_bore(row, spec):
    """The bushing's underside above the hub's top face (by TOL out_mm), along the hub's axis."""
    h = row["parts"]["hub"]; d = np.array(row["parts"]["bushing"]["pos"], float) - np.array(h["pos"], float)
    return float(d @ hub_axis(h["quat_wxyz"])) >= HUB_H + (TOL["out_mm"] - POSE_ALLOWANCE_MM) / 1000


def hub_lift_mm(row, spec):
    return (float(row["parts"]["hub"]["pos"][2]) - spec["worktop_z"]) * 1000.0


def in_tray(row, spec):
    b = row["parts"]["bushing"]; t = spec["tray"]; T = np.array(t["center_xy"])
    ax = hub_axis(b["quat_wxyz"]); e0 = np.array(b["pos"], float); e1 = e0 + spec["bushing"]["length"] * ax   # the tube's two ends
    p = (e0 + e1) / 2; tl = math.degrees(math.acos(min(1.0, abs(float(ax[2])))))                              # a plain tube: either way up
    c, s = math.cos(math.radians(t["yaw_deg"])), math.sin(math.radians(t["yaw_deg"]))
    dx, dy = p[0] - T[0], p[1] - T[1]
    lx, ly = c * dx + s * dy, -s * dx + c * dy                    # in the tray's frame
    ix, iy = t["size"][0] / 2 - 0.004, t["size"][1] / 2 - 0.004    # inside the walls
    inside = abs(lx) <= ix + POSE_ALLOWANCE_MM / 1000 and abs(ly) <= iy + POSE_ALLOWANCE_MM / 1000
    dz = (min(e0[2], e1[2]) - t["floor_z"]) * 1000
    on_floor = abs(dz) <= TOL["tray_rest_mm"] + POSE_ALLOWANCE_MM
    return {"ok": bool(inside and tl <= TOL["tilt_deg"] + ANGLE_ALLOWANCE_DEG and on_floor),
            "offset_from_tray_centre_mm": [round(lx * 1000, 1), round(ly * 1000, 1)],
            "underside_above_tray_floor_mm": round(dz, 2), "tilt_deg": round(tl, 2)}


def robot_on(row, spec):
    limits = {"hub": TOL["touch_N"], "bushing": min(TOL["touch_N"], 9.81 * spec["bushing"]["mass"])}
    return [part for part, limit in limits.items() if row["_touch"][part] >= limit]


def contact_windows(trace):
    """Three 30 Hz vector-force samples cover 0.1 s. Absent contacts are zero."""
    from collections import deque
    windows = {k: deque(maxlen=3) for k in ("hub", "bushing", "hub|floor", "bushing|floor")}
    floor = set()
    for row in trace:
        row["_touch"] = {}
        for key, window in windows.items():
            if "|" in key:
                pair = "|".join(sorted(key.split("|")))
                value = row["contacts"].get(pair, {}).get("N", 0.)
            else:
                value = row["robot_part_N"][key]
            window.append(value)
            median = sorted(window)[1] if len(window) == 3 else 0.
            if "|" not in key:
                row["_touch"][key] = median
            elif median > TOL["floor_contact_N"]:
                floor.add(pair)
    return sorted(floor)


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    measured = all({"hub", "bushing", "tray", "lip", "cover", "hem", "sight"} <= r.get("load_median_N", {}).keys()
                   and {"hub", "bushing"} <= r.get("robot_part_N", {}).keys() and "damage" in r for r in trace)
    if len(trace) < 40 or not measured or "jacket_limit_N" not in spec["hub"] or "liner_limit_N" not in spec["bushing"]:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace), "damage_telemetry_present": measured}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            # A stationary orientation can be stored with either sign and slightly off unit length.
            cosine = abs(float(q0 @ q1)) / (np.linalg.norm(q0) * np.linalg.norm(q1))
            ang = max(ang, 2 * math.acos(min(1.0, cosine)) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    floor = contact_windows(trace)
    final = {}
    for k, limit in (("hub", spec["hub"]["jacket_limit_N"]), ("bushing", spec["bushing"]["liner_limit_N"]), ("tray", 12.), ("cover", 18.), ("lip", 10.), ("hem", 16.), ("sight", 36.)):
        peak = max(r["load_median_N"][k] for r in trace)
        final[k + "_undamaged"] = {"ok": peak <= limit + LOAD_ALLOWANCE_N and k not in trace[-1]["damage"],
                                    "peak_median_N": round(peak, 3), "limit_N": limit,
                                    "first_damage_s": trace[-1]["damage"].get(k)}
        if k in ("hub", "bushing"):
            final[k + "_undamaged"]["first_warning_s"] = trace[-1].get("strain_films", {}).get(k)
    final["press_fit_released"] = {"ok": any(r["bushing_freed"] for r in trace)}
    t_o = next((r["t"] for r in trace if out_of_bore(r, spec)), None)
    final["out_of_hub"] = {"ok": t_o is not None, "t": t_o}
    final["in_tray"] = in_tray(trace[-1], spec)
    lifts = [hub_lift_mm(r, spec) for r in trace]; i_max = int(np.argmax(lifts))
    ht = math.degrees(math.acos(float(np.clip(hub_axis(trace[-1]["parts"]["hub"]["quat_wxyz"])[2], -1., 1.))))
    lift_limit = TOL["hub_lift_mm"] + POSE_ALLOWANCE_MM
    final["hub_on_bench"] = {"ok": bool(lifts[i_max] <= lift_limit and ht <= TOL["hub_tilt_deg"] + ANGLE_ALLOWANCE_DEG and abs(lifts[-1]) <= lift_limit),
                             "max_lift_mm": round(lifts[i_max], 2), "t_max_lift": trace[i_max]["t"], "final_tilt_deg": round(ht, 2)}
    tch = robot_on(trace[-1], spec)
    final["released"] = {"ok": bool(not tch), "tool_contacts": tch}
    def still(row):
        return row["_lin"] <= TOL["still_lin_mps"] * SPEED_ALLOWANCE and row["_ang"] <= TOL["still_ang_rps"] * SPEED_ALLOWANCE

    final["still"] = {"ok": still(trace[-1]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]
    span = 0.0
    hold_ok = False
    bad = None
    next_time = tf
    for r in reversed(trace):
        # A missing pose leaves the motion between its neighbours unknown.
        if next_time - r["t"] > 1.5 / 30:
            bad = {"t": r["t"], "missing_pose_before_s": next_time}
            break
        next_time = r["t"]
        contacts = robot_on(r, spec)
        placed = in_tray(r, spec)["ok"]
        if contacts or not placed:
            bad = {"t": r["t"], "in_tray": placed, "contacts": contacts}
            break
        span = tf - r["t"]
        if span >= TOL["hold_s"] - HOLD_ALLOWANCE_S:
            hold_ok = True
            break
        # This speed describes the preceding interval, which extends the hold
        # only if both endpoints have a valid pose and the parts stayed still.
        if "_lin" not in r or not still(r):
            bad = {"t": r["t"], "lin_mps": r.get("_lin"), "ang_rps": r.get("_ang")}
            break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": {"hub", "bushing"} <= parts.keys() and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: out_of_bore(r, spec), lambda r: in_tray(r, spec)["ok"]]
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
