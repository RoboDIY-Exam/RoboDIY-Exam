#!/usr/bin/env python3
"""Grade the recorded vacuum service, its damage history and the final released state.

The two service branches earn progress independently. Damage prevents full success
but preserves the service stages reached. Run as verify.py <episode_dir>.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# Nominal work-order limits. Small measurement allowances are applied at comparison.
TOL = {"guard_up_mm": 0.8, "guard_off_mm": 2.0, "guard_tilt_deg": 1.5, "engaged_mm": 5.0, "engaged_max_mm": 10.0, "axis_mm": 1.5, "roller_tilt_deg": 2.0,
       "wheel_up_mm": 0.8, "wheel_off_mm": 3.0, "wheel_tilt_deg": 2.0, "bin_up_mm": 30.0, "latch_N": 60.0, "bristle_N": 15.0, "window_s": 0.1,
       "bottom_N": 26., "peel_deg": 3.8, "hook_tilt_deg": 2.5, "wheel_press_N": 10., "socket_axial_N": 12.,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["guard off", "roller out", "hair ring in the bin", "wheel out", "pebble in the bin", "wheel back in", "roller back in", "guard back on", "done"]
NEEDS = {"roller out": "guard off", "hair ring in the bin": "roller out", "pebble in the bin": "wheel out", "wheel back in": "pebble in the bin",
         "roller back in": "hair ring in the bin", "guard back on": "roller back in"}      # the wheel does not lie under the guard: its jobs may come first
PARTS = ("guard", "latch_a", "latch_b", "roller", "hair", "wheel", "pebble", "spindle")
POSITION_MARGIN_MM = 0.15
ANGLE_MARGIN_DEG = 0.05
OUT_M = 0.050                                 # a part this far from its place, up or sideways, is out


def rot(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def local(xy, yaw_deg, p):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg)); dx, dy = p[0] - xy[0], p[1] - xy[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy])


def angle(c):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(c)))))


def seat(row, name, xy, z, up, off, tilt):
    p = row["parts"][name]; q = np.array(p["pos"], float)
    g = {"up_mm": 1000 * (q[2] - z), "off_mm": 1000 * math.hypot(q[0] - xy[0], q[1] - xy[1]), "tilt_deg": angle(rot(p["quat_wxyz"])[2, 2])}
    fits = (abs(g["up_mm"]) <= up + POSITION_MARGIN_MM
            and g["off_mm"] <= off + POSITION_MARGIN_MM
            and g["tilt_deg"] <= tilt + ANGLE_MARGIN_DEG)
    return {"ok": bool(fits), **{k: round(float(v), 3) for k, v in g.items()}}


def guard_on(row, sp):
    v = sp["vacuum"]; g = seat(row, "guard", v["center_xy"], v["guard_seat_z"], TOL["guard_up_mm"], TOL["guard_off_mm"], TOL["guard_tilt_deg"])
    g["latched"] = bool(row["guard_latched"]) and not row.get("guard_half_open", True); g["ok"] = g["ok"] and g["latched"]
    return g


def wheel_in(row, sp):
    g = seat(row, "wheel", sp["wheel"]["center_xy"], sp["vacuum"]["underside_z"], TOL["wheel_up_mm"], TOL["wheel_off_mm"], TOL["wheel_tilt_deg"])
    g["latched"] = bool(row["wheel_latched"]); g["ok"] = g["ok"] and g["latched"]
    return g


def roller_in(row, sp):
    """Project the tip of the square onto the socket axis to measure insertion depth."""
    v = sp["vacuum"]; p = row["parts"]["roller"]; q = np.array(p["pos"], float); x, y = local(v["center_xy"], v["yaw_deg"], q); a = rot(p["quat_wxyz"])[:, 0]
    depth = 8.5 - 1000 * x   # older records have no separate spindle
    if "spindle" in row["parts"]:
        spindle = row["parts"]["spindle"]
        tip = np.asarray(spindle["pos"]) - 0.010 * rot(spindle["quat_wxyz"])[:, 0]
        along, _ = local(v["center_xy"], v["yaw_deg"], tip)
        depth = 1000 * (-0.0765 - along)  # socket mouth in the vacuum frame
    yaw = math.radians(v["yaw_deg"]); g = {"engaged_mm": depth, "axis_off_mm": 1000 * math.hypot(y, q[2] - v["axis_z"]), "tilt_deg": angle(a[0] * math.cos(yaw) + a[1] * math.sin(yaw))}
    fits = (TOL["engaged_mm"] - POSITION_MARGIN_MM <= depth <= TOL["engaged_max_mm"] + 0.5
            and g["axis_off_mm"] <= TOL["axis_mm"] + POSITION_MARGIN_MM
            and g["tilt_deg"] <= TOL["roller_tilt_deg"] + ANGLE_MARGIN_DEG)
    return {"ok": bool(fits), **{k: round(float(w), 3) for k, w in g.items()}}


def in_bin(row, sp, name):
    b = sp["bin"]
    part = row["parts"][name]
    q = np.array(part["pos"], float)
    if name == "pebble":
        q += 0.0035 * rot(part["quat_wxyz"])[:, 2]  # the pose origin is on its underside
    d = local(b["center_xy"], b["yaw_deg"], q)
    up = 1000 * (q[2] - b["floor_z"])
    half_size = np.asarray(b["inner"]) / 2
    inside = np.all(np.abs(d) <= half_size + POSITION_MARGIN_MM / 1000)
    fits = inside and -2.0 <= up <= TOL["bin_up_mm"] + POSITION_MARGIN_MM
    return {"ok": bool(fits), "off_mm": np.round(1000 * d, 1).tolist(), "up_mm": round(float(up), 1)}


def final_state(row, sp):
    return {"guard_on_and_latched": guard_on(row, sp), "roller_in_the_drive": roller_in(row, sp), "wheel_clicked_in": wheel_in(row, sp),
            "hair_ring_in_the_bin": in_bin(row, sp, "hair"), "pebble_in_the_bin": in_bin(row, sp, "pebble")}


def away(row, name, xy, z):
    q = row["parts"][name]["pos"]
    distance = max(math.hypot(q[0] - xy[0], q[1] - xy[1]), q[2] - z)
    return distance >= OUT_M - POSITION_MARGIN_MM / 1000


def robot_on(row):
    """Contact pairs of the robot (or its tool) with a part that carry a force (> 5 mN)."""
    return [k for k, v in row.get("contacts", {}).items()
            if any(n in PARTS for n in k.split("|")) and ("tool:" in k or "robot:" in k) and float(v.get("N", math.inf)) > 0.005]


def latch_push(row, name):
    """The robot's push on a latch button, averaged over the row's 1/30 s (N; F is the worst physics step, up to 10 N and more above it on the hard stop)."""
    return sum(float(v.get("N", math.nan)) for k, v in row.get("contacts", {}).items() if name in k.split("|") and ("tool:" in k or "robot:" in k))


def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; tf = last["t"]; n = max(1, int(round(TOL["window_s"] * 30)))
    preds = final_state(last, sp)
    # the latches: per row the smaller of the push on the button (the mean over the row) and the net force at the
    # wrist, the median over any 0.1 s; the bristles: the median over any 0.1 s (a kick of a single row does not count)
    worst, alone = (0.0, None, None), 0.0
    missing_latch_load = False
    for name in ("latch_a", "latch_b"):
        f = [latch_push(r, name) for r in trace]
        if not all(math.isfinite(value) and math.isfinite(r.get("wrist_N", math.nan)) for value, r in zip(f, trace)):
            missing_latch_load = True
            continue
        g = [min(a, float(r["wrist_N"])) for a, r in zip(f, trace)]
        for i in range(n - 1, len(f)):
            m = float(np.median(g[i - n + 1:i + 1])); alone = max(alone, float(np.median(f[i - n + 1:i + 1])))
            if m > worst[0]: worst = (m, name, trace[i]["t"])
    preds["latches_not_forced"] = {"ok": bool(round(worst[0], 1) <= TOL["latch_N"]), "max_N": round(worst[0], 2), "latch": worst[1], "at_t": worst[2], "contact_alone_max_N": round(alone, 2),
                                   "wrist_N_then": next((r["wrist_N"] for r in trace if r["t"] == worst[2]), None)}
    if missing_latch_load:
        preds["latches_not_forced"] = {"ok": False, "reason": "missing latch pair net push"}
    load = np.array([30.0 * float(r.get("bristle_Ns", math.nan)) for r in trace])
    load = np.median([load[k:len(load) - n + 1 + k] for k in range(n)], axis=0); i = int(np.argmax(load))
    preds["bristles_not_squeezed"] = {"ok": bool(round(float(load[i]), 1) <= TOL["bristle_N"]), "max_N": round(float(load[i]), 2), "at_t": trace[i + n - 1]["t"]}
    if not np.all(np.isfinite(load)):
        preds["bristles_not_squeezed"] = {"ok": False, "reason": "missing bristle load record"}
    for name, flag, fields, limit, digits in (
        ("guard_plungers_intact", "guard_plungers_intact", ("plunger_bottom_N",), TOL["bottom_N"], 1),
        ("guard_lip_intact", "guard_lip_intact", ("guard_peel_deg",), TOL["peel_deg"], 2),
        ("wheel_hooks_intact", "hooks_intact", ("pull_tilt_deg", "press_tilt_deg"), TOL["hook_tilt_deg"], 2),
        ("drive_socket_intact", "socket_intact", ("socket_misaligned_N",), TOL["socket_axial_N"], 1),
    ):
        if any(flag not in r or any(not math.isfinite(r.get(f, math.nan)) for f in fields) for r in trace):
            preds[name] = {"ok": False, "reason": "missing integrity record"}
            continue
        # The scene decides damage at full precision. The secondary check reads
        # values rounded to four decimal places, so allow half a trace unit too.
        recorded_limit = limit + 0.5 * 10 ** -digits + 0.00005
        bad = next((r for r in trace if not r[flag] or max(r[f] for f in fields) > recorded_limit), None)
        preds[name] = {"ok": bad is None, "first_damage_s": bad["t"] if bad else None,
                       **{"max_" + field: max(r[field] for r in trace) for field in fields}}
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-4]; span = win[-1]["t"] - win[0]["t"]
    hold, bad = span >= TOL["hold_s"] - 0.04, None
    for r0, r1 in zip(win[:-1], win[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:                                       # speeds by finite differences of the logged poses
            if k == "spindle" and k not in r0["parts"] and k not in r1["parts"]:
                continue  # legacy records lack the spindle and fail the integrity check
            a, b = r0["parts"][k], r1["parts"][k]
            lin = max(lin, float(np.linalg.norm(np.array(b["pos"]) - np.array(a["pos"]))) / dt)
            qa, qb = np.asarray(a["quat_wxyz"]), np.asarray(b["quat_wxyz"])
            cosine = abs(float(qa @ qb)) / (np.linalg.norm(qa) * np.linalg.norm(qb))
            ang = max(ang, 2 * math.acos(min(1.0, cosine)) / dt)
        tch = robot_on(r1); fs = [k for k, v in final_state(r1, sp).items() if not v["ok"]]
        if tch or fs or r1.get("attached") or lin > TOL["still_lin_mps"] + 0.0005 or ang > TOL["still_ang_rps"] + 0.005:
            hold = False; bad = {"t": r1["t"], "contacts": tch, "not_met": fs, "lin_mps": round(lin, 4), "ang_rps": round(ang, 4)}; break
    preds["released_and_still_1s"] = {"ok": bool(hold), "window_s": round(span, 3), "first_violation": bad}
    floor_pairs = {key for row in trace for key in row.get("contacts", {})
                   if "floor" in key.split("|") and any(part in PARTS for part in key.split("|"))}
    strikes = []
    for key in sorted(floor_pairs):
        samples = [row.get("contacts", {}).get(key, {"N": 0.}).get("N", math.nan) for row in trace]
        medians = np.median(np.lib.stride_tricks.sliding_window_view(samples, n), axis=1)
        if not np.all(np.isfinite(medians)) or round(float(np.max(medians)), 2) > TOL["floor_contact_N"]:
            strikes.append(key)
    preds["nothing_dropped"] = {"ok": not strikes, "floor_contacts": strikes}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": all(k in parts for k in PARTS) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(p["ok"] for p in preds.values()))
    v = sp["vacuum"]; w = sp["wheel"]["center_xy"]
    conds = [lambda r: away(r, "guard", v["center_xy"], v["guard_seat_z"]), lambda r: away(r, "roller", v["center_xy"], v["axis_z"]),
             lambda r: in_bin(r, sp, "hair")["ok"], lambda r: away(r, "wheel", w, v["underside_z"]), lambda r: in_bin(r, sp, "pebble")["ok"],
             lambda r: wheel_in(r, sp)["ok"], lambda r: roller_in(r, sp)["ok"], lambda r: guard_on(r, sp)["ok"]]
    cond, at = dict(zip(STAGES, conds)), {}
    for name in STAGES[:-1]:
        t0 = at[NEEDS[name]] if name in NEEDS else 0.0
        at[name] = next((r["t"] for r in trace if r["t"] >= t0 and cond[name](r)), None) if t0 is not None else None
    stages = [{"name": k, "ok": t is not None, "t": t} for k, t in at.items()] + [{"name": "done", "ok": success, "t": tf if success else None}]
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
