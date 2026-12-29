#!/usr/bin/env python3
"""Grade the recorded UV-Vis measurement and the independent quartz and switch inspections."""
import json
import math
import sys
from pathlib import Path

import numpy as np

# Nominal operator limits. Allow for measurement and timestamp precision at a boundary.
TOL = {"axis_mm": 2.0, "floor_mm": 1.0, "tilt_deg": 3.0, "beam_deg": 10.0, "fall_mps": 0.05, "blank_load_N": 20.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.25}   # a touch: a little less than the cuvette's weight (0.29 N)
STAGES = ["lid open", "blank in the rack", "sample seated", "stopper home", "filter set", "lid latched", "measurement started", "done"]
POSITION_SLOP_MM = .1
ANGLE_SLOP_DEG = .1
INSPECTION_FACTOR = 1.005
FRAME_S = 1 / 30
TIME_SLOP_S = .00002


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def beam_error_deg(spec, q):
    """How far the cuvette's clear-face axis (its local x) is turned from the beam (the spectrometer's x), mod 180."""
    w, x, y, z = q
    yaw = math.degrees(math.atan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z)))
    d = (yaw - spec["spectrometer"]["yaw_deg"]) % 180.0
    return min(d, 180.0 - d)


def in_holder(row, spec):
    c = row["parts"]["cuvette"]; p = np.array(c["pos"], float); hd = spec["holder"]
    off = float(np.hypot(p[0] - hd["center_xy"][0], p[1] - hd["center_xy"][1])) * 1000
    dz = (p[2] - hd["floor_z"]) * 1000; tl = tilt_deg(c["quat_wxyz"])
    return {"ok": bool(off <= TOL["axis_mm"] + POSITION_SLOP_MM and abs(dz) <= TOL["floor_mm"] + POSITION_SLOP_MM
                       and tl <= TOL["tilt_deg"] + ANGLE_SLOP_DEG),
            "off_axis_mm": round(off, 2), "above_floor_mm": round(dz, 2), "tilt_deg": round(tl, 2)}


def robot_on(row, part="cuvette"):
    """Contact pairs of the robot (or its tool) with the cuvette that count as a touch."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("N", 0.0)) if isinstance(v, dict) else 1.0
        if part in k.split("|") and ("tool:" in k or "robot:" in k) and ff > TOL["touch_N"]:
            keys.append(k)
    return keys


def inspection_metric(times, values, threshold):
    """Date the overall peak and every continuous excursion above the threshold."""
    peak_index = int(np.argmax(values))
    excursions = []
    active = None
    for t, value in zip(times, values):
        if value <= threshold:
            active = None
            continue
        if active is None:
            active = {"start_t": t, "end_t": t, "peak_t": t, "peak": value}
            excursions.append(active)
        active["end_t"] = t
        if value > active["peak"]:
            active.update(peak_t=t, peak=value)
    return {"peak": float(values[peak_index]), "peak_t": times[peak_index] if values[peak_index] > 0 else None,
            "violations": excursions}


def inspect_blank(trace):
    times = np.array([r["t"] for r in trace])
    height = [r["parts"]["blank"]["pos"][2] for r in trace]
    # Use the actual displacement across each recorded frame, including the release.
    descent = np.maximum(0., -np.diff(height) / np.diff(times))
    pushes = [r["blank_jaws_N"] for r in trace]
    jaw_load = np.median(np.lib.stride_tricks.sliding_window_view(pushes, 3), axis=1)
    floor_push = [r["contacts"].get("blank|floor", {}).get("N", 0.) for r in trace]
    # Timestamp a displacement interval or load window at its end.
    speed = inspection_metric(times[1:], descent, TOL["fall_mps"] * INSPECTION_FACTOR)
    jaws = inspection_metric(times[2:], jaw_load, TOL["blank_load_N"] * INSPECTION_FACTOR)
    floor = inspection_metric(times, floor_push, TOL["touch_N"])
    return {"ok": not (jaws["violations"] or speed["violations"] or floor["violations"]),
            "peak_median_N": round(jaws["peak"], 3), "descent_mps": round(speed["peak"], 5),
            "floor_contact": bool(floor["violations"]),
            "jaw_load_N": jaws, "descent_speed_mps": speed, "floor_push_N": floor}


def inspect_filter_windows(trace):
    if any(len(r.get("filter_window_loads_N", ())) != 12 or "filter_chipped" not in r for r in trace):
        return {"ok": False, "limit_N": 3., "reason": "Record lacks a complete filter window inspection"}
    window_loads = np.array([r["filter_window_loads_N"] for r in trace])
    # Take each pane's median first; adjacent spikes on two panes cannot chip either.
    rolling = np.median(np.lib.stride_tricks.sliding_window_view(window_loads, 3, axis=0), axis=-1)
    times = np.array([r["t"] for r in trace])
    intervals = np.abs(np.diff(times) - FRAME_S) <= TIME_SLOP_S
    rolling = np.where((intervals[:-1] & intervals[1:])[:, None], rolling, 0.)
    inspection = inspection_metric(times[2:], rolling.max(axis=1), 3. * INSPECTION_FACTOR)
    return {"ok": not inspection["violations"] and not any(r["filter_chipped"] for r in trace),
            "limit_N": 3., "window_peaks_N": rolling.max(axis=0).round(4).tolist(), **inspection}


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    face = spec["holder"]["top_z"]; hc = spec["holder"]["center_xy"]; fall = (0.0, None)
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = r1["t"] - r0["t"]
        c0, c1 = r0["parts"]["cuvette"], r1["parts"]["cuvette"]
        r1["_lin"] = float(np.linalg.norm(np.subtract(c1["pos"], c0["pos"]))) / dt
        q0, q1 = np.array(c0["quat_wxyz"]), np.array(c1["quat_wxyz"])
        # Normalise before taking the shortest turn; the stored quaternions are float32.
        cosine = abs(float(q0 @ q1)) / (np.linalg.norm(q0) * np.linalg.norm(q1))
        r1["_ang"] = 2 * math.acos(min(1., cosine)) / dt
        p1 = r1["parts"]["cuvette"]["pos"]; z0, z1 = float(r0["parts"]["cuvette"]["pos"][2]), float(p1[2])
        in_well = z1 < face and math.hypot(p1[0] - hc[0], p1[1] - hc[1]) < 0.007
        if in_well and (z0 - z1) / dt > fall[0]:
            fall = ((z0 - z1) / dt, r1["t"])
    final = {}
    final["in_holder"] = in_holder(trace[-1], spec)
    be = beam_error_deg(spec, trace[-1]["parts"]["cuvette"]["quat_wxyz"])
    final["facing_the_beam"] = {"ok": bool(be <= TOL["beam_deg"] + ANGLE_SLOP_DEG), "beam_error_deg": round(be, 2)}
    final["never_let_fall"] = {"ok": bool(fall[0] <= TOL["fall_mps"] * INSPECTION_FACTOR), "fastest_descent_in_holder_mps": round(fall[0], 4), "t": fall[1]}
    tch = robot_on(trace[-1])
    final["released"] = {"ok": bool(not tch and trace[-1].get("attached") != "cuvette"), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] * INSPECTION_FACTOR and trace[-1].get("_ang", 0) < TOL["still_ang_rps"] * INSPECTION_FACTOR),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - TIME_SLOP_S]
    span = win[-1]["t"] - win[0]["t"]
    hold_ok = (span >= TOL["hold_s"] - FRAME_S - TIME_SLOP_S
               and all(0 < b["t"]-a["t"] <= FRAME_S + TIME_SLOP_S for a, b in zip(win, win[1:])))
    bad = None
    for r in win:
        if (robot_on(r) or r.get("attached") == "cuvette" or r.get("_lin", 0) >= TOL["still_lin_mps"] * INSPECTION_FACTOR or r.get("_ang", 0) >= TOL["still_ang_rps"] * INSPECTION_FACTOR
                or not in_holder(r, spec)["ok"] or beam_error_deg(spec, r["parts"]["cuvette"]["quat_wxyz"]) > TOL["beam_deg"] + ANGLE_SLOP_DEG):
            hold_ok = False; bad = {"t": r["t"], "in_holder": in_holder(r, spec)["ok"], "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if set(k.split("|")) == {"cuvette", "floor"} and isinstance(v, dict) and v.get("N", 0.0) > TOL["touch_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    final["filter_windows_intact"] = inspect_filter_windows(trace)
    final["blank_intact"] = inspect_blank(trace)
    spill = max(tilt_deg(r["parts"]["cuvette"]["quat_wxyz"]) for r in trace)
    final["sample_unspilled"] = {"ok": spill <= 12 + ANGLE_SLOP_DEG, "maximum_tilt_deg": round(spill, 3)}
    seal_load = [sum(r["contacts"].get(pair, {}).get("N", 0.) for pair in ("collar|cuvette", "cuvette|stopper"))
                 for r in trace]
    seal = float(np.median(np.lib.stride_tricks.sliding_window_view(seal_load, 3), axis=1).max())
    final["quartz_intact"] = {"ok": seal <= 30. * INSPECTION_FACTOR, "peak_median_N": round(seal, 3), "limit_N": 30.}
    tip = 0.
    pairs = {k for r in trace for k in r["contacts"] if "vent" in k.split("|")}
    for pair in pairs:
        push = np.array([r["contacts"].get(pair, {}).get("N", 0.) for r in trace])
        tip = max(tip, float(np.median(np.lib.stride_tricks.sliding_window_view(push, 3), axis=1).max()))
    final["vent_intact"] = {"ok": tip <= 3.0 * INSPECTION_FACTOR and not any(r["vent_chipped"] for r in trace),
                           "peak_median_N": round(tip, 4), "limit_N": 3.0}
    # Reconstruct individual contacts from net pair pushes and plunger motion.
    # A median across the maximum of several poles would splice unrelated spikes.
    switch = spec["button"]
    pole_names = ("button", "button_b", "button_c")
    peaks = []
    makes = []
    strokes = []
    for i, (name, pole) in enumerate(zip(pole_names, switch["cartridges"])):
        load = np.array([sum(v["N"] for k, v in r["contacts"].items()
                             if name in k.split("|") and ("tool:" in k or "robot:" in k)) for r in trace])
        # The split-jaw measurement includes any opposing pushes cancelled in
        # a combined tool-body pair. Unsqueezed contacts give the same total.
        load = np.maximum(load, [r["pole_loads_N"][i] for r in trace])
        rolling_load = np.median(np.lib.stride_tricks.sliding_window_view(load, 3), axis=1)
        peaks.append(float(max(rolling_load)))
        if i == switch["leaf"]:
            peak = float(max(rolling_load))
            final["service_leaf_intact"] = {"ok": peak <= 4. * INSPECTION_FACTOR and not any(r["service_leaf_set"] for r in trace),
                                            "well": i, "peak_median_N": round(peak, 4), "limit_N": 4.}
            continue
        rest = face + .027 - pole["depth"] - .010*9.81/pole["stiffness"]
        travel = rest - np.array([r["parts"][name]["pos"][2] for r in trace])
        past = travel - pole["force"]/pole["stiffness"]
        over = np.where(load > .25, np.maximum(0., past*1000), 0.)
        strokes.append(float(np.median(np.lib.stride_tricks.sliding_window_view(over, 3), axis=1).max()))
        makes.append((load > .25) & (past >= 0.))
    final["button_intact"] = {"ok": max(peaks) <= 15. * INSPECTION_FACTOR, "peak_median_N": round(max(peaks), 3), "limit_N": 15.}
    final["switch_diaphragm_intact"] = {"ok": max(strokes) <= .45 * INSPECTION_FACTOR and not any(r["switch_creased"] for r in trace),
                                       "peak_median_mm": round(max(strokes), 4), "limit_mm": .45}
    since = previous = None
    longest = 0.
    for r, both in zip(trace, makes[0] & makes[1]):
        ready = r["stage"] >= 6 and all(r[k] for k in ("lid_latched", "blank_in_rack", "sample_ok", "stopper_home", "filter_set"))
        if ready and both:
            if since is None or r["t"]-previous > FRAME_S + TIME_SLOP_S:
                since = r["t"]
            longest = max(longest, r["t"]-since)
        else:
            since = None
        previous = r["t"]
    final["dual_contact_hold"] = {"ok": longest >= 2. - FRAME_S - TIME_SLOP_S, "longest_s": round(longest, 3)}
    assembled = ("blank_in_rack", "stopper_home", "filter_set", "lid_latched", "measurement_started")
    rest_parts = ("blank", "stopper", "collar", "lid", "latch", "wheel", "button", "button_b", "button_c", "vent", "filter_glass")
    resting = all(all(r[k] for k in assembled) and all(
        part in r["parts"] and not robot_on(r, part) and r.get("attached") != part and
        np.linalg.norm(r["parts"][part]["linvel"]) < TOL["still_lin_mps"] * INSPECTION_FACTOR and
        np.linalg.norm(r["parts"][part]["angvel"]) < TOL["still_ang_rps"] * INSPECTION_FACTOR
        for part in rest_parts) for r in win)
    final["assembly_released_and_still"] = {"ok": bool(resting), "window_s": round(span, 3)}
    for field in assembled:
        final[field] = {"ok": bool(trace[-1][field])}
    stages = []
    for i, name in enumerate(STAGES[:-1], 1):
        when = next((r["t"] for r in trace if r["stage"] >= i), None)
        stages.append({"name": name, "ok": when is not None, "t": when})
    final["ordered_cycle"] = {"ok": all(s["ok"] for s in stages)}
    final["physics_integrity"]["ok"] &= (set(parts) == {"cuvette", "lid", "latch", "blank", "stopper", "collar", "wheel", "button", "button_b", "button_c", "vent", "filter_glass"}
                                         and audit.get("pose_writes_to_parts_after_reset") == 0)
    success = all(v["ok"] for v in final.values())
    stages.append({"name": "done", "ok": bool(success), "t": tf if success else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
