#!/usr/bin/env python3
"""Verifier of get-the-ring-from-storage: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. Every trace row carries the scene's measure() (scene.py): for each
pot its middle from its saucer's (pot{k}_off_mm), its foot above the saucer's floor (pot{k}_up_mm) and its tilt; the key's
place in the lock, the lock's angle (key_deg), the lid's (lid_deg), the tray on the mat, the ring in the dish; and the latched
key_revealed, unlocked, lid_opened, ring_out.

Success = the ring lies in the jewellery dish AND the lock was opened with the key AND the lid stands open or is closed again
AND the tray lies flat on the felt mat AND the three pots stand on their saucers AND no pot was ever tipped over AND for the
last >= 1 s all this holds, nothing of the robot or its tool touches a part (TOL touch_*), no vacuum holds one, and they are still AND no
part ever touched the floor AND physics integrity.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# Nominal placement limits. Allow for small settling and pose measurement errors.
POSITION_MARGIN_MM = 0.25
ANGLE_MARGIN_DEG = 0.1
CAM_ROUNDING_DEG = 0.00500001  # half the last digit in older cylinder angle records
TIME_QUANTUM_S = 0.00001      # precision of recorded timestamps
TOL = {"ring_dish_r_mm": 40.0, "ring_dish_up_mm": 10.0, "lid_open_deg": 95.0, "lid_closed_deg": 3.0, "tray_off_mm": 40.0,
       "tray_up_mm": 3.0, "tray_tilt_deg": 3.0, "pot_off_mm": 15.0, "pot_up_mm": 3.0, "pot_tilt_deg": 5.0, "tipped_deg": 30.0, "pot_lifted_mm": 20.0,
       "ring_dish_min_mm": -1.0, "key_off_mm": 2.0, "key_seat_min_mm": -10.0, "key_seat_mm": 4.0, "key_open_off_mm": 5.0, "key_open_seat_mm": 18.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0,
       "hem_yield_N": 4., "blade_yield_Nm": .36, "collar_yield_N": 48., "shell_yield_N": 22., "enamel_yield_N": 12., "buffer_yield_mm": 6.0, "ear_yield_N": 16.0, "touch_N": 0.5, "touch_key_N": 0.25, "touch_ring_N": 0.07}          # a touch counts from these (key and ring: a little less than their weight)
STAGES = ["pot lifted", "key in sight", "key in the lock", "lock open", "lid open", "tray bolts parked", "tray on the mat", "ring in the dish", "pots back", "done"]
POTS = ("pot0", "pot1", "pot2")
SLIDES = ("slide_left", "slide_right")
PARTS = (*POTS, "key", "lock", "lid", "tray", "ring", *SLIDES)
TOUCH = {p: TOL.get(f"touch_{p}_N", TOL["touch_N"]) for p in PARTS}


def in_mm(value, low, high):
    return low - POSITION_MARGIN_MM <= value <= high + POSITION_MARGIN_MM


def ring_in_dish(r):
    return (in_mm(r["ring_dish_r_mm"], 0, TOL["ring_dish_r_mm"])
            and in_mm(r["ring_dish_up_mm"], TOL["ring_dish_min_mm"], TOL["ring_dish_up_mm"]))


def lid_ok(r):
    return r["lid_deg"] >= TOL["lid_open_deg"] - ANGLE_MARGIN_DEG or abs(r["lid_deg"]) <= TOL["lid_closed_deg"] + ANGLE_MARGIN_DEG


def tray_on_mat(r):
    return (in_mm(r["tray_mat_off_mm"], 0, TOL["tray_off_mm"])
            and in_mm(abs(r["tray_mat_up_mm"]), 0, TOL["tray_up_mm"])
            and r["tray_tilt_deg"] <= TOL["tray_tilt_deg"] + ANGLE_MARGIN_DEG)


def pots_back(r):
    return all(in_mm(r[k + "_off_mm"], 0, TOL["pot_off_mm"])
               and in_mm(abs(r[k + "_up_mm"]), 0, TOL["pot_up_mm"])
               and r[k + "_tilt_deg"] <= TOL["pot_tilt_deg"] + ANGLE_MARGIN_DEG for k in POTS)


def key_in_lock(r):
    """A stage only. Deeper than its seat counts too: in records from before the key had CCD, a dropped key could sink a few mm into the lock."""
    return (in_mm(r["key_lock_off_mm"], 0, TOL["key_off_mm"])
            and in_mm(r["key_seat_mm"], TOL["key_seat_min_mm"], TOL["key_seat_mm"]))


def state_ok(r):
    return ring_in_dish(r) and lid_ok(r) and tray_on_mat(r) and pots_back(r)


def opened_with_key(r):
    """The key's blade (22 mm) is in the keyhole, seated or not: asked of the first row in which the lock is open."""
    return (in_mm(r["key_lock_off_mm"], 0, TOL["key_open_off_mm"])
            and in_mm(abs(r["key_seat_mm"]), 0, TOL["key_open_seat_mm"]))


def bolts_parked(r):
    return all(r.get(k + "_parked", False) for k in SLIDES)


def measured_contacts(trace):
    # A pair pushing for two out of three consecutive 30 Hz samples has
    # reached the specified 0.1 s median. Missing contact in a row is zero.
    prev, older = set(), set()
    for r in trace:
        current = set()
        for pair, v in r["contacts"].items():
            threshold = min((TOUCH[n] for n in pair.split("|") if n in TOUCH), default=None)
            if threshold is None:
                continue
            # The jaw sum has full precision. A logged net push at the exact
            # limit could have rounded up from half a millinewton below it.
            jaw = r.get("jaw_pair_N", {}).get(pair)
            if (jaw >= threshold if jaw is not None else v["N"] > threshold):
                current.add(pair)
        yield (prev & current) | (older & (prev | current))
        older, prev = prev, current


def robot_on(r):
    return [k for k in sorted(r["_touches"]) if "tool:" in k or "robot:" in k]


def slide_integrity(trace, kind, limit):
    peaks = {}
    for name in SLIDES:
        field = name + "_" + kind
        if not all(field in r and field + "_split" in r for r in trace):
            return {"ok": False, "missing": field}
        values = np.asarray([r[field] for r in trace])
        windows = np.lib.stride_tricks.sliding_window_view(values, 3)
        peaks[name] = float(np.max(np.median(windows, axis=1)))
    split = next((r["t"] for r in trace if any(r[name+"_"+kind+"_split"] for name in SLIDES)), None)
    return {"ok": split is None and max(peaks.values()) <= limit, "peak_medians": peaks, "first_split_s": split}


def material_integrity(trace, parts, limit, unit="N"):
    peaks = {}
    first_split = None
    for name in parts:
        load, split = name + "_load_" + unit, name + "_split"
        if not all(load in r and split in r for r in trace):
            return {"ok": False, "missing": name}
        values = np.asarray([r[load] for r in trace])
        peaks[name] = float(np.median(np.lib.stride_tricks.sliding_window_view(values, 3), axis=1).max())
        when = next((r["t"] for r in trace if r[split]), None)
        if when is not None and (first_split is None or when < first_split):
            first_split = when
    return {"ok": first_split is None and max(peaks.values()) <= limit,
            "peak_medians_" + unit: peaks, "first_split_s": first_split}


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 3:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    floor = sorted({pair for contacts in measured_contacts(trace) for pair in contacts if "floor" in pair.split("|")})
    last = trace[-1]; tf = last["t"]
    # Timestamps are rounded to five decimal places on a 30 Hz clock.
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 0.00002]
    # The first pose starts the hold. Its contact forces describe time *before*
    # that pose. Judge the forces over the same intervals as the motion.
    win[0]["_touches"] = set()
    for r, contacts in zip(win[1:], measured_contacts(win[1:])):
        r["_touches"] = contacts
    for r0, r1 in zip(win[:-1], win[1:]):                       # speeds from the logged poses
        # Either endpoint can round by half a time quantum.
        dt = r1["t"] - r0["t"] + TIME_QUANTUM_S
        lin = ang = 0.0
        for b in PARTS:
            a, c = r0["parts"][b], r1["parts"][b]
            lin = max(lin, float(np.linalg.norm(np.subtract(c["pos"], a["pos"]))) / dt)
            qa, qb = np.asarray(a["quat_wxyz"]), np.asarray(c["quat_wxyz"])
            cosine = abs(float(np.dot(qa, qb))) / (np.linalg.norm(qa)*np.linalg.norm(qb))
            ang = max(ang, 2 * math.acos(min(1., cosine)) / dt)
        r1["_still"] = lin < TOL["still_lin_mps"] and ang < TOL["still_ang_rps"]
    pick = lambda *ks: {k: last[k] for k in ks}   # noqa: E731
    P = {}
    P["ring_in_dish"] = {"ok": ring_in_dish(last), **pick("ring_dish_r_mm", "ring_dish_up_mm")}
    spec = json.loads((ep / "scene_spec.json").read_text())
    cam = spec["lock"]
    opening_index = next((i for i, r in enumerate(trace) if r["unlocked"]), None)
    opened = trace[opening_index] if opening_index is not None else None
    # The flag records the physical release. Older records round the angle to 0.01°.
    by_key = (opened is not None and opened_with_key(opened) and "release_deg" in cam
              and cam["unlock_sign"] * opened["key_deg"] >= cam["release_deg"] - CAM_ROUNDING_DEG
              and all(cam["unlock_sign"] * trace[i]["key_deg"] <= cam["release_deg"] + CAM_ROUNDING_DEG
                      for i in range(opening_index)))
    P["lock_opened"] = {"ok": by_key, "max_key_deg": max(abs(r["key_deg"]) for r in trace),
                        "at_opening": None if opened is None else {k: opened[k] for k in ("t", "key_deg", "key_lock_off_mm", "key_seat_mm")}}
    P["lid_open_or_closed"] = {"ok": lid_ok(last), **pick("lid_deg")}
    P["tray_on_mat"] = {"ok": tray_on_mat(last), **pick("tray_mat_off_mm", "tray_mat_up_mm", "tray_tilt_deg")}
    rim_z = spec["box"]["top_z"]
    lifted = next((r for r in trace if r["parts"]["tray"]["pos"][2] >= rim_z), None)
    parked_at_lift = lifted is not None and bolts_parked(lifted)
    P["tray_bolts_parked"] = {"ok": parked_at_lift and bolts_parked(last),
                             "at_rim_s": None if lifted is None else lifted["t"],
                             "parked_at_rim": parked_at_lift, "parked_at_end": bolts_parked(last)}
    P["buffers_intact"] = slide_integrity(trace, "Buffer", TOL["buffer_yield_mm"])
    P["ears_intact"] = slide_integrity(trace, "Ear", TOL["ear_yield_N"])
    P["pot_shells_intact"] = material_integrity(trace, POTS, TOL["shell_yield_N"])
    P["ring_enamel_intact"] = material_integrity(trace, ("ring",), TOL["enamel_yield_N"])
    P["collars_intact"] = material_integrity(trace, [k + "_collar" for k in POTS], TOL["collar_yield_N"])
    P["lid_hem_intact"] = material_integrity(trace, ("lid_hem",), TOL["hem_yield_N"])
    P["blade_intact"] = material_integrity(trace, ("key_blade",), TOL["blade_yield_Nm"], "Nm")
    P["pots_back"] = {"ok": pots_back(last), **pick(*(f"{k}_{f}" for k in POTS for f in ("off_mm", "up_mm", "tilt_deg")))}
    peak_tilt = {}
    first_crossings = {}
    for pot in POTS:
        field = pot + "_tilt_deg"
        peak = max(trace, key=lambda row: row[field])
        peak_tilt[pot] = {"t": peak["t"], "tilt_deg": peak[field]}
        first = next((r for r in trace if r[field] > TOL["tipped_deg"]), None)
        if first is not None:
            first_crossings[pot] = {"t": first["t"], "tilt_deg": first[field], "phase": first.get("phase"),
                                    "tool": first.get("tool"), "foot_up_mm": first[pot + "_up_mm"],
                                    "offset_mm": first[pot + "_off_mm"]}
    tipped = [k for k in POTS if peak_tilt[k]["tilt_deg"] > TOL["tipped_deg"] + ANGLE_MARGIN_DEG]
    P["no_pot_tipped_over"] = {"ok": not tipped, "tipped": tipped, "first_over_30_deg": first_crossings, "peak": peak_tilt}
    bad = next(({"t": r["t"], "contacts": robot_on(r), "attached": r.get("attached"), "state_ok": state_ok(r), "still": r.get("_still", True)} for r in win
                if robot_on(r) or r.get("attached") or not state_ok(r) or not bolts_parked(r) or not r.get("_still", True)), None)
    P["released_and_still_1s"] = {"ok": bad is None and win[-1]["t"] - win[0]["t"] >= TOL["hold_s"] - 0.00002, "first_violation": bad}
    P["nothing_dropped"] = {"ok": not floor, "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    P["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                              and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": parts, "joints": joints}
    success = all(v["ok"] for v in P.values())
    conds = [lambda r: max(r[k + "_up_mm"] for k in POTS) >= TOL["pot_lifted_mm"] - POSITION_MARGIN_MM, lambda r: r["key_revealed"], key_in_lock, lambda r: r["unlocked"] and by_key,
             lambda r: r["lid_deg"] >= TOL["lid_open_deg"] - ANGLE_MARGIN_DEG, bolts_parked, tray_on_mat, ring_in_dish, pots_back]
    stages, t0 = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t0 = next((r["t"] for r in trace if r["t"] >= t0 and cond(r)), None) if t0 is not None else None
        stages.append({"name": name, "ok": t0 is not None, "t": t0})
    stages.append({"name": "done", "ok": bool(success and t0 is not None), "t": tf if success and t0 is not None else None})
    return {"success": bool(success), "predicates": P, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
