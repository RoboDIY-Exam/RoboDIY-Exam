#!/usr/bin/env python3
"""Verifier of prepare-the-injection-tray: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. scene.py's extra_state() describes the numbers in every trace
row (where each part is, relative to where it belongs).

Success = at the end the marked vial stands in the tray's vial ring without its cap, the cap lies in the sharps bin, the swab
roll in the kidney dish, the lid sits in the jar's rim, the drawer is shut and the eight other vials stand in their box AND
no vial was ever pushed or squeezed harder than its glass takes AND the open vial never tilted over 20 deg AND no loose part
ever touched the bench or the floor AND, for the last >= 1 s, nothing of the robot or its tool touches any part, nothing is
attached, and they stay put AND physics integrity (every part dynamic with gravity; only declared joints on them).

Stages (in order, each a state of the world that holds at or after the stage before it): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"drawer_shut_mm": 3.0, "drawer_open_mm": 100.0, "seat_mm": 3.0,
       "ring_off_mm": 3.0, "ring_up_mm": 2.0, "ring_tilt_deg": 5.0, "open_tilt_deg": 20.0, "force_window_s": 0.1, "lip_N": 8.0, "peel_Nm": 0.055, "swab_N": 14.0, "wrap_N": 4.0, "skirt_side_N": 12.0, "neck_N": 10.0, "diaphragm_N": 8.0,
       "bin_xy_mm": 45.0, "bin_up_mm": 60.0, "dish_up_mm": 20.0,
       "lid_seat_mm": 1.0, "lid_off_mm": 2.5, "lid_tilt_deg": 1.5,
       "others_off_mm": 5.0, "others_up_mm": 5.0, "others_tilt_deg": 10.0,
       "still_mm": 2.0, "hold_s": 1.0, "touch_N": 0.5, "touch_light_N": 0.05}
STAGES = ["drawer open", "marked vial in the decapping block", "cap in the sharps bin", "lid off the jar", "swab in the kidney dish",
          "lid back on the jar", "open vial in the tray's ring", "drawer shut", "done"]
OTHERS = tuple(f"neighbour{i}" for i in range(8))
VIALS = ("vial",) + OTHERS
LOOSE = VIALS + ("cap", "lid", "swab")        # the parts that may never touch the bench or the floor
PARTS = LOOSE + ("drawer",)
LIGHT = ("cap", "swab")
# The logger rounds physics time to five decimal places.
TIME_EPS_S = 0.000011


def pairs(row):
    for k, v in row.get("contacts", {}).items():
        yield k.split("|"), float(v["N"])


def touch_N(part):
    return TOL["touch_light_N"] if part in LIGHT else TOL["touch_N"]


def bench_or_floor_contacts(trace):
    first = {}
    last_row = {}
    for i, row in enumerate(trace):
        for (a, b), force in pairs(row):
            surface, part = (a, b) if a in ("bench", "floor") else (b, a)
            if surface not in ("bench", "floor") or part not in LOOSE or force <= touch_N(part):
                continue
            if part not in first:
                first[part] = {"surface": surface, "first_t": row["t"], "first_N": force,
                               "peak_N": force, "readings": 0}
            elif last_row[part] != i - 1 or first[part]["surface"] != surface:
                continue  # Report the first uninterrupted contact on the original surface.
            hit = first[part]
            hit["last_t"] = row["t"]
            hit["peak_N"] = max(hit["peak_N"], force)
            hit["readings"] += 1
            # Each force reading covers the preceding 1/30 s. Actual contact can be shorter.
            hit["sampled_s"] = round(hit["readings"] / 30, 5)
            last_row[part] = i
    return {"ok": not first, "first_t": {p: hit["first_t"] for p, hit in first.items()},
            "first_contact": first}


def num(row, key):
    v = row.get(key); return 1e3 if v is None else float(v)


def drawer_shut(r):
    return bool(abs(num(r, "drawer_open_mm")) <= TOL["drawer_shut_mm"])


def vial_in_block(r):
    return bool(num(r, "vial_seat_off_mm") <= TOL["seat_mm"] and abs(num(r, "vial_seat_up_mm")) <= TOL["seat_mm"] and num(r, "vial_tilt_deg") <= TOL["ring_tilt_deg"])


def vial_in_ring(r):
    return bool(r.get("cap_off") and num(r, "vial_ring_off_mm") <= TOL["ring_off_mm"] and abs(num(r, "vial_ring_up_mm")) <= TOL["ring_up_mm"]
                and num(r, "vial_tilt_deg") <= TOL["ring_tilt_deg"])


def cap_in_bin(r):
    return bool(r.get("cap_off") and abs(num(r, "cap_bin_dx_mm")) <= TOL["bin_xy_mm"] and abs(num(r, "cap_bin_dy_mm")) <= TOL["bin_xy_mm"]
                and -2.0 <= num(r, "cap_bin_up_mm") <= TOL["bin_up_mm"])


def swab_in_dish(r):
    return bool(r.get("swab_in_dish_outline") and -2.0 <= num(r, "swab_dish_up_mm") <= TOL["dish_up_mm"])


def lid_on(r):
    return bool(abs(num(r, "lid_above_seat_mm")) <= TOL["lid_seat_mm"] and num(r, "lid_axis_off_mm") <= TOL["lid_off_mm"] and num(r, "lid_tilt_deg") <= TOL["lid_tilt_deg"])


def others_in_box(r):
    return bool(num(r, "others_off_mm") <= TOL["others_off_mm"] and num(r, "others_up_mm") <= TOL["others_up_mm"] and num(r, "others_tilt_deg") <= TOL["others_tilt_deg"])


PLACED = {"open_vial_in_the_ring": (vial_in_ring, ("vial_", "cap_off")), "cap_in_the_sharps_bin": (cap_in_bin, ("cap_",)), "swab_in_the_kidney_dish": (swab_in_dish, ("swab_",)),
          "lid_on_the_jar": (lid_on, ("lid_",)), "drawer_shut": (drawer_shut, ("drawer_",)), "other_vials_in_their_box": (others_in_box, ("others_",))}


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    required = {part + "_load_N" for part in PARTS} | {
        "skirt_side_N", "skirt_creased", "neck_load_N", "neck_chipped",
        "wrap_load_N", "wrap_split", "diaphragm_N", "diaphragm_buckled", "lip_load_N", "cap_peel_Nm", "lip_torn", "curl_torn", "swab_crushed"}
    incomplete = next((r for r in trace if not required.issubset(r)
                       or any(not isinstance(v, dict) or "N" not in v for v in r.get("contacts", {}).values())), None)
    if len(trace) < 40 or incomplete is not None:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace),
                "first_incomplete_t": None if incomplete is None else incomplete.get("t")}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]
    final = {name: {"ok": f(last), **{k: v for k, v in last.items() if k.startswith(keys)}} for name, (f, keys) in PLACED.items()}
    # the push or squeeze on each vial: a median over any 0.1 s (one-step spikes do not break it)
    def peak_load(field):
        a = np.array([r[field] for r in trace], dtype=float)
        return float(np.max(np.median(np.lib.stride_tricks.sliding_window_view(a, 3), axis=1)))

    for name, field, damage, limit in (
            ("drawer_lip_intact", "lip_load_N", "lip_torn", TOL["lip_N"]),
            ("cap_curl_intact", "cap_peel_Nm", "curl_torn", TOL["peel_Nm"]),
            ("cap_skirt_intact", "skirt_side_N", "skirt_creased", TOL["skirt_side_N"]),
            ("vial_neck_intact", "neck_load_N", "neck_chipped", TOL["neck_N"]),
            ("outer_wrap_intact", "wrap_load_N", "wrap_split", TOL["wrap_N"]),
            ("lid_diaphragm_intact", "diaphragm_N", "diaphragm_buckled", TOL["diaphragm_N"]),
            ("swab_intact", "swab_load_N", "swab_crushed", TOL["swab_N"])):
        peak_value = peak_load(field)
        final[name] = {"ok": bool(peak_value <= limit and all(r.get(damage) is False for r in trace)),
                       "peak_median": round(peak_value, 5), "limit": limit}
    peak = {v: peak_load(v + "_load_N") for v in VIALS}
    worst = max(peak, key=peak.get)
    final["glass_whole"] = {"ok": bool(peak[worst] <= float(spec["vial"]["glass_N"])), "peak_median_force_N": round(peak[worst], 2), "on": worst}
    tilt = max((num(r, "vial_tilt_deg") for r in trace if r.get("cap_freed")), default=0.0)
    final["open_vial_kept_upright"] = {"ok": bool(tilt <= TOL["open_tilt_deg"]), "tilt_max_deg": round(tilt, 2)}
    final["nothing_dropped"] = bench_or_floor_contacts(trace)
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - TIME_EPS_S]
    span = win[-1]["t"] - win[0]["t"]; bad = None
    # Body coordinates come from single-precision metre poses. Compare displacement
    # to the nearest micrometre so an exact 2 mm move survives that conversion.
    moved = {p: round(max(1000.0 * math.dist(r["parts"][p]["pos"], win[0]["parts"][p]["pos"])
                          for r in win), 3) for p in PARTS}
    for r in win:
        on = [p for p in PARTS if num(r, p + "_load_N") > touch_N(p)]; off = [k for k, (f, _) in PLACED.items() if not f(r)]
        if on or off or r.get("attached"):
            bad = {"t": r["t"], "contacts": on, "attached": r.get("attached"), "not_in_place": off}; break
    final["released_and_still_1s"] = {"ok": bool(span >= TOL["hold_s"] - TIME_EPS_S and bad is None and max(moved.values()) <= TOL["still_mm"]),
                                      "window_s": round(span, 5), "moved_max_mm": max(moved.values()), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": set(parts) == set(PARTS) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    # (the crimp lets go only under the fork, whose tines reach 20 mm in front of the mark: once it has, the vial was in the block;
    # and it got there only out of the open drawer, whose front rows are free before it is 100 mm out)
    in_block = lambda r: vial_in_block(r) or bool(r.get("cap_freed"))   # noqa: E731
    conds = [lambda r: (r.get("drawer_open_mm") is not None and num(r, "drawer_open_mm") >= TOL["drawer_open_mm"]) or in_block(r), in_block, cap_in_bin,
             lambda r: bool(r.get("lid_off")), swab_in_dish, lid_on, vial_in_ring, drawer_shut]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
