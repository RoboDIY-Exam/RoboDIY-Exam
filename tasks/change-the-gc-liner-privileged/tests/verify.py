#!/usr/bin/env python3
"""Verifier of change-the-gc-liner: judges the recorded live episode from its files, with no learned judge and nothing the agent
wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls verify(record_dir) on the
record the robot service wrote. The scene's extra state in every trace row: ring_nut_deg / septum_nut_deg (from the seat, + =
open), _max_deg, _on (its thread holds it); old_liner_load / new_liner_load ([squeeze, x, y, z] N: the robot's load on the glass,
mean since the last row); wrist_N (the net force at the wrist).

Success = at the end the new liner stands on its seal, the ring nut and the septum nut are back and tight, the new septum lies
flat in its seat between them, the old septum is in the bin, the old liner whole in the beaker AND the glass was never overloaded,
the new liner never fell, the old one was set down in the beaker, the robot never pressed on the other two liners, no part touched the
floor AND, for the last >= 1 s, all of this holds, nothing of the robot touches a part and the installed parts are still AND
physics integrity.

Stages (in order, each a state of the world): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# Published operating limits. Material strength comes from the recorded scene.
TOL = {"rim_side_N": 8., "rim_down_N": 24., "false_start_deg": 10., "lead_half_deg": 7., "slit_bearing_deg": 12., "liner_seal_mm": 0.5, "liner_axis_mm": 0.6, "liner_tilt_deg": 1.0, "side_N": 15.0, "push_N": 80.0, "load_window_s": 0.1,
       "fall_mps": 0.4, "set_down_mm": 15.0, "neighbour_mm": 2.0, "neighbour_N": 0.5, "neighbour_window_s": 0.1, "nut_open_deg": 540.0, "nut_tight_deg": 20.0, "nut_seat_mm": 0.5,
       "septum_seat_mm": 0.4, "septum_axis_mm": 2.3, "well_clear_mm": 40., "pressure_fraction": .95, "isolated_s": 6., "septum_tilt_deg": 3.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
# Nominal limits above. Allow for pose quantisation, angle rounding and
# contact reporting resolution at an inclusive boundary.
MM_PAD, DEG_PAD = .05, .1
GLASS_FORCE_PAD, N_PAD = .05, .001
STAGES = ["inlet open", "old liner collected", "blue liner seated", "inlet reassembled", "done"]
PARTS = ("septum_nut", "ring_nut", "old_septum", "new_septum", "old_liner", "new_liner", "red_liner", "yellow_liner")
INSTALLED = ("septum_nut", "ring_nut", "new_septum", "new_liner")          # these must be still; the scrap may settle


def rot(q):
    w, x, y, z = np.asarray(q) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose(row, name):
    p = row["parts"][name]; R = rot(p["quat_wxyz"])
    return np.array(p["pos"], float), R[:, 2], math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))


def off_axis(p, c):
    return 1000 * math.hypot(p[0] - c[0], p[1] - c[1])


def disc(row, name, sp):
    p, axis, tilt = pose(row, name)
    centre = p + axis * (sp["septum"]["t"] / 2)
    underside = centre[2] - abs(axis[2]) * (sp["septum"]["t"] / 2)
    return centre, underside, min(tilt, 180. - tilt)


def septum_in_bin(row, sp):
    p, _, _ = disc(row, "old_septum", sp)
    b = sp["bin"]
    d = p[:2] - np.array(b["center_xy"])
    pad = MM_PAD / 1000
    inside = all(abs(v) <= w/2 + pad for v, w in zip(d, b["inner"]))
    return {"ok": bool(inside and b["floor_z"] - pad <= p[2] <= b["rim_z"] + pad),
            "off_mm": np.round(1000 * d, 1).tolist()}


def ends(row, name, sp):
    p, ax, _ = pose(row, name)
    return p, p + ax * sp["liner"]["length"]


def liner_in_beaker(row, sp):
    a, b = ends(row, "old_liner", sp); k = sp["beaker"]; m = (a + b) / 2; low = a if a[2] < b[2] else b
    return {"ok": bool(off_axis(m, k["center_xy"]) <= 1000 * k["r"] + MM_PAD and m[2] <= k["rim_z"] + MM_PAD/1000 and off_axis(low, k["center_xy"]) <= 1000 * k["r"] + MM_PAD and low[2] >= k["floor_z"] - 0.002),
            "middle_off_mm": round(off_axis(m, k["center_xy"]), 1), "low_end_above_floor_mm": round(1000 * (low[2] - k["floor_z"]), 1)}


def liner_home(row, sp):
    p, _, tl = pose(row, "new_liner"); i = sp["inlet"]; up = 1000 * (p[2] - i["seal_z"]); off = off_axis(p, i["center_xy"])
    return {"ok": bool(abs(up) <= TOL["liner_seal_mm"] + MM_PAD and off <= TOL["liner_axis_mm"] + MM_PAD and tl <= TOL["liner_tilt_deg"] + DEG_PAD), "above_seal_mm": round(up, 3), "axis_mm": round(off, 3),
            "tilt_deg": round(tl, 3)}


def nut_tight(row, sp, name, released_at):
    p, _, _ = pose(row, name); up = 1000 * (p[2] - sp[name]["seat_z"]); deg, mx, on = row.get(name + "_deg", 1e3), row.get(name + "_max_deg", 0.0), row.get(name + "_on", False)
    removed = row["t"] >= released_at[name]
    return {"ok": bool(on and removed and (name == "septum_nut" or deg <= TOL["nut_tight_deg"] + DEG_PAD) and abs(up) <= TOL["nut_seat_mm"] + MM_PAD), "open_deg": deg, "was_open_deg": mx, "on_thread": on,
            "above_seat_mm": round(up, 3)}


def septum_seated(row, sp):
    p, underside, tl = disc(row, "new_septum", sp)
    up = 1000 * (underside - sp["septum"]["seat_z"])
    off = off_axis(p, row["parts"]["ring_nut"]["pos"])
    seated = (abs(up) <= TOL["septum_seat_mm"] + MM_PAD and off <= TOL["septum_axis_mm"] + MM_PAD
              and tl <= TOL["septum_tilt_deg"] + DEG_PAD)
    return {"ok": bool(seated), "above_seat_mm": round(up, 3), "off_ring_nut_mm": round(off, 3), "tilt_deg": round(tl, 3)}


def slit_alignment(row):
    # The through-slit and the opposing lands have a half-turn symmetry.
    bearings = []
    for name in ("new_septum", "ring_nut"):
        axis = rot(row["parts"][name]["quat_wxyz"])[:, 0]
        bearings.append(math.degrees(math.atan2(axis[1], axis[0])))
    error = abs((bearings[0] - bearings[1] + 90.) % 180. - 90.)
    return {"ok": error <= TOL["slit_bearing_deg"] + DEG_PAD, "error_deg": round(error, 3)}


def out_of_well(row, sp, name):
    p, _, _ = pose(row, name)
    i = sp["inlet"]
    return bool(p[2] >= i["deck_z"] - MM_PAD/1000 or off_axis(p, i["center_xy"]) >= TOL["well_clear_mm"] - MM_PAD)


def final_state(row, sp, released_at):
    return {"new_liner_home": liner_home(row, sp), "ring_nut_tight": nut_tight(row, sp, "ring_nut", released_at), "new_septum_seated": septum_seated(row, sp),
            "slit_on_lands": slit_alignment(row), "septum_cap_refitted": nut_tight(row, sp, "septum_nut", released_at), "old_septum_in_bin": septum_in_bin(row, sp), "old_liner_in_beaker": liner_in_beaker(row, sp)}


def robot_on(row, names, f_min=0.005):
    """A single tool label can hide equal and opposite jaw loads in the pair net."""
    contacts = [k for k, v in row.get("contacts", {}).items()
                if any(n in names for n in k.split("|")) and ("tool:" in k or "robot:" in k) and float(v["N"]) > f_min]
    for name in names:
        load = row.get(name + "_load")
        if load and load[0] > f_min:
            contacts.append(name + " squeeze")
        if row.get(name + "_push_N", 0.) > f_min:
            contacts.append(name + " push")
    return contacts


def pressed(trace, names):
    """Largest rolling median of the summed arm/tool pair pushes on an individual neighbour."""
    medians = [np.median(np.lib.stride_tricks.sliding_window_view([r[name + "_push_N"] for r in trace], 3), axis=-1) for name in names]
    med = np.maximum.reduce(medians)
    i = int(np.argmax(med))
    return {"max_N": float(med[i]), "at_t": trace[i+1]["t"]}



def set_down(trace, sp, safe_releases=None):
    """Track each release through any subsequent free fall into the beaker."""
    k = sp["beaker"]
    radius = 1000 * k["r"] + MM_PAD
    held = False
    height = None
    in_beaker = False
    fall = 0.
    high = None
    limit = TOL["set_down_mm"] + MM_PAD
    for row in trace:
        touching = bool(robot_on(row, ("old_liner",)))
        if touching:
            held = True
            last = row
            continue
        if held:
            a, b = ends(last, "old_liner", sp)
            low = min((a, b), key=lambda p: p[2])
            height = 1000 * (low[2] - k["floor_z"])
            high = height
            in_beaker = off_axis(low, k["center_xy"]) <= radius and height >= -2.
            held = False
        if height is not None:
            a, b = ends(row, "old_liner", sp)
            low_height = 1000 * (min(a[2], b[2]) - k["floor_z"])
            high = max(high, low_height)
            if off_axis((a + b)/2, k["center_xy"]) <= radius:
                fall = max(fall, high - low_height)
            if safe_releases is not None and in_beaker and height <= limit and fall <= limit:
                safe_releases.add(row["t"])
    ok = (not held and in_beaker and height <= limit and fall <= limit and liner_in_beaker(trace[-1], sp)["ok"])
    return {"ok": bool(ok), "released_in_beaker": bool(in_beaker),
            "let_go_above_beaker_floor_mm": None if height is None else round(height, 2),
            "deepest_fall_over_beaker_mm": round(float(fall), 2)}


def glass_load(trace, name, limits):
    """Peak rolling median of each row's load. The opposing horizontal push counts both jaws."""
    L = np.array([r[name + "_load"] for r in trace], float)
    values = {"squeeze_N": L[:, 0], "side_N": np.hypot(L[:, 1], L[:, 2]), "push_N": np.maximum(0., -L[:, 3])}
    peaks = {}
    for k, a in values.items():
        med = np.median(np.lib.stride_tricks.sliding_window_view(a, 3), axis=-1)
        i = int(np.argmax(med))
        over = np.flatnonzero(med > limits[k] + GLASS_FORCE_PAD)
        peaks[k] = {"max": float(med[i]), "at_t": trace[i+1]["t"],
                    "first_over_s": trace[int(over[0])+2]["t"] if len(over) else None}
    return peaks



def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    readings = {"old_septum_peeled", "collar_residue", "old_skin_peak", "septum_face_torn", "face_shear_peak", "cap_compression", "slit_backed", "septum_lip_split", "lip_peak", "rim_chipped", "ring_thread_rolled", "rim_peak", "lead_peak", "ferrule_free", "glass_cracked", "septum_cored", "ferrule_peak", "compression_peak",
                "pressure", "isolated_s", "red_liner_push_N", "yellow_liner_push_N", "old_liner_load", "new_liner_load"}
    missing = sorted(k for k in readings if not trace or any(k not in r for r in trace))
    if len(trace) < 40 or missing:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace), "missing": missing}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    released_at = {name: next((r["t"] for r in trace if not r[name + "_on"]), math.inf)
                   for name in ("septum_nut", "ring_nut")}
    tf = trace[-1]["t"]; preds = final_state(trace[-1], sp, released_at)
    last = trace[-1]
    preds["collar_clean"] = {"ok": last["old_septum_peeled"] and not any(r["collar_residue"] for r in trace),
                            "peeled": last["old_septum_peeled"], "residue": last["collar_residue"],
                            "peak_fraction": max(r["old_skin_peak"] for r in trace),
                            "first_warning_s": next((r["t"] for r in trace if r.get("rubber_warning")), None)}
    preds["ferrule_released_intact"] = {"ok": last["ferrule_free"] and not last["glass_cracked"], "peak_fraction": last["ferrule_peak"],
                                        "first_warning_s": next((r["t"] for r in trace if r.get("glass_warning")), None)}
    preds["quartz_rim_intact"] = {"ok": not last["rim_chipped"], "peak_fraction": last["rim_peak"]}
    preds["ring_thread_intact"] = {"ok": not last["ring_thread_rolled"], "peak_fraction": last["lead_peak"]}
    preds["septum_intact"] = {"ok": not last["septum_cored"], "peak_fraction": last["compression_peak"]}
    preds["septum_facing_intact"] = {"ok": not any(r["septum_face_torn"] for r in trace),
                                     "peak_fraction": max(r["face_shear_peak"] for r in trace),
                                     "cap_first_warning_s": next((r["t"] for r in trace if r.get("cap_warning")), None)}
    preds["slit_supported"] = {"ok": last["slit_backed"] and not last["septum_lip_split"],
                               "backed": last["slit_backed"], "split": last["septum_lip_split"],
                               "peak_fraction": last["lip_peak"]}
    low = sp["service"]["seal_fraction"]
    high = low + sp["service"]["seal_width"]
    # The trace stores five decimals. The pressure calculation uses full spindle precision.
    preds["septum_in_sealing_range"] = {"ok": low - .000005 <= last["cap_compression"] <= high + .000005,
                                        "compression_fraction": last["cap_compression"]}
    preds["pressure_hold"] = {"ok": last["pressure"] >= TOL["pressure_fraction"] - .000005 and last["isolated_s"] >= TOL["isolated_s"] - .0001,
                              "pressure_fraction": last["pressure"], "isolated_s": last["isolated_s"]}
    # ---- the glass
    limits = {**sp["limits"], "squeeze_N": sp["service"]["squeeze_N"]}
    load = {n: glass_load(trace, n, limits) for n in ("old_liner", "new_liner")}
    preds["glass_whole"] = {"ok": bool(all(load[n][k]["max"] <= limits[k] + GLASS_FORCE_PAD for n in load for k in load[n])), "load": load, "limits_N": limits,
                            "squeeze_first_warning_s": next((r["t"] for r in trace if r.get("squeeze_warning")), None)}
    free = [not robot_on(r, ("new_liner",)) for r in trace]                 # a fall: only while nothing of the robot touches it
    v = [(np.linalg.norm(np.array(b["parts"]["new_liner"]["pos"]) - np.array(a["parts"]["new_liner"]["pos"])) / max(b["t"] - a["t"], 1e-6), b["t"]) for a, b, f, g in zip(trace[:-1], trace[1:], free[:-1], free[1:]) if f and g] or [(0.0, None)]
    preds["new_liner_never_fell"] = {"ok": bool(max(x[0] for x in v) <= TOL["fall_mps"] + .001), "max_speed_mps": round(float(max(v, key=lambda x: x[0])[0]), 3), "at_t": max(v, key=lambda x: x[0])[1]}
    safe_releases = set()
    preds["old_liner_set_down"] = set_down(trace, sp, safe_releases)
    old_overload = min((v["first_over_s"] for v in load["old_liner"].values()
                        if v["first_over_s"] is not None), default=math.inf)
    new_overload = min((v["first_over_s"] for v in load["new_liner"].values()
                        if v["first_over_s"] is not None), default=math.inf)
    others = ("red_liner", "yellow_liner")
    moved = max(float(np.linalg.norm(np.array(r["parts"][n]["pos"]) - np.array(trace[0]["parts"][n]["pos"]))) for r in trace for n in others) * 1000
    press = pressed(trace, others)
    preds["other_liners_untouched"] = {"ok": bool(moved <= TOL["neighbour_mm"] + MM_PAD and press["max_N"] <= TOL["neighbour_N"] + N_PAD), "moved_mm": round(moved, 2), "pressed": press}
    # ---- the last second
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-4]; span = win[-1]["t"] - win[0]["t"]
    hold, bad = span >= TOL["hold_s"] - 1e-4, None
    for r0, r1 in zip(win[:-1], win[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in INSTALLED:                                               # speeds by finite differences of the logged poses
            a, b = r0["parts"][k], r1["parts"][k]
            lin = max(lin, float(np.linalg.norm(np.array(b["pos"]) - np.array(a["pos"]))) / dt)
            qa, qb = (np.asarray(x["quat_wxyz"]) for x in (a, b))
            cosine = abs(float(qa @ qb)) / (np.linalg.norm(qa) * np.linalg.norm(qb))
            ang = max(ang, 2 * math.acos(min(1., cosine)) / dt)
        tch = robot_on(r1, PARTS); fs = [k for k, x in final_state(r1, sp, released_at).items() if not x["ok"]]
        if tch or fs or r1.get("vacuum") or r1.get("attached") or lin > TOL["still_lin_mps"] + .0001 or ang > TOL["still_ang_rps"] + .001:
            hold = False; bad = {"t": r1["t"], "contacts": tch, "not_met": fs, "lin_mps": round(lin, 4), "ang_rps": round(ang, 4)}; break
    preds["released_and_still_1s"] = {"ok": bool(hold), "window_s": round(span, 3), "first_violation": bad}
    floor = []
    for name in PARTS:
        f = [r["contacts"].get("|".join(sorted(("floor", name))), {}).get("N", 0.) for r in trace]
        if np.max(np.median(np.lib.stride_tricks.sliding_window_view(f, 3), axis=-1)) > TOL["floor_contact_N"] + N_PAD:
            floor.append(name)
    preds["nothing_dropped"] = {"ok": not floor, "parts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": set(parts) == set(PARTS) and all(not x["kinematic"] and not x["gravity_disabled"] and x.get("rigid_body_enabled", True) for x in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": parts, "joints": joints}
    success = bool(all(p["ok"] for p in preds.values()))
    conds = [lambda r: r["old_septum_peeled"] and not r["collar_residue"] and not r["septum_nut_on"] and not r["ring_nut_on"] and out_of_well(r, sp, "septum_nut") and out_of_well(r, sp, "ring_nut") and septum_in_bin(r, sp)["ok"],
             lambda r: r["t"] in safe_releases and r["ferrule_free"] and not r["glass_cracked"]
                       and r["t"] < old_overload and liner_in_beaker(r, sp)["ok"],
             lambda r: r["t"] < new_overload and not r["rim_chipped"] and liner_home(r, sp)["ok"],
             lambda r: r["slit_backed"] and not r["septum_lip_split"] and not r["ring_thread_rolled"] and nut_tight(r, sp, "ring_nut", released_at)["ok"] and septum_seated(r, sp)["ok"] and nut_tight(r, sp, "septum_nut", released_at)["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    preds["service_order"] = {"ok": t_prev is not None}
    success = success and t_prev is not None
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
