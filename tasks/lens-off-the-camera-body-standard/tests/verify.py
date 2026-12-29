#!/usr/bin/env python3
"""Grade the recorded camera service, including physical stages completed after damage."""
import json
from bisect import bisect_right
import math
import sys
from pathlib import Path

import numpy as np

# Nominal service limits. Margins cover contact and pose measurement precision.
TOL = {"pad_r_mm": 8., "pad_up_mm": 3., "tilt_deg": 10., "button_max_N": 25.,
       "force_window_s": .1, "hold_s": 1., "still_mm": 1., "still_deg": 1.,
       "touch_N": .5, "floor_contact_N": .5, "button_up_mm": .5}
MM_MARGIN, DEG_MARGIN, LOAD_MARGIN = .15, .2, 1.001
STAGES = ["old lens on the pad", "old screen in its case", "new screen flat", "bail secured", "new lens locked", "test passed", "done"]


TOL.update(face_N=.5, mirror_N=.5, shear_Nm=3., case_r_mm=6., case_z_mm=2.,
           seat_r_mm=2.5, seat_z_mm=1., seat_angle_deg=4., lock_deg=59.)


def hand_load(row, name):
    # New records distinguish opposite jaws. Older records have the pair net.
    loads = row.get("protected_N", {})
    if name in loads:
        return loads[name]
    return sum(v["N"] for k, v in row["contacts"].items()
               if name in k.split("|") and any(b.startswith(("robot:", "tool:")) for b in k.split("|")))


def on_pad(row):
    return (row.get("pad_r_mm", math.inf) <= TOL["pad_r_mm"] + MM_MARGIN and
            abs(row.get("pad_up_mm", math.inf)) <= TOL["pad_up_mm"] + MM_MARGIN and
            row.get("lens_tilt_deg", math.inf) <= TOL["tilt_deg"] + DEG_MARGIN)


def medians(values):
    return np.median(np.lib.stride_tricks.sliding_window_view(values, 3), axis=1)


def load_result(trace, values, limit, field, unit):
    loads = medians(values)
    hits = np.flatnonzero(loads > limit * LOAD_MARGIN)
    first = None
    if hits.size:
        i = int(hits[0])
        first = {"t": trace[i+2]["t"], "value": round(float(loads[i]), 5), "unit": unit}
    return {"ok": first is None, field: round(float(loads.max()), 5), "limit": limit,
            "first_overload": first}


def angle_between(q, ref):
    # Normalization and the absolute dot handle rounded poses and either quaternion sign.
    q, ref = np.asarray(q), np.asarray(ref)
    cosine = abs(float(q @ ref)) / (np.linalg.norm(q) * np.linalg.norm(ref))
    return math.degrees(2 * math.acos(min(1., cosine)))


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 3:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["lens_on_pad"] = {"ok": on_pad(last), "pad_r_mm": last.get("pad_r_mm"), "pad_up_mm": last.get("pad_up_mm"),
                            "tilt_deg": last.get("lens_tilt_deg")}
    final["button_not_forced"] = load_result(trace, [hand_load(r, "button") for r in trace],
                                           TOL["button_max_N"], "peak_median_push_N", "N")
    tf = last["t"]
    # Include the sample at or just before the start of the final second.
    times = [r["t"] for r in trace]
    start = max(0, bisect_right(times, tf - TOL["hold_s"] + 1e-5) - 1)
    win = trace[start:]
    span = tf - win[0]["t"]
    reference_pose = last["parts"]["lens"]
    bad = None
    for r in win:
        pose = r["parts"]["lens"]
        drift = 1000 * np.linalg.norm(np.subtract(pose["pos"], reference_pose["pos"]))
        rotation = angle_between(pose["quat_wxyz"], reference_pose["quat_wxyz"])
        if not on_pad(r) or drift > TOL["still_mm"] + MM_MARGIN or rotation > TOL["still_deg"] + DEG_MARGIN:
            bad = {"t": r["t"], "distance_mm": round(float(drift), 4), "angle_deg": round(rotation, 4)}
            break
    # Contact rows describe the interval ending at their timestamp.
    samples = [hand_load(r, "lens") for r in win[1:]]
    touch = float(medians(samples).max()) if len(samples) >= 3 else math.inf
    continuous = all(0 < b["t"] - a["t"] <= 1/30 + 1e-5 for a, b in zip(win, win[1:]))
    final["released_and_still_1s"] = {
        "ok": span >= TOL["hold_s"] - 1e-5 and continuous and bad is None and touch <= TOL["touch_N"] * LOAD_MARGIN,
        "window_s": round(span, 5), "peak_touch_N": round(touch, 5), "first_violation": bad}
    floor = [sum(v["N"] for k, v in r["contacts"].items()
                 if "lens" in k.split("|") and {"floor", "bench"}.intersection(k.split("|"))) for r in trace]
    final["nothing_dropped"] = load_result(trace, floor, TOL["floor_contact_N"], "peak_median_N", "N")
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    for name in ("old_screen","new_screen","mirror"):
        loads = [r.get("protected_N", {}).get(name, math.inf) for r in trace]
        limit = TOL["mirror_N" if name == "mirror" else "face_N"]
        final[name+"_intact"] = load_result(trace, loads, limit, "peak_median_N", "N")
    final["bayonet_intact"] = load_result(trace, [r.get("twist_Nm", math.inf) for r in trace],
                                         TOL["shear_Nm"], "peak_median_Nm", "N·m")
    shutter = medians([r.get("shutter_N", 0.) for r in trace])
    pressed = next((i for i,r in enumerate(trace) if r.get("full_press", True)), None)
    final["shutter_intact"] = {"ok": pressed is None, "peak_median_N": round(float(shutter.max()), 5),
                              "first_overload": None if pressed is None else
                              {"t": trace[pressed]["t"], "value": round(float(shutter[max(0,pressed-2)]), 5), "unit": "N"}}
    for damage, measurement, limit, unit in (("dished", "keeper_axial_N", 16., "N"),
                                              ("bent", "keeper_flex_deg", 11., "deg")):
        result = load_result(trace, [r.get(measurement, math.inf) for r in trace], limit, "peak_median", unit)
        result["ok"] &= not any(r.get("keeper_"+damage, True) for r in trace)
        result["measurement"] = measurement
        final["keeper_"+damage+"_avoided"] = result
    stages = []
    cursor = 0
    def seek(condition):
        nonlocal cursor
        while cursor < len(trace):
            if condition(trace[cursor]):
                return trace[cursor]["t"]
            cursor += 1
        return None
    def stage(name, condition):
        stamp=seek(condition)
        stages.append({"name":name,"ok":stamp is not None,"t":stamp})

    stage(STAGES[0],on_pad)
    seek(lambda r:r.get("old_exit",False))
    stage(STAGES[1],lambda r:r.get("old_cased",False))
    seek(lambda r:r.get("new_entry",False))
    stage(STAGES[2],lambda r:r.get("new_flat",False) and r.get("bail_open",False))
    stage(STAGES[3],lambda r:r.get("new_flat",False) and r.get("bail_closed",False)
          and r.get("keeper_latched",False) and r.get("keeper_clear",False))
    stage(STAGES[4],lambda r:r.get("locked",False) and r.get("button_mm",3.) <= TOL["button_up_mm"] + .025)
    stage(STAGES[5],lambda r:r.get("test_lamp",False))
    final["ordered_service"]={"ok":all(s["ok"] for s in stages)}
    final["service_at_finish"]={"ok":all(last.get(k,False) for k in
                                         ("old_cased","new_flat","bail_closed","keeper_latched","keeper_clear","locked","test_lamp"))
                                    and last.get("button_mm",3.) <= TOL["button_up_mm"] + .025}
    success=all(p["ok"] for p in final.values())
    stages.append({"name":"done","ok":success,"t":tf if success else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
