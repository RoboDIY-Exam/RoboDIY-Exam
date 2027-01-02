"""Grade the rack keeper, the pan and each of six independently supported baked goods."""
import json
import math
import sys
from pathlib import Path
from statistics import median

CAKES = tuple(f"muffin{i}" for i in range(6))
STAGES = ["keeper clear", "pan on door", "first muffin cooling", "six muffins cooling", "done"]
TOL = {"back_out_mm": 5., "front_on_mm": 0., "tray_height_mm": 3., "tilt_deg": 5.,
       "crown_margin_m": .032, "foot_height_m": .003, "rim_N": 25., "crust_N_range": [15.4, 28.6], "pad_load_N": 4., "scuff_mm": 8.,
       "lip_Nm": .120, "foot_split_deg_range": [3.5, 6.5], "play_deg_range": [2., 15.], "reverse_fold_deg_range": [4.5, 7.],
       "peel_beyond_play_deg_range": [7., 21.], "foot_clear_mm": 8., "touch_N": .5, "lin_mps": .01, "ang_radps": .1, "hold_s": 1.}


# The stated dimensions describe the target. Allow half a millimetre for
# registration and a fifth of a degree for estimating a surface normal.
POSITION_MM = .5
SLIP_ALLOWANCE_MM = .1  # Same relative-motion allowance as the permanent mark.
ANGLE_DEG = .2
FRAME_S = 1 / 30
TIME_EPS = .00002


def supported(r, prev, pair):
    # A resting body can miss one contact report while the solver settles.
    if r["contacts"].get(pair, {}).get("N", 0.) > 0.:
        return True
    return (0. < r["t"] - prev["t"] <= FRAME_S + TIME_EPS
            and prev["contacts"].get(pair, {}).get("N", 0.) > 0.)


def on_door(r, prev):
    return (r["back_out_mm"] >= TOL["back_out_mm"] - POSITION_MM
            and r["front_on_mm"] >= TOL["front_on_mm"] - POSITION_MM
            and abs(r["tray_up_mm"]) <= TOL["tray_height_mm"] + POSITION_MM
            and r["tray_tilt_deg"] <= TOL["tilt_deg"] + ANGLE_DEG
            and supported(r, prev, "oven door|tray"))


def cooling(r, prev, name, rack):
    state = r["parts"][name]
    x, y, z = state["pos"]
    _, qx, qy, _ = state["quat_wxyz"]
    rx, ry = rack["center_xy"]
    w, h = rack["size_xy"]
    pair = "cooling rack|" + name
    margin = TOL["crown_margin_m"] - POSITION_MM / 1000
    return (abs(x-rx) <= w/2-margin and abs(y-ry) <= h/2-margin
            and abs(z-rack["top_z"]) <= TOL["foot_height_m"] + POSITION_MM / 1000
            and 1-2*(qx*qx+qy*qy) >= math.cos(math.radians(TOL["tilt_deg"] + ANGLE_DEG))
            and supported(r, prev, pair))


def running_medians(values):
    # Start unloaded, just as the live strain marks do.
    return map(median, zip([0., 0.] + values, [0.] + values, values))


def peak_median(values):
    return max(running_medians(values), default=0.)


def verify(ep_dir):
    ep = Path(ep_dir)
    rows = [json.loads(l) for l in (ep/"trace.jsonl").read_text().splitlines() if l.strip()]
    audit_file = ep/"audit.json"
    audit = json.loads(audit_file.read_text()) if audit_file.is_file() else {}
    spec = json.loads((ep/"scene_spec.json").read_text())
    if not rows or any(k not in rows[-1] for k in ("free_muffins", "direct_load_N", "lip_moment_Nm", "seated_wind_deg", "reverse_fold_deg", "pad_slip_mm")):
        return {"success": False, "predicates": {"service_record": {"ok": False}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    rack = spec["cooling"]
    final = rows[-1]
    def loads(name):
        return [r["direct_load_N"].get(name, 0.) for r in rows]
    # Recompute from the independent force history, also for older records.
    rim = list(running_medians(loads("tray")))
    peak = max(rim)
    peak_t = rows[rim.index(peak)]["t"]
    first_over = next((r["t"] for r, load in zip(rows, rim) if load > TOL["rim_N"]), None)
    crown_peaks = {name: peak_median(loads(name)) for name in CAKES}
    crush_fraction = max(crown_peaks[name] / cup["dent_N"] for name, cup in zip(CAKES, spec["cups"]))
    scuff = max(peak_median([r["pad_slip_mm"].get(name, 0.) for r in rows]) for name in CAKES)
    lip = peak_median([r["lip_moment_Nm"] for r in rows])
    wind = {name: peak_median([r["seated_wind_deg"].get(name, 0.) for r in rows]) for name in CAKES}
    wind_fraction = max(wind[name]/cup["split_deg"] for name, cup in zip(CAKES, spec["cups"]))
    reverse = {name: peak_median([r["reverse_fold_deg"].get(name, 0.) for r in rows]) for name in CAKES}
    reverse_fraction = max(reverse[name]/cup["tear_deg"] for name, cup in zip(CAKES, spec["cups"]))
    burn = peak_median([r["bare_tray_N"] for r in rows])
    drop_pairs = {k for r in rows for k in r["contacts"]
                  if set(k.split("|")).intersection(("floor", "counter"))
                  and set(k.split("|")).intersection(("tray", *CAKES))}
    fall = max((peak_median([r["contacts"].get(k, {}).get("N", 0.) for r in rows])
                for k in drop_pairs), default=0.)
    def count(r, prev):
        return sum(cooling(r, prev, name, rack) for name in r["free_muffins"])
    prev = rows[-2] if len(rows) > 1 else final
    final_count = count(final, prev)
    damages = sorted({n for r in rows for n in r["damaged"]})
    parts = audit.get("parts", {})
    joints = audit.get("joints_referencing_parts", [])
    predicates = {
        "keeper_clear": {"ok": final["keeper_open"]},
        "pan_on_door": {"ok": on_door(final, prev), "back_out_mm": final["back_out_mm"]},
        "muffins_on_rack": {"ok": final_count == 6, "count": final_count},
        "handle_lip_intact": {"ok": lip <= TOL["lip_Nm"], "peak_median_Nm": round(lip, 6)},
        "reverse_folds_intact": {"ok": reverse_fraction <= 1., "peak_fraction": round(reverse_fraction, 5),
                                 "per_cup_deg": reverse},
        "paper_feet_intact": {"ok": wind_fraction <= 1., "peak_median_deg": round(max(wind.values()), 4),
                              "peak_fraction": round(wind_fraction, 5), "per_cup_deg": wind},
        "no_permanent_damage": {"ok": not damages, "damaged": damages},
        "rim_intact": {"ok": peak <= TOL["rim_N"], "peak_median_N": round(peak, 3),
                       "peak_t": peak_t, "first_over_t": first_over},
        "crust_intact": {"ok": crush_fraction <= 1., "peak_median_N": round(max(crown_peaks.values()), 3),
                         "peak_fraction": round(crush_fraction, 5), "per_crown_N": crown_peaks},
        "skin_intact": {"ok": scuff <= TOL["scuff_mm"] + SLIP_ALLOWANCE_MM, "peak_median_mm": round(scuff, 3)},
        "hot_pan": {"ok": burn < TOL["touch_N"], "peak_median_N": round(burn, 3)},
        "nothing_dropped": {"ok": fall < TOL["touch_N"], "peak_median_N": round(fall, 3)},
        "physics_integrity": {"ok": set(parts) >= {"tray", "keeper", *CAKES}
            and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True)
                    for v in parts.values())
            and all(j["declared"] and (j["kind"] != "suction" or not j["enabled"]) for j in joints)}
    }
    # Use elapsed time. A sampled hold may start between two records.
    start = next(i for i, r in enumerate(rows) if r["t"] >= final["t"] - TOL["hold_s"] - TIME_EPS)
    hold_start = None
    for i in range(start, len(rows)):
        r, prev = rows[i], rows[max(0, i-1)]
        if r["t"] - prev["t"] > FRAME_S + TIME_EPS:
            hold_start = None
        history = rows[max(0, i-2):i+1]
        if (on_door(r, prev) and count(r, prev) == 6 and not r.get("attached") and not r["vacuum"]
                and all(median(h["direct_load_N"].get(name, 0.) for h in history) < TOL["touch_N"] and
                        math.hypot(*r["parts"][name]["linvel"]) <= TOL["lin_mps"] + .0001 and
                        math.hypot(*r["parts"][name]["angvel"]) <= TOL["ang_radps"] + .001
                        for name in ("tray", *CAKES))):
            if hold_start is None:
                hold_start = r["t"]
        else:
            hold_start = None
    predicates["released_and_still"] = {"ok": hold_start is not None and
                                        final["t"] - hold_start >= TOL["hold_s"] - FRAME_S - TIME_EPS}
    # Two steps may coincide at the resolution of the episode clock.
    stages = []
    index = 0
    for name, test in zip(STAGES, (lambda r, prev: r["keeper_open"], on_door,
                                   lambda r, prev: count(r, prev) >= 1, lambda r, prev: count(r, prev) == 6)):
        while index < len(rows) and not test(rows[index], rows[max(0, index-1)]):
            index += 1
        stages.append({"name": name, "ok": index < len(rows), "t": rows[index]["t"] if index < len(rows) else None})
    landing = stages[1]["t"]
    events = json.loads((ep/"events.json").read_text())
    first_release = next((e["t"] for e in events if e["kind"] == "base_peeled"), None)
    predicates["work_order"] = {"ok": landing is not None and first_release is not None and first_release + TIME_EPS >= landing}
    success = all(p["ok"] for p in predicates.values()) and all(s["ok"] for s in stages)
    stages.append({"name": "done", "ok": success, "t": final["t"] if success else None})
    # Keep the diagnostic timeline separate from the independently graded loads.
    return {"success": success, "predicates": predicates, "stages": stages, "tolerances": TOL,
            "final_time_s": final["t"], "limit_crossings": [e for e in events if e["kind"] == "limit_crossing"]}


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
