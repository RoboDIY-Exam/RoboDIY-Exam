"""Grade the machining work order from the 30 Hz metrology and contact record."""
import json
import math
import sys
from collections import deque
from pathlib import Path

STAGES = ["initial sweep", "opposing jaws adjusted", "runout certified", "done"]
TOL = {"tir_mm": 0.30, "sweep_deg": 360.0, "home_deg": 5.0, "rim_mm": 0.5,
       "load_N": [6.0, 12.0], "skirt_N": 21.0, "stylus_side_N": 5.0, "median_s": 0.1,
       "eye_lift_N": 12.0, "guide_outward_N": 4.0, "shield_axial_N": 14.0,
       "screw_resolution_deg": 2.0, "adjustment_mm": 0.04, "stop_deg": 0.5,
       "index_wiper_N": 1.5, "index_cap_N": 12.0,
       "hold_s": 1.0, "linear_mps": 0.01, "angular_rps": 0.10}


# Allow for reading and settling at the boundary of the work order.
PAD_ALLOWANCE_N = 0.05
ANGLE_ALLOWANCE_DEG = 0.05
LENGTH_ALLOWANCE_MM = 0.005
DAMAGE_ALLOWANCE_N = 0.005
SAMPLE_S = 1 / 30
TIME_ROUNDING_S = 0.00002


def pads_in_band(row):
    lo, hi = TOL["load_N"]
    return all(lo - PAD_ALLOWANCE_N <= f <= hi + PAD_ALLOWANCE_N for f in row["pad_N"])


def damage(rows, channels, names, limit, peak_key="peak_median_N"):
    """Record the end of the first complete overload window on each element."""
    first = []
    peak = 0.0
    for name, values in zip(names, zip(*channels)):
        tripped = False
        for i, triple in enumerate(zip(values, values[1:], values[2:]), start=2):
            load = sorted(triple)[1]
            peak = max(peak, load)
            if not tripped and load > limit + DAMAGE_ALLOWANCE_N:
                first.append({"part": name, "t": rows[i]["t"], "median_N": round(load, 4),
                              "limit_N": limit})
                tripped = True
    first.sort(key=lambda event: event["t"])
    return {"ok": not first, peak_key: round(peak, 3), "first_overloads": first}


def sweep(rows, limit=None):
    """A single continuous arc in unwrapped spindle angle. Pauses cost no coverage.
    Discard intervals containing lift-off or excess gauge variation."""
    low, high, amin, amax = (deque() for _ in range(4))
    left = 0
    for i, r in enumerate(rows):
        # Older records only preserve rounded forces. Either nonzero reading
        # demonstrates touch. No force magnitude is required for a sweep.
        contact = r["contacts"].get("cover|plunger", {})
        touching = r.get("bore_contact", contact.get("N", 0) > 0 or contact.get("F", 0) > 0)
        if ((limit is not None and not pads_in_band(r))
                or abs(r["arm_deg"]) > TOL["stop_deg"] + ANGLE_ALLOWANCE_DEG
                or not touching):
            for q in (low, high, amin, amax): q.clear()
            left = i + 1
            continue
        value, a = r["reading_mm"], r["index_deg"]
        for q, key, sign in [(low, value, 1), (high, value, -1), (amin, a, 1), (amax, a, -1)]:
            while q and sign * q[-1][1] >= sign * key: q.pop()
            q.append((i, key))
        while limit is not None and high[0][1] - low[0][1] > limit:
            left = min(low[0][0], high[0][0]) + 1
            for q in (low, high, amin, amax):
                while q and q[0][0] < left: q.popleft()
        if amax[0][1] - amin[0][1] >= TOL["sweep_deg"] - 0.5:
            return {"ok": True, "start_s": rows[left]["t"], "end_s": r["t"],
                    "range_mm": round(high[0][1] - low[0][1], 4),
                    "span_deg": round(amax[0][1] - amin[0][1], 3)}
    return {"ok": False}


def changed(row, angles, tol):
    return any(abs(a - b) > tol for a, b in zip(row["screw_deg"], angles))


def released(r):
    work = {"cover", "indicator_arm", "plunger", "spindle", "guard", *(f"pad{i}" for i in range(4)), *(f"screw{i}" for i in range(4))}
    work.update(f"index_{element}{i}" for element in ("wiper", "cap") for i in range(4))
    work.add("lift_eye")
    work.update(f"shield{i}" for i in range(4))
    work.update(f"guide{i}_{k}" for i in range(4) for k in range(4))
    return not r["attached"] and not r["vacuum"] and r.get("finger_contact_N", 0.0) <= 0.005 and not any(
        work.intersection(k.split("|")) and ("tool:" in k or "robot:" in k) and v["N"] > 0.005
        for k, v in r["contacts"].items())


def opposing_adjustments(rows):
    # Positive unwrapped screw travel eases a jaw. Allow the last digit of
    # the difference between two angles, each recorded to 0.001 degree.
    movement = 360 * TOL["adjustment_mm"]
    readback = 0.001001
    peak = list(rows[0]["screw_deg"])
    trough = peak.copy()
    trough_at = [0] * 4
    relief_start = peak.copy()
    direction = [0] * 4
    eased, advanced, relieved = set(), set(), set()
    sequence = True
    t_pair = None
    for tick, r in enumerate(rows):
        angles = r["screw_deg"]
        for i, angle in enumerate(angles):
            peak[i] = max(peak[i], angle)
            if angle <= trough[i]:
                trough[i] = angle
                trough_at[i] = tick
            if direction[i] != 1 and angle - trough[i] >= movement - readback:
                direction[i] = 1
                peak[i] = angle
                eased.add(i)
                relieved.discard(i)
                opposite = (i + 2) % 4
                # Easing began at the trough. The operator may have relieved
                # the opposite jaw while this stroke was still short of 0.04 mm.
                relief_start[opposite] = rows[trough_at[i]]["screw_deg"][opposite]
                for j in range(trough_at[i] + 1, tick):
                    other = rows[j]["screw_deg"][opposite]
                    relief_start[opposite] = min(relief_start[opposite], other)
                    if other - relief_start[opposite] >= movement - readback:
                        relieved.add(i)
        for i, angle in enumerate(angles):
            # The opposite may need fresh relief even if this screw continues
            # outwards without reversing. Count travel since relief was reset.
            relief_start[i] = min(relief_start[i], angle)
            if angle - relief_start[i] >= movement - readback:
                relieved.add((i + 2) % 4)
        for i, angle in enumerate(angles):
            threshold = movement - readback if i in relieved else movement + readback
            if direction[i] != -1 and peak[i] - angle >= threshold:
                direction[i] = -1
                trough[i] = angle
                trough_at[i] = tick
                sequence = sequence and i in relieved
                advanced.add(i)
                t_pair = r["t"]
    return eased, advanced, sequence, t_pair


def verify(ep_dir):
    ep = Path(ep_dir)
    rows = [json.loads(line) for line in (ep / "trace.jsonl").read_text().splitlines() if line.strip()]
    audit = json.loads((ep / "audit.json").read_text())
    if not rows:
        return {"success": False, "stages": [{"name": s, "ok": False, "t": None} for s in STAGES], "predicates": {"record": {"ok": False}}}
    spec = json.loads((ep / "scene_spec.json").read_text())
    resolution = TOL["screw_resolution_deg"] + ANGLE_ALLOWANCE_DEG
    first = next((i for i, r in enumerate(rows) if changed(r, rows[0]["screw_deg"], resolution)), len(rows))
    initial = sweep(rows[:first])
    last = rows[-1]
    after = 1 + next((i for i in reversed(range(len(rows))) if changed(rows[i], last["screw_deg"], resolution)), -1)
    eased, paired, sequence, t_pair = opposing_adjustments(rows)
    adjusted = bool(initial["ok"] and sequence and paired and t_pair is not None)
    cert = sweep(rows[after:], TOL["tir_mm"] + 0.001) if adjusted else {"ok": False}
    predicates = {"1_initial_revolution": initial,
           "2_opposing_jaw_adjustment": {"ok": adjusted, "eased": sorted(eased), "advanced": sorted(paired), "ease_first": sequence},
           "3_final_revolution": cert}
    final_start = last["t"] - TOL["hold_s"]
    # A row ends a recording interval. A row at the start of the hold
    # still contains contact from the interval before the operator let go.
    win = [r for r in rows if r["t"] > final_start + TIME_ROUNDING_S]
    ok_span = win[0]["t"] <= final_start + SAMPLE_S + TIME_ROUNDING_S
    predicates["4_park_and_home"] = {
        "ok": all(r.get("park_clear_mm", -math.inf) >= -LENGTH_ALLOWANCE_MM
                  and abs(r["arm_deg"] + 11.0) <= TOL["stop_deg"] + ANGLE_ALLOWANCE_DEG
                  and abs((r["index_deg"] + 180) % 360 - 180) <= TOL["home_deg"] + ANGLE_ALLOWANCE_DEG
                  for r in win),
        "arm_deg": last["arm_deg"], "index_deg": last["index_deg"], "clearance_mm": last.get("park_clear_mm")}
    predicates["3_4_witness_loads"] = {"ok": all(pads_in_band(r) for r in win), "final_N": last["pad_N"]}
    max_gap = max(abs(g) for r in rows for g in r["rim_gaps_mm"])
    predicates["2_4_against_faceplate"] = {"ok": max_gap <= TOL["rim_mm"] + LENGTH_ALLOWANCE_MM,
                                           "largest_rim_gap_mm": round(max_gap, 4)}
    predicates["4_released_one_second"] = {
        "ok": ok_span and all(released(r) and math.hypot(*r["parts"]["cover"]["linvel"]) <= TOL["linear_mps"]
                              and math.hypot(*r["parts"]["cover"]["angvel"]) <= TOL["angular_rps"] for r in win)}
    if all("land_N" in r for r in rows):
        predicates["skirt_intact"] = damage(rows, [r["land_N"] for r in rows],
                                            [f"jaw {i} land" for i in range(4)], TOL["skirt_N"])
    else:
        predicates["skirt_intact"] = {"ok": False, "reason": "missing inward skirt load measurements"}
    predicates["stylus_intact"] = damage(rows, [[r["stem_side_N"]] for r in rows], ["stylus"],
                                         TOL["stylus_side_N"], "peak_median_side_N")
    for field, name, parts in [
        ("index_wiper_N", "index_wipers_intact", [f"index {i} wiper" for i in range(4)]),
        ("index_cap_N", "index_caps_intact", [f"index {i} cap" for i in range(4)]),
        ("eye_lift_N", "lift_eye_intact", ["lift eye"]),
        ("guide_outward_N", "guides_intact", [f"jaw {i} guide {k}" for i in range(4) for k in range(4)]),
        ("shield_axial_N", "dust_shields_intact", [f"jaw {i} shield" for i in range(4)])]:
        if field in ("index_wiper_N", "index_cap_N") and any(field not in r for r in rows):
            predicates[name] = {"ok": False, "reason": "missing index-hole load measurements"}
            continue
        channels = [[r[field]] if field == "eye_lift_N" else r[field] for r in rows]
        predicates[name] = damage(rows, channels, parts, TOL[field])
    cover = audit.get("parts", {}).get("cover", {})
    predicates["physics_integrity"] = {"ok": bool(spec.get("task") == "centre-the-pump-cover" and cover and not cover["kinematic"]
          and not cover["gravity_disabled"] and cover.get("rigid_body_enabled", True)
          and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in audit.get("joints_referencing_parts", [])))}
    success = all(p["ok"] for p in predicates.values())
    times = [initial.get("end_s"), t_pair if adjusted else None, cert.get("end_s"), last["t"] if success else None]
    return {"success": success, "predicates": predicates, "stages": [{"name": s, "ok": t is not None, "t": t} for s, t in zip(STAGES, times)],
            "tolerances": TOL, "final_time_s": last["t"]}

if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
