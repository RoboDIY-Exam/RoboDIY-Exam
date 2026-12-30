"""Grade take-up strokes from the measured shaft, drum, gauge and latch."""
import json
import sys
from pathlib import Path

import numpy as np

TOL = {
    "zero_Nm": 0.05, "slip_deg": 5.0, "band_Nm": [0.78, 0.86],
    "keeper_overtravel_mm": 0.45,
    "drum_thrust_N": 16.0, "ear_N": 15.0, "lip_N": 13.0, "tab_side_N": 11.0, "force_window_s": 0.1,
    "rest_s": 1.0, "contact_N": 0.005, "still_mps": 0.01, "still_radps": 0.10,
    "notch_deg": 6.0, "ring_tolerance_deg": 0.5,
}
# Reading allowances are smaller than a scale mark or a service notch.
TORQUE_EPS = .001
SLIP_EPS = .05
RING_EPS = .05
FORCE_EPS = .01
TRAVEL_EPS = .005
MOVING_LINKS = {"shaft", "drum", "sleeve", "ring", "tab", "peg", "pointer", "needle"}
TESTER = MOVING_LINKS | {"stand", "guard", "adjuster_guard", "dial"}
STAGES = ["initial breakaway measured", "adjustment proved and locked", "done"]


def touching(row, surfaces, driving=False):
    # During a turn two equal jaw pushes can give a pure couple with zero net
    # force. Here F witnesses contact only. Damage uses the resolved pair loads.
    return any(
        surfaces.intersection(pair.split("|"))
        and ("tool:" in pair or "robot:" in pair)
        and (contact["F"] > 0 if driving else contact["N"] > TOL["contact_N"])
        for pair, contact in row["contacts"].items()
    )


def read_strokes(rows):
    """Each positive excursion begins at zero and ends when the bar unloads."""
    stroke = None
    previous = None
    zero = TOL["zero_Nm"] + TORQUE_EPS
    for row in rows:
        torque = row["torque_Nm"]
        if torque <= zero:
            # A reversal through zero also unloads the take-up stroke.
            if stroke and stroke["travel"] >= TOL["slip_deg"] - SLIP_EPS:
                yield dict(stroke, end=row["t"])
            stroke = None
            previous = row
            continue

        mode = "open" if row["released"] else "home" if row["locked"] else "between"
        if stroke is None:
            origin = row["relative_deg"]
            if previous is not None:
                fraction = (torque-zero)/(torque-previous["torque_Nm"])
                origin -= fraction * (origin-previous["relative_deg"])
            stroke = {
                "t": row["t"], "mode": mode, "reset": row["resets"], "ring": row["ring_deg"],
                "origin": origin, "travel": 0.0, "peak": 0.0, "needle": 0.0,
                "consistent": previous is not None,
            }
            last_angle = origin
            driven = 0.
        stroke["consistent"] &= (
            mode == stroke["mode"] and row["resets"] == stroke["reset"] and not row["peg_down"]
            and abs(row["ring_deg"] - stroke["ring"]) <= TOL["ring_tolerance_deg"] + RING_EPS
        )
        if touching(row, {"drum"}, driving=True):
            driven += row["relative_deg"] - last_angle
            stroke["travel"] = max(stroke["travel"], driven)
        last_angle = row["relative_deg"]
        stroke["peak"] = max(stroke["peak"], row.get("indicated_Nm", torque))
        stroke["needle"] = max(stroke["needle"], row["peak_Nm"])


def in_band(stroke):
    low, high = TOL["band_Nm"]
    low, high = low - TORQUE_EPS, high + TORQUE_EPS
    return low <= stroke["peak"] <= high and low <= stroke["needle"] <= high


def work_order(rows):
    strokes = list(read_strokes(rows))
    resets = {
        row["resets"]: row for previous, row in zip(rows, rows[1:])
        if row["resets"] > previous["resets"] and abs(row["torque_Nm"]) <= TOL["zero_Nm"] + TORQUE_EPS
    }
    tolerance = TOL["ring_tolerance_deg"]
    first = next((
        s for s in strokes if s["consistent"] and s["mode"] == "open"
        and abs(s["ring"]) <= tolerance + RING_EPS
    ), None)
    proved, locked, proofs = None, None, []
    if first is None:
        return first, proved, locked, proofs

    for previous, test in zip(strokes, strokes[1:]):
        reset = resets.get(test["reset"])
        if not (test["consistent"] and test["mode"] == "open" and in_band(test) and reset
                and max(first["end"], previous["end"]) <= reset["t"] < test["t"]
                and abs(test["ring"] - first["ring"]) >= tolerance - RING_EPS):
            continue
        seat = next((row for row in rows if row["t"] >= test["end"] and row["locked"]), None)
        if seat is None or abs(seat["ring_deg"] - test["ring"]) > TOL["notch_deg"] / 2 + tolerance + RING_EPS:
            continue
        if any(row["released"] and abs(row["ring_deg"] - test["ring"]) > tolerance + RING_EPS
               for row in rows if test["end"] <= row["t"] <= seat["t"]):
            continue
        proved, locked = test, seat
        if any(not row["locked"] for row in rows if row["t"] > seat["t"]):
            continue

        # A later measurement can use only a peg press after the preceding stroke
        # returned to zero. The two strokes must share an uninterrupted locking.
        previous_end = seat["t"]
        proofs = []
        for stroke in strokes:
            if stroke["t"] <= seat["t"] or stroke["mode"] != "home":
                continue
            reset = resets.get(stroke["reset"])
            if (stroke["consistent"] and reset and reset["locked"]
                    and previous_end <= reset["t"] < stroke["t"] and in_band(stroke)):
                proofs.append(stroke)
            else:
                proofs = []
            previous_end = stroke["end"]
        if len(proofs) >= 2:
            break
    return first, proved, locked, proofs


def adjuster_integrity(rows, window, wall_limit=9.):
    """Reconstruct overloads independently, keeping each wall's identity."""
    required = {"pocket_wall_N", "ring_jammed", "keeper_overtravel_mm", "keeper_stripped"}
    if any(not required.issubset(r) or len(r["pocket_wall_N"]) != 4 for r in rows):
        missing = {"ok": False, "reason": "Incomplete adjuster service record"}
        return missing, missing
    samples = np.array([r["pocket_wall_N"]+[r["keeper_overtravel_mm"]] for r in rows])
    values = np.median(np.lib.stride_tricks.sliding_window_view(samples, window, axis=0), axis=-1)
    def check(data, limit, flag, unit):
        crossings = np.argwhere(data > limit)
        first = None
        if len(crossings):
            tick, wall = map(int, crossings[0])
            first = {"t": rows[tick+window-1]["t"], "median_"+unit: float(data[tick,wall])}
            if data.shape[1] == 4:
                first["wall"] = wall
        return {"ok": bool(np.isfinite(data).all() and first is None and not any(r[flag] for r in rows)),
                "first_overload": first, "worst_median_"+unit: round(float(data.max()), 5)}
    return (check(values[:,:4], wall_limit+FORCE_EPS, "ring_jammed", "N"),
            check(values[:,4:], TOL["keeper_overtravel_mm"]+TRAVEL_EPS, "keeper_stripped", "mm"))


def verify(ep_dir):
    ep = Path(ep_dir)
    with (ep / "trace.jsonl").open() as stream:
        rows = [json.loads(line) for line in stream if line.strip()]
    if len(rows) < 3:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(rows)}},
                "stages": [{"name": s, "ok": False, "t": None} for s in STAGES], "tolerances": TOL}

    # The as-built ratings are private record metadata. An older fixture
    # record cannot certify these service checks.
    spec_path = ep / "scene_spec.json"
    spec = json.loads(spec_path.read_text()) if spec_path.is_file() else {}
    ratings = (("insert_rating_N", 6.3, 11.7), ("fork_rating_mm", .42, .78))
    if not all(isinstance(spec.get(k), (int,float)) and low <= spec[k] <= high for k,low,high in ratings):
        return {"success": False, "predicates": {"service_ratings": {"ok": False,
                "reason": "Missing or invalid as-built liner or fork rating"}},
                "stages": [{"name": s, "ok": False, "t": None} for s in STAGES], "tolerances": TOL}

    first, proved, locked, proofs = work_order(rows)
    end = rows[-1]["t"]
    tail = [row for row in rows if row["t"] >= end - TOL["rest_s"] - .0001]
    span = end - tail[0]["t"]
    resting = span >= TOL["rest_s"] - 1/30 - .0001 and all(
        row["locked"] and abs(row["torque_Nm"]) <= TOL["zero_Nm"] + TORQUE_EPS
        and not row.get("vacuum") and not row.get("attached") and not touching(row, TESTER)
        and all(np.linalg.norm(part["linvel"]) <= TOL["still_mps"] + .001
                and np.linalg.norm(part["angvel"]) <= TOL["still_radps"] + .01 for part in row["parts"].values())
        for row in tail
    )

    # Preserve dog identity across the entire median window.
    forces = np.array([row["lip_N"] + [row["tab_side_N"], row["ear_N"], row["fork_overtravel_mm"], row.get("drum_thrust_N", np.nan)] for row in rows])
    window = round(TOL["force_window_s"] * 30)
    medians = np.median(np.lib.stride_tricks.sliding_window_view(forces, window, axis=0), axis=-1)
    worst_lip, worst_side = float(medians[:, :8].max()), float(medians[:, 8].max())

    first_overload = None
    crossings = np.argwhere(medians[:, :8] > TOL["lip_N"] + FORCE_EPS)
    if len(crossings):
        tick, dog = map(int, crossings[0])
        first_overload = {"t": rows[tick + window - 1]["t"], "dog": dog,
                          "median_N": float(medians[tick, dog])}

    first_side_overload = None
    side_crossings = np.flatnonzero(medians[:, 8] > TOL["tab_side_N"] + FORCE_EPS)
    if len(side_crossings):
        tick = side_crossings[0]
        first_side_overload = {"t": rows[tick + window - 1]["t"], "median_N": float(medians[tick, 8])}
    worst_ear, worst_fork = (float(medians[:, i].max()) for i in (9, 10))

    thrust = medians[:, 11]
    thrust_crossings = np.flatnonzero(thrust > TOL["drum_thrust_N"] + FORCE_EPS)
    first_thrust = None
    if len(thrust_crossings):
        tick = thrust_crossings[0]
        first_thrust = {"t": rows[tick + window - 1]["t"], "median_N": float(thrust[tick])}

    if not np.isfinite(thrust).all() or "thrust_washer_set" not in rows[-1]:
        thrust_check = {"ok": False, "reason": "Record lacks the drum thrust or washer state"}
    else:
        thrust_check = {"ok": first_thrust is None and not rows[-1]["thrust_washer_set"],
                        "first_overload": first_thrust, "worst_median_N": round(float(thrust.max()), 3)}

    # Use the as-built ratings, independently of the live damage switches.
    wall_limit = spec["insert_rating_N"]
    fork_limit = spec["fork_rating_mm"]
    pocket_check, keeper_check = adjuster_integrity(rows, window, wall_limit)
    pocket_check["rating_N"] = wall_limit

    audit = json.loads((ep / "audit.json").read_text())
    parts = audit.get("parts", {})
    intact = MOVING_LINKS.issubset(parts) and all(
        not part["kinematic"] and not part["gravity_disabled"] and part.get("rigid_body_enabled", True)
        for part in parts.values()
    ) and all(joint["declared"] and not (joint["kind"] == "suction" and joint["enabled"])
              for joint in audit.get("joints_referencing_parts", []))

    predicates = {
        "1_initial_stroke": {"ok": first is not None, "stroke": first},
        "2_adjusted_and_locked": {"ok": locked is not None, "stroke": proved,
                                  "locked_at": locked["t"] if locked else None,
                                  "notch_deg": locked["ring_deg"] if locked else None},
        "3_two_locked_proofs": {"ok": len(proofs) >= 2, "strokes": proofs},
        "4_final_rest": {"ok": bool(resting), "window_s": round(span, 4),
                         "max_abs_torque_Nm": max(abs(row["torque_Nm"]) for row in tail)},
        "5_dogs_intact": {"ok": worst_lip <= TOL["lip_N"] + FORCE_EPS,
                          "first_overload": first_overload, "worst_median_N": round(worst_lip, 3)},
        "6_tab_straight": {"ok": first_side_overload is None, "first_overload": first_side_overload,
                           "worst_median_N": round(worst_side, 3)},
        "7_lift_ear_intact": {"ok": worst_ear <= TOL["ear_N"] + FORCE_EPS and not rows[-1]["ear_folded"],
                               "worst_median_N": round(worst_ear, 3)},
        "8_reset_fork_elastic": {"ok": worst_fork <= fork_limit + TRAVEL_EPS and not rows[-1]["reset_fork_set"], "rating_mm": fork_limit,
                                 "worst_overtravel_mm": round(worst_fork, 5)},
        "9_thrust_washer_elastic": thrust_check,
        "10_pocket_walls_intact": pocket_check,
        "11_upper_keeper_intact": keeper_check,
        "physics_integrity": {"ok": intact},
    }
    success = all(p["ok"] for p in predicates.values())
    times = [first["end"] if first else None, locked["t"] if locked else None, end if success else None]
    return {"success": success, "predicates": predicates, "tolerances": TOL, "final_time_s": end,
            "stages": [{"name": name, "ok": t is not None, "t": t} for name, t in zip(STAGES, times)]}


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
