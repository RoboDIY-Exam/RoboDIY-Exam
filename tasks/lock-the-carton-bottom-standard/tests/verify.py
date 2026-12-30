"""Grade the folding sequence, the two local proofs and the loaded bottom."""
from collections import deque
import json
import math
from pathlib import Path
import statistics
import sys

import numpy as np


STAGES = ("flaps folded in order", "tongue tucked", "both corners proved", "done")
TOL = {"fold_deg": 5., "engagement_mm": 2., "seat_above_mm": 3., "corner_mm": 1.5,
       "opening_s": .5, "proof_N": [4., 5.], "proof_s": .5, "proof_radius_mm": 6.,
       "load_kg": .55, "hold_s": 2., "tilt_deg": 5., "motion_mm": 1., "support_N": 4.8,
       "shoulder_N": 9., "pinned_cut_N": 8., "damage_window_s": .1}
# Pre-inspection records have the same raw geometry but no frame-lamp calibration.
DEFAULT_GAUGE = {"overlap_min_mm": 1.85, "height_min_mm": -.10, "height_max_mm": 3.15,
                 "drop_max_mm": 1.65, "opening_s": .52}
SIDES = ("n", "p")
DUST = ("dust_n", "dust_p")
BOARD = {"receiver", "final", *DUST, "lip_n", "lip_p", "wing_n", "wing_p"}
OBSTACLES = {"frame", "floor", "bench"}
FLAT = TOL["fold_deg"] + .2
DT = 1./30.
BOX_CORNERS = np.array([(x, y, z) for x in (-.0375, .0375) for y in (-.030, .030)
                        for z in (0., .050)])
SLEEVE = np.array([.056, .042, .079])


def metal(name):
    return name.startswith(("robot:", "tool:"))


def box_pose(row, spec):
    product = row["parts"]["product"]
    w, x, y, z = product["quat_wxyz"]
    rot = np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                    [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                    [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])
    corners = (BOX_CORNERS @ rot.T) + (np.array(product["pos"]) - spec["origin"])
    return corners, rot[2, 2]


def faults(row, i, gauge):
    """A positive height is on the inside face of this lip. Drop is downward."""
    overlap = row["lip_overlap_mm"][i]
    height = row["wing_above_lip_mm"][i]
    drop = row["corner_drop_mm"][i]
    failed = {}
    if overlap < gauge["overlap_min_mm"]:
        failed["overlap_mm"] = {"reading": overlap, "minimum": TOL["engagement_mm"]}
    if not gauge["height_min_mm"] <= height <= gauge["height_max_mm"]:
        failed["height_above_lip_mm"] = {"reading": height, "range": [0., TOL["seat_above_mm"]]}
    if drop > gauge["drop_max_mm"]:
        failed["corner_drop_mm"] = {"reading": drop, "maximum": TOL["corner_mm"]}
    return failed


def verify(ep_dir):
    path = Path(ep_dir)
    spec = json.loads((path/"scene_spec.json").read_text())
    gauge = spec.get("inspection", DEFAULT_GAUGE)
    seed_ok = type(spec.get("seed")) is int and spec.get("task") == "lock-the-carton-bottom"
    for filename in ("task_meta.json", "final.json"):
        if (path/filename).is_file():
            seed_ok &= json.loads((path/filename).read_text()).get("seed", spec["seed"]) == spec["seed"]
    audit = json.loads((path/"audit.json").read_text()) if (path/"audit.json").exists() else {}
    folded = {}
    fold_time = relaxed = springy = supported_edge = aligned = tucked = None
    sag_difference = deque(maxlen=3)
    lower_edges = ()
    first_load = tail = last_reset = None
    last_bad_gauge = None
    gauges_ok = False
    loaded_contact_clear = True
    proved = [None, None]
    starts = [None, None]
    open_since = [None, None]
    confirms = [False, False]
    window = deque(maxlen=3)
    peaks = [0., 0.]
    settled = deque()
    row = {}
    with (path/"trace.jsonl").open() as trace:
        for line in trace:
            if not line.strip():
                continue
            row = json.loads(line)
            t = row["t"]
            angles = row["flap_deg"]
            if fold_time is None:
                if angles["final"] <= FLAT:
                    folded.clear()
                elif not folded:
                    if angles["receiver"] <= FLAT and min(angles[n] for n in DUST) > FLAT:
                        folded["receiver"] = t
                else:
                    for n in DUST:
                        if angles[n] <= FLAT:
                            folded.setdefault(n, t)
                    if len(folded) == 3:
                        fold_time = t

            pairs = {tuple(k.split("|")): v["N"] for k, v in row["contacts"].items() if v.get("N", 0.) > .02}
            touched = {b if metal(a) else a for a, b in pairs if metal(a) or metal(b)}
            on_board = bool(touched & BOARD)
            if fold_time is not None and not on_board and min(angles[n] for n in DUST) >= 4.8:
                if relaxed is None:
                    relaxed = t
                if supported_edge is None and max(row["wing_above_lip_mm"]) <= .15:
                    # Use the latest free inspection. A single bouncing edge
                    # should not outweigh the sag seen as the flaps settle.
                    sag_difference.append(angles["dust_n"] - angles["dust_p"])
                    difference = statistics.median(sag_difference)
                    if abs(difference) <= .2:
                        springy, lower_edges = None, DUST
                    else:
                        springy = DUST[0] if difference > 0 else DUST[1]
                        lower_edges = (springy,)
            else:
                sag_difference.clear()
            if lower_edges and aligned is None and max(row["wing_above_lip_mm"]) <= .15:
                if supported_edge is None:
                    for edge in lower_edges:
                        if edge in touched and abs(angles[edge]) <= FLAT:
                            springy, supported_edge = edge, t
                            break
                if supported_edge is not None and max(abs(angles[n]) for n in DUST) <= FLAT:
                    aligned = t

            failed = [faults(row, i, gauge) for i in range(2)]
            seated = all(not (f.keys() - {"corner_drop_mm"}) for f in failed)
            if aligned is not None and tucked is None and seated and angles["final"] <= FLAT:
                tucked = t

            window.append((row["shoulder_cross_N"], row["pinned_cut_N"]))
            if len(window) == 3:
                for j in range(2):
                    peaks[j] = max(peaks[j], *(statistics.median(side) for side in zip(*(v[j] for v in window))))

            corners, vertical = box_pose(row, spec)
            lo, hi = corners.min(axis=0), corners.max(axis=0)
            empty = (any(lo[:2] >= SLEEVE[:2]-.0002) or any(hi[:2] <= -SLEEVE[:2]+.0002)
                     or lo[2] >= SLEEVE[2]-.0002 or hi[2] <= 0.)
            bearing = any("product" in pair and BOARD.intersection(pair) for pair in pairs)
            if empty and not bearing:
                first_load = None
                loaded_contact_clear = True
            if bearing:
                if first_load is None:
                    first_load = t
                loaded_contact_clear &= not on_board

            # A sustained opening at either corner cancels both proofs. The two
            # timers are independent so a near-side bounce cannot extend a far-side one.
            opened = []
            for i in range(2):
                if tucked is None or not failed[i]:
                    open_since[i] = None
                    confirms[i] = False
                else:
                    if open_since[i] is None:
                        open_since[i] = t
                    if not confirms[i] and t-open_since[i] >= gauge["opening_s"]:
                        confirms[i] = True
                        opened.append({"side": ("near", "far")[i], "since_s": open_since[i],
                                       "limits_crossed": failed[i]})
            if opened and any(p is not None for p in proved):
                last_reset = {"time_s": t, "corners": opened, "box_bearing": bearing,
                              "cancelled_proof_times_s": proved[:]}
                proved = [None, None]
                starts = [None, None]

            for i, side in enumerate(SIDES):
                wing = "wing_"+side
                lip = "lip_"+side
                local = row["proof_N"][i]
                # Multiple contact patches of the same hand may bear on one dot.
                hands = {name.split(":")[1].startswith("L.") for pair in pairs if wing in pair
                         for name in pair if metal(name)}
                isolated = (touched & (BOARD | {"product"}) == {wing} and len(hands) == 1
                            and (lip, wing) in pairs and row.get("off_dot_N", (0., 0.))[i] <= .10)
                if (tucked is not None and empty and first_load is None and not any(failed)
                    and isolated and 3.9 <= local <= 5.1):
                    if starts[i] is None:
                        starts[i] = t-DT
                    if proved[i] is None and t-starts[i] >= TOL["proof_s"]-DT-1e-5:
                        proved[i] = t
                else:
                    starts[i] = None

            external = any(("product" in pair and not BOARD.intersection(pair))
                           or (BOARD.intersection(pair) and OBSTACLES.intersection(pair)) for pair in pairs)
            released = (all(v is not None for v in proved) and bearing and loaded_contact_clear
                      and not (touched & (BOARD | {"product"})) and not external
                      and all(lo[:2] >= -SLEEVE[:2]-.0003) and all(hi[:2] <= SLEEVE[:2]+.0003)
                      and hi[2] <= SLEEVE[2]+.0003 and vertical >= math.cos(math.radians(TOL["tilt_deg"]+.35)))
            gauges_ok = (row["box_reaction_N"] >= TOL["support_N"]-.1 and not any(failed)
                         and min(row["corner_drop_mm"]) >= -gauge["drop_max_mm"])
            # Bridge one interior gauge dropout in a dwell. Real contacts and
            # box motion still count on that row; both ends must read good.
            isolated = tail is not None and (last_bad_gauge is None or t-last_bad_gauge > TOL["hold_s"])
            if released and (gauges_ok or isolated):
                if tail is None:
                    tail = t-DT
                if not gauges_ok:
                    last_bad_gauge = t
                settled.append((t, corners))
                while settled and settled[0][0] <= t-TOL["hold_s"]+1e-5:
                    settled.popleft()
            else:
                tail = None
                last_bad_gauge = None
                settled.clear()

    t = row.get("t", 0.)
    # Inspect the final dwell itself. A jittery one-frame velocity estimate cannot
    # reject a stationary box. Track all the corners so rotation also counts.
    drift = None
    if settled:
        points = np.stack([v for _, v in settled])
        drift = float(np.linalg.norm(points-points[-1], axis=2).max()*1000.)
    proof_time = max(proved) if all(v is not None for v in proved) else None
    parts = audit.get("parts", {})
    joints = audit.get("joints_referencing_parts", [])
    preds = {"fold_order": {"ok": fold_time is not None, "first_folds_s": folded},
             "dust_edges_reset": {"ok": aligned is not None, "pressure_eased_s": relaxed, "springier_edge": springy,
                                  "edge_supported_s": supported_edge, "edges_in_outline_s": aligned},
             "tuck": {"ok": tucked is not None, "t": tucked},
             "both_local_proofs": {"ok": proof_time is not None, "proof_times_s": proved, "last_reset": last_reset},
             "loaded_and_released": {"ok": tail is not None and gauges_ok and t-tail >= TOL["hold_s"]-DT-1e-5
                                           and drift <= TOL["motion_mm"]+.2,
                                     "tools_clear_after_loading": loaded_contact_clear,
                                     "duration_s": round(t-tail, 3) if tail is not None else 0.,
                                     "final_drift_mm": None if drift is None else round(drift, 3),
                                     "first_box_contact_s": first_load, "box_reaction_N": row.get("box_reaction_N"),
                                     "tilt_deg": round(math.degrees(math.acos(max(-1., min(1., vertical)))), 3) if row else None,
                                     "overlap_mm": row.get("lip_overlap_mm"),
                                     "corner_drop_mm": row.get("corner_drop_mm")},
             "shoulder_intact": {"ok": peaks[0] <= TOL["shoulder_N"] + spec.get("damage_allowance_N", 0.),
                                 "max_median_N": round(peaks[0], 3)},
             "score_intact": {"ok": peaks[1] <= TOL["pinned_cut_N"] + spec.get("damage_allowance_N", 0.),
                              "max_median_N": round(peaks[1], 3)},
             "physics_integrity": {"ok": seed_ok and set(parts) >= BOARD | {"product"}
                                   and all(v.get("rigid_body_enabled", True) and not v["kinematic"]
                                           and not v["gravity_disabled"] for v in parts.values())
                                   and all(j["declared"] and (j.get("kind") != "suction" or not j.get("enabled"))
                                           for j in joints)}}
    ok = all(v["ok"] for v in preds.values())
    times = [fold_time, tucked, proof_time, t if ok else None]
    return {"success": ok, "predicates": preds, "tolerances": TOL, "final_time_s": t,
            "stages": [{"name": n, "ok": v is not None, "t": v} for n, v in zip(STAGES, times)]}


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
