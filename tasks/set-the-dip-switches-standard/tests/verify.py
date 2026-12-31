#!/usr/bin/env python3
"""Grade the guard, address contacts and dual-pole proof from the recorded episode."""
import json
import math
import sys
from pathlib import Path

import numpy as np

# Nominal service limits. Small measurement allowances apply on the accepting side.
TOL = {"end_mm": 0.8, "travel_mm": 4.0, "max_force_N": 20.0, "force_window_s": 0.1, "driver_move_mm": 10.0,
       "driver_tilt_deg": 3.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5, "touch_N": 0.5,
       "guard_home_mm": 0.8, "pawl_flex_mm": .40, "pole_overtravel_mm": .90, "proof_hold_s": 0.5,
       "keeper_mm": .95, "follower_extra_mm": .30, "catch_reset_mm": .15}
CODE = [1, 0, 1, 1, 0, 1]
STAGES = ["guard open", "address seated", "guard parked", "two-pole proof", "done"]
KNOBS = tuple(f"switch{k}" for k in range(1, 7))
FORCE_ALLOWANCE_N = .05
STRAIN_ALLOWANCE_MM = .005
SEAT_ALLOWANCE_MM = .02
TICK_S = 1 / 30

TOUCHED = ("driver","shutter",*KNOBS,*(f"plunger{i}" for i in range(6)))


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def robot_on(row, names):
    """Return touch pairs and the sum of their net pushes, accounting for each jaw."""
    keys, f = [], 0.0
    for k, v in row.get("contacts", {}).items():
        pair = k.split("|")
        if any(n in pair for n in names) and any(p.startswith(("tool:", "robot:")) for p in pair):
            f += float(row["knob_jaw_N"].get(k, v["N"]))
            if row["knob_jaw_N"].get(k, v["N"]) > TOL["touch_N"] + FORCE_ALLOWANCE_N:
                keys.append(k)
    return keys, f


def set_ok(row):
    sw = row.get("switches") or []; mm = row.get("knob_mm") or []
    if len(sw) != 6 or len(mm) != 6:
        return False
    return all(int(s) == c and abs(float(m) - TOL["travel_mm"] * c) <= TOL["end_mm"] + SEAT_ALLOWANCE_MM + .0005
               for s, c, m in zip(sw, CODE, mm))


def driver_in_place(row, spec):
    r = row["parts"]["driver"]; p = r["pos"]; c = spec["driver"]["center_xy"]
    d = math.hypot(p[0] - c[0], p[1] - c[1]) * 1000; tl = tilt_deg(r["quat_wxyz"])
    return {"ok": bool(d <= TOL["driver_move_mm"] + .1 and tl <= TOL["driver_tilt_deg"] + .05),
            "moved_mm": round(d, 2), "tilt_deg": round(tl, 2)}


def peak_median(values):
    return float(np.max(np.median(np.lib.stride_tricks.sliding_window_view(values, 3), axis=1)))


def knob_condition(trace):
    peaks, peak_times, overloads = {}, {}, {}
    for knob in KNOBS:
        loads = [robot_on(row, (knob,))[1] for row in trace]
        sustained = np.median(np.lib.stride_tricks.sliding_window_view(loads, 3), axis=1)
        peak = int(np.argmax(sustained))
        peaks[knob] = round(float(sustained[peak]), 3)
        # Report the end of the first window that establishes the reading.
        peak_times[knob] = trace[peak + 2]["t"] if sustained[peak] > 0 else None
        hits = np.flatnonzero(sustained > TOL["max_force_N"] + FORCE_ALLOWANCE_N)
        if len(hits):
            overloads[knob] = trace[int(hits[0]) + 2]["t"]
    return {"ok": not overloads, "peak_median_N": peaks, "peak_time_s": peak_times,
            "first_overload_s": overloads}


def push_latch(trace, service, faults):
    """Reconstruct the heart cam from the signed travel and check its two loaded flanks."""
    state = "held"
    closing = opened = False
    keeper, follower = [], []
    consistent = True
    for row in trace:
        travel = row["guard_mm"] * service["open_side"]
        if closing and abs(travel) <= TOL["catch_reset_mm"]:
            state, closing = "held", False
        if state == "held" and -travel >= service["click_mm"]:
            state = "clicked"
        if state == "clicked" and travel >= -TOL["catch_reset_mm"]:
            state = "free"
        caught = state != "free"
        keeper.append(max(0., travel) if caught else 0.)
        follower.append(max(0., -travel - service["click_mm"]) if caught else 0.)
        if not caught and travel >= 12.:
            opened = True
        if opened and travel <= 8.:
            opened, closing = False, True
        consistent &= row["catch"] == state and row["guard_open"] == opened
    pull = peak_median(keeper)
    press = peak_median(follower)
    return {"ok": bool(consistent and pull <= TOL["keeper_mm"] + STRAIN_ALLOWANCE_MM
                       and press <= TOL["follower_extra_mm"] + STRAIN_ALLOWANCE_MM
                       and "LatchFault" not in faults),
            "keeper_mm": round(pull, 4), "follower_extra_mm": round(press, 4),
            "click_mm": service["click_mm"], "cam_sequence_ok": consistent}


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    with (ep / "trace.jsonl").open() as f:
        trace = [json.loads(line) for line in f if line.strip()]
    audit_file = ep / "audit.json"
    audit = json.loads(audit_file.read_text()) if audit_file.exists() else {}
    need = {"t","parts","contacts","knob_jaw_N","guard_mm","guard_open","cap_mm","pass_lamp",
            "catch","pole_lamps","pawl_held","flex_faults","switches","knob_mm","vacuum","attached"}
    if len(trace) < 40 or any(not need <= r.keys() or len(r["cap_mm"])!=6 for r in trace):
        return {"success": False, "predicates":{"trace":{"ok":False,"rows":len(trace)}},
                "stages":[{"name":n,"ok":False,"t":None} for n in STAGES], "tolerances":TOL}

    service = spec["service"]
    pair = service["pair"]
    final = {}
    last = trace[-1]
    final["switches_set"] = {"ok":set_ok(last),"electrical":last["switches"],"knob_mm":last["knob_mm"]}
    final["switches_not_broken"] = knob_condition(trace)
    guard = peak_median([max(0.,-r["guard_mm"]*service["open_side"]) for r in trace])
    # Earlier headers had no free stroke before the leaf itself started to bend.
    shoulders = service.get("shoulder_mm", [0.] * 6)
    leaf_flex = {i: peak_median([max(0., r["cap_mm"][i] - shoulders[i]) for r in trace])
                 for i in range(6) if i not in pair}
    leaf = max(leaf_flex.values())
    faults = set().union(*(r["flex_faults"] for r in trace))
    final["push_latch"] = push_latch(trace, service, faults)
    guide_leaf_faults = {"GateFault", *(f"Fault{i}" for i in range(6) if i not in pair)}
    # Travels are rounded in the trace. The latches use full precision in the scene.
    final["flexures_intact"] = {"ok": guard <= service["guide_flex_mm"] + STRAIN_ALLOWANCE_MM
                                      and leaf <= service["leaf_flex_mm"] + STRAIN_ALLOWANCE_MM + .00005
                                      and faults.isdisjoint(guide_leaf_faults),
                                "guide_mm":round(guard,4),"guide_limit_mm":service["guide_flex_mm"],
                                "leaf_mm":round(leaf,4),"leaf_limit_mm":service["leaf_flex_mm"],
                                "leaf_flex_by_well_mm": {i:round(v,4) for i,v in leaf_flex.items()}}
    make = dict(zip(pair, service["make_mm"]))
    over = {i: peak_median([max(0.,r["cap_mm"][i]-make[i]) for r in trace]) for i in pair}
    worn = service["worn"]
    def pawl_strain(row):
        position = row["knob_mm"][worn]
        progress = position if CODE[worn] else 4.-position
        return max(0., progress-3.32) if row["pawl_held"] else 0.
    pawl = peak_median([pawl_strain(r) for r in trace])
    final["index_pawl"] = {"ok": pawl <= TOL["pawl_flex_mm"] + STRAIN_ALLOWANCE_MM + .0005 and "CamFault" not in faults,
                           "flex_mm": round(pawl,4)}
    final["working_contacts"] = {"ok": max(over.values()) <= TOL["pole_overtravel_mm"] + STRAIN_ALLOWANCE_MM + .00005
                                     and all(f"Fault{i}" not in faults for i in pair),
                                 "overtravel_mm": [round(over[i],4) for i in pair]}
    times = [None]*4
    start = None
    proof_valid = False
    for r in trace:
        if times[0] is None and r["guard_open"]:
            times[0] = r["t"]
        if times[0] is not None and r["guard_open"] and set_ok(r) and times[1] is None:
            times[1] = r["t"]
        ready = times[1] is not None and abs(r["guard_mm"]) <= TOL["guard_home_mm"] + SEAT_ALLOWANCE_MM and set_ok(r)
        if ready and times[2] is None:
            times[2] = r["t"]
        if not ready:
            proof_valid = False
        if ready and all(r["cap_mm"][i]+.00005 >= make[i] for i in pair) and all(r["pole_lamps"]):
            if start is None:
                start = r["t"]
            if r["t"] - start >= TOL["proof_hold_s"] - TICK_S - 1e-5 and r["pass_lamp"]:
                proof_valid = True
                if times[3] is None:
                    times[3] = r["t"]
        else:
            start = None
    final["parked_and_proven"] = {"ok":bool(proof_valid and last["pass_lamp"]),"pass_lamp":last["pass_lamp"]}
    final["driver_in_place"] = driver_in_place(last,spec)
    tf = last["t"]
    # Final samples represent intervals ending at their timestamps. Exclude the
    # sample that ends where the requested one-second release begins.
    window = [r for r in trace if r["t"] > tf - TOL["hold_s"] + 1e-5]
    bad = None
    for r in window:
        part = r["parts"]["driver"]
        touch,_ = robot_on(r,TOUCHED)
        if (touch or r["attached"] or r["vacuum"] or not r["pass_lamp"] or not set_ok(r)
                or abs(r["guard_mm"]) > TOL["guard_home_mm"] + SEAT_ALLOWANCE_MM
                or any(r["pole_lamps"]) or not driver_in_place(r,spec)["ok"]
                or np.linalg.norm(part["linvel"]) > TOL["still_lin_mps"] + .0002
                or np.linalg.norm(part["angvel"]) > TOL["still_ang_rps"] + .002):
            bad = {"t":r["t"], "touch":touch, "driver":part}
            break
    span = window[-1]["t"] - window[0]["t"] + TICK_S
    final["released_still_1s"] = {"ok":span >= TOL["hold_s"] - 1e-5 and bad is None,
                                  "window_s":round(span,4),"violation":bad}
    floor = any(v["N"] > TOL["floor_contact_N"] + FORCE_ALLOWANCE_N for r in trace
                for k,v in r["contacts"].items() if set(k.split("|")) == {"floor","driver"})
    final["nothing_dropped"] = {"ok":not floor}
    parts = audit.get("parts",{})
    joints = audit.get("joints_referencing_parts",[])
    final["physics_integrity"] = {"ok":"driver" in parts and
        all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled",True) for v in parts.values())
        and bool(joints) and all(j.get("declared") and (j.get("kind")!="suction" or not j.get("enabled")) for j in joints)}
    success = all(v["ok"] for v in final.values()) and all(t is not None for t in times)
    stages = [{"name":name,"ok":t is not None,"t":t} for name,t in zip(STAGES,times+[tf if success else None])]
    return {"success":bool(success),"predicates":final,"stages":stages,"tolerances":TOL,"final_time_s":tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
