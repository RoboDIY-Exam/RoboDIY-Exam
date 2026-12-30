#!/usr/bin/env python3
"""Verifier of repair-the-failed-server-node: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row (scene.py,
extra_state): the plug's way out of its jack and its latch, the load on the jack's floor, the screws' turns, the cover from
its seat, the memory levers, both sticks, the jumper cap.

Success = the blue plug was out of its jack (16 mm) and is latched in it again (at most 1.5 mm out) AND the cover was off
(100 mm from its seat) and is closed (within 2 mm sideways, 0.8 mm in height, 1 deg of tilt, 2 deg of yaw) with both screws
back within 30 deg of their seat AND the failed stick lies in the red bin AND the new stick is latched in its slot (lower
edge within 1 mm of its seat, tilt at most 3 deg) AND the jumper cap came off the pins (6.5 mm) and sits on pins 2-3 (within
0.5 mm, turned at most 10 deg, tilted at most 5 deg) AND the robot and its tools pushed on neither memory lever with more than
40 N (the push averaged over 1/30 s, median over any 0.1 s) AND the plug on the jack's floor with no more than 50 N (the same) AND
no part touched the floor (contact cutoffs below) AND, for the last >= 1 s, all of
these states hold, nothing of the robot or its tool touches a part, no vacuum holds one and every part is still (|v| < 1
cm/s, |w| < 0.2 rad/s) AND physics integrity.

Stages (in order, each a state of the world): cable unplugged, cover off, failed stick released, failed stick in the bin,
new stick latched, jumper on pins 2-3, cover screwed down, cable plugged in, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# Service limits. The small allowances below cover measurement and pose-estimation precision.
POSE_MARGIN_MM = 0.10
ANGLE_MARGIN_DEG = 0.10
YIELD_MARGIN_DEG = 0.05
FORCE_MARGIN_N = 0.05
CONTACT_MARGIN_N = 0.001
LINEAR_SPEED_MARGIN_MPS = 0.0001
ANGULAR_SPEED_MARGIN_RPS = 0.001
TOL = {"plug_clear_mm": 16.0, "plug_in_mm": 1.5, "cover_off_mm": 100.0, "cover_xy_mm": 2.0, "cover_z_mm": 0.8, "cover_tilt_deg": 1.0, "cover_yaw_deg": 2.0,
       "screw_tight_deg": 30.0, "cap_lift_mm": 6.5, "stick_up_mm": 1.0, "stick_tilt_deg": 3.0, "cap_xy_mm": 0.5, "cap_z_mm": 0.5, "cap_turn_deg": 10.0, "cap_tilt_deg": 5.0,
       "lever_force_N": 40.0, "open_stop_N": 8.0, "stop_bearing_deg": 30.0, "socket_key_N": 7.0, "force_window_s": 0.1, "jack_floor_N": 50.0, "still_lin_mps": 0.01, "still_ang_rps": 0.20, "hold_s": 1.0}
STAGES = ["cable unplugged", "cover off", "failed stick released", "failed stick in the bin", "new stick latched", "jumper on pins 2-3",
          "cover screwed down", "cable plugged in", "done"]
PARTS = ("plug", "cover", "old_stick", "new_stick", "lever_a", "lever_b", "jumper")
# A touch uses the part's approximate weight, up to half a newton.
TOUCH_N = {"plug": 0.4, "cover": 0.5, "old_stick": 0.3, "new_stick": 0.3, "lever_a": 0.2, "lever_b": 0.2, "jumper": 0.02}


def of_robot(name):
    return name.startswith(("tool:", "robot:"))


def push_on(row, part):
    """How hard the robot and its tools push on this part in this row (N), added over their contact pairs with it."""
    if "lever_push_N" in row:
        return row["lever_push_N"][part]
    return sum(float(v["N"]) for k, v in row.get("contacts", {}).items() if part in k.split("|") and any(of_robot(n) for n in k.split("|")))


def touches(row, other):
    """The contact pairs of a part with a body whose name other() accepts that count as a touch."""
    out = []
    for k, v in row.get("contacts", {}).items():
        a, b = k.split("|")
        if any(p in TOUCH_N and other(o) and float(v["F"]) > TOUCH_N[p] + CONTACT_MARGIN_N for p, o in ((a, b), (b, a))):
            out.append(k)
    return out


def within(value, key):
    margin = ANGLE_MARGIN_DEG if key.endswith("_deg") else POSE_MARGIN_MM
    return abs(value) <= TOL[key] + margin


def clear_of_jack(row):
    return row["plug_out_mm"] >= TOL["plug_clear_mm"] - POSE_MARGIN_MM


def cover_off(row):
    return row["cover_xy_mm"] >= TOL["cover_off_mm"] - POSE_MARGIN_MM


def states(r, spec):
    """The final-state conditions, judged on one row."""
    b = spec["bin"]; m = r["old_mid_xyz"]; c, w = b["center_xy"], b["inner"]
    margin_m = POSE_MARGIN_MM / 1000
    in_bin = all(abs(m[i] - c[i]) <= w[i] / 2 + margin_m for i in range(2)) and m[2] <= b["rim_z"] + margin_m
    return {
        "failed_stick_in_bin": {"ok": bool(in_bin), "middle_xyz": m},
        "new_stick_latched": {"ok": bool(r["new_latched"] and within(r["new_up_mm"], "stick_up_mm") and within(r["new_tilt_deg"], "stick_tilt_deg")),
                              "up_mm": r["new_up_mm"], "tilt_deg": r["new_tilt_deg"], "latched": r["new_latched"]},
        "jumper_on_pins_2_3": {"ok": bool(r["cap_off_pins"] and within(r["cap_target_mm"], "cap_xy_mm") and within(r["cap_up_mm"], "cap_z_mm")
                                          and within(r["cap_turn_deg"], "cap_turn_deg") and within(r["cap_tilt_deg"], "cap_tilt_deg")),
                               **{k: r[k] for k in ("cap_off_pins", "cap_target_mm", "cap_up_mm", "cap_turn_deg", "cap_tilt_deg")}},
        "cover_closed": {"ok": bool(all(within(r[k], k) for k in ("cover_xy_mm", "cover_z_mm", "cover_tilt_deg", "cover_yaw_deg"))),
                         **{k: r[k] for k in ("cover_xy_mm", "cover_z_mm", "cover_tilt_deg", "cover_yaw_deg")}},
        "screws_tight": {"ok": bool(r["cover_opened"] and r["cover_held"] and all(within(a, "screw_tight_deg") for a in r["screw_deg"])),
                         "screw_deg": r["screw_deg"], "cover_held": r["cover_held"], "cover_was_free": r["cover_opened"]},
        "cable_latched": {"ok": bool(r["plug_latched"] and within(r["plug_out_mm"], "plug_in_mm")), "plug_out_mm": r["plug_out_mm"], "latched": r["plug_latched"]},
    }


def fastener_inspection(trace):
    """Require the measured spring travel and both physical strain indicators throughout the repair."""
    limits = {"bezel": 12.0, "insert": 12.0}
    peak = [{kind: 0.0 for kind in limits} for _ in range(2)]
    windows = [{kind: [] for kind in limits} for _ in range(2)]
    red = False
    for row in trace:
        twists = row.get("fastener_twist_deg", [])
        witnesses = row.get("fastener_witness", [])
        if len(twists) != 2 or len(witnesses) != 2:
            return {"ok": False, "missing_measurement_at_s": row["t"]}
        for k in range(2):
            for kind in limits:
                angle = twists[k].get(kind)
                signal = witnesses[k].get(kind)
                if angle is None or not math.isfinite(angle) or signal not in ("Clear", "Amber", "Red"):
                    return {"ok": False, "invalid_measurement_at_s": row["t"]}
                red |= signal == "Red"
                window = windows[k][kind]
                window.append(abs(angle))
                del window[:-3]
                if len(window) == 3:
                    peak[k][kind] = max(peak[k][kind], sorted(window)[1])
    intact = all(s[kind] <= limit + YIELD_MARGIN_DEG for s in peak for kind, limit in limits.items())
    return {"ok": intact and not red, "peak_median_deg": peak, "yield_deg": limits, "red_seen": red}


def memory_inspection(trace, n):
    """Recompute web and end-stop loads from measured contacts and opening angles."""
    channels = {"key": [], "stop_a": [], "stop_b": []}
    red = False
    for row in trace:
        lights = row.get("memory_witness", {})
        if any(lights.get(k) not in ("Clear", "Amber", "Red") for k in channels):
            return {"ok": False, "missing_measurement_at_s": row["t"]}
        red |= "Red" in lights.values()
        pair = row["contacts"].get("index web|new_stick")
        channels["key"].append(pair["N"] if pair else 0.0)
        for side in ("a", "b"):
            lever = "lever_" + side
            open_stop = row[lever + "_deg"] >= TOL["stop_bearing_deg"]
            channels["stop_" + side].append(push_on(row, lever) if open_stop else 0.0)
    peaks = {k: float(np.max(np.median(np.lib.stride_tricks.sliding_window_view(v, n), axis=1)))
             for k, v in channels.items()}
    return {"ok": not red and all(peak <= TOL["socket_key_N" if k == "key" else "open_stop_N"] + FORCE_MARGIN_N
                                  for k, peak in peaks.items()), "peak_median_N": peaks, "red_seen": red}


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    n = max(1, int(round(TOL["force_window_s"] * 30)))
    if len(trace) < n:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; tf = last["t"]; first = lambda cond: next((r["t"] for r in trace if cond(r)), None)   # noqa: E731
    preds = {}
    t_out, t_off = first(clear_of_jack), first(cover_off)
    preds["cable_was_unplugged"] = {"ok": t_out is not None, "first_t": t_out, "max_out_mm": max(r["plug_out_mm"] for r in trace)}
    preds["cover_was_off"] = {"ok": t_off is not None, "first_t": t_off}
    preds.update(states(last, spec))
    preds["memory_socket_intact"] = memory_inspection(trace, n)
    preds["fasteners_intact"] = fastener_inspection(trace)
    def medians(loads):
        return np.median(np.lib.stride_tricks.sliding_window_view(loads, n), axis=1)

    peak = {k: float(max(medians([push_on(r, k) for r in trace]))) for k in ("lever_a", "lever_b")}
    preds["levers_not_forced"] = {"ok": max(peak.values()) <= TOL["lever_force_N"] + FORCE_MARGIN_N, "peak_median_force_N": peak}
    jack = [float(r.get("contacts", {}).get("jack floor|plug", {}).get("N", 0.0)) for r in trace]
    held = medians(jack)
    over = np.flatnonzero(held > TOL["jack_floor_N"] + FORCE_MARGIN_N)
    peak_i = int(np.argmax(held))
    preds["jack_not_overloaded"] = {"ok": not len(over), "peak_median_force_N": float(held[peak_i]),
                                    "peak_window_end_s": trace[peak_i + n - 1]["t"],
                                    "first_overload_s": trace[int(over[0]) + n - 1]["t"] if len(over) else None,
                                    "raw_single_sample_max_N": max(jack)}
    dropped = sorted({k for r in trace for k in touches(r, lambda n: n == "floor")})
    preds["nothing_dropped"] = {"ok": not dropped, "floor_contacts": dropped}
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]; span = win[-1]["t"] - win[0]["t"]; bad = None
    for r0, r1 in [(None, win[0])] + list(zip(win[:-1], win[1:])):
        lin = ang = 0.0
        if r0 is not None:                                   # speeds by finite differences of the logged poses
            dt = max(r1["t"] - r0["t"], 1e-6)
            for k in PARTS:
                a, b = r0["parts"][k], r1["parts"][k]
                lin = max(lin, math.dist(a["pos"], b["pos"]) / dt)
                qa, qb = np.array(a["quat_wxyz"]), np.array(b["quat_wxyz"]); qb = qb if float(qa @ qb) >= 0 else -qb
                ang = max(ang, 2.0 * float(np.linalg.norm(qb - qa)) / dt)
        failed = [k for k, v in states(r1, spec).items() if not v["ok"]]; touch = touches(r1, of_robot)
        moving = lin > TOL["still_lin_mps"] + LINEAR_SPEED_MARGIN_MPS or ang > TOL["still_ang_rps"] + ANGULAR_SPEED_MARGIN_RPS
        if failed or touch or r1.get("vacuum") or r1.get("attached") or moving:
            bad = {"t": r1["t"], "failed": failed, "contacts": touch, "lin_mps": round(lin, 4), "ang_rps": round(ang, 4)}; break
    preds["released_and_still_1s"] = {"ok": bool(bad is None and span >= TOL["hold_s"] - 1 / 30 - 1e-5), "window_s": round(span, 3), "first_violation": bad}
    pa, joints = audit.get("parts", {}), audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(pa) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in pa.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": pa, "joints": joints}
    success = bool(all(v["ok"] for v in preds.values()))
    ok = lambda *ks: (lambda r: (lambda s: all(s[k]["ok"] for k in ks))(states(r, spec)))   # noqa: E731
    conds = [clear_of_jack, cover_off, lambda r: bool(r["old_released"]),
             ok("failed_stick_in_bin"), ok("new_stick_latched"), ok("jumper_on_pins_2_3"), ok("cover_closed", "screws_tight"), ok("cable_latched")]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    success = bool(success and t_prev is not None)
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": {**TOL, "touch_N": TOUCH_N}, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
