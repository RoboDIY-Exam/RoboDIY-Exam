#!/usr/bin/env python3
"""Verifier of change-over-the-drill-jig: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

The final assembly needs a proved keeper, an intact clamp insert, a seated replacement and shim at closure,
and the locating pin set under gravity. The trace records the filtered insert, assembly, leaf and shim datum loads and the two backing witnesses.
Stages (in order, each a state of the world): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# Nominal tolerances. Match the small allowances used by the live clamp and witness.
POSE_MM, ANGLE_DEG = 0.02, 0.05
TOL = {"clamp_open_deg": 360.0, "clamp_tight_deg": 30.0, "bushing_seat_mm": 0.3, "bushing_axis_mm": 0.5, "bushing_tilt_deg": 1.5,
       "shim_floor_mm": 0.6, "shim_below_floor_mm": 1.0, "shim_tilt_deg": 3.0, "pin_height_mm": 0.3, "pin_lateral_mm": 0.3, "pin_tilt_deg": 2.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5, "bin_clearance_mm": 4.0}
STAGES = ["clamp bolt opened", "worn bushing scrapped", "replacement seated and proved", "clamp closed on both parts", "done"]
PARTS = ["worn_bushing", "new_bushing", "shim", "pin"]


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_deg(Rm):
    return math.degrees(math.acos(max(-1., min(1., Rm[2, 2]))))


def pose(row, k):
    p = row["parts"][k]
    return np.array(p["pos"], float), R(p["quat_wxyz"])


def upright(p, Rm, L=0.0):
    """The same pose with the part's own z axis up. L: length of a part whose origin is the centre of its underside."""
    return (p, Rm) if Rm[2, 2] >= 0 else (p + Rm @ np.array([0, 0, L]), Rm @ np.diag([1.0, -1.0, -1.0]))


def worn_in_bin(row, spec):
    b = spec["bin"]; p, Rm = pose(row, "worn_bushing"); c = p + Rm @ np.array([0, 0, spec["bushing"]["length"] / 2])
    a = math.radians(b["yaw_deg"]); dx, dy = c[0] - b["center_xy"][0], c[1] - b["center_xy"][1]
    lx, ly = math.cos(a) * dx + math.sin(a) * dy, -math.sin(a) * dx + math.cos(a) * dy
    inside = all(abs(coord) <= extent / 2 - b["wall"] + POSE_MM / 1000
                 for coord, extent in zip((lx, ly), b["size"][:2]))
    h = c[2] - b["floor_z"]
    # The outside walls start on the worktop. The inside floor is raised.
    clearance = 1000 * (spec["worktop_z"] + b["size"][2] - c[2])
    return {"ok": bool(inside and h >= -0.002 and clearance >= TOL["bin_clearance_mm"] - POSE_MM),
            "below_rim_mm": round(clearance, 3), "from_bin_centre_mm": [round(1000 * lx, 1), round(1000 * ly, 1)], "above_bin_floor_mm": round(1000 * h, 1)}


def bushing_seated(row, spec):
    bb = spec["bushing_boss"]; p, Rm = pose(row, "new_bushing")
    dz = 1000 * (p[2] - bb["shoulder_z"]); lat = 1000 * math.hypot(p[0] - bb["center_xy"][0], p[1] - bb["center_xy"][1]); tl = tilt_deg(Rm)
    return {"ok": bool(abs(dz) <= TOL["bushing_seat_mm"] + POSE_MM and lat <= TOL["bushing_axis_mm"] + POSE_MM and tl <= TOL["bushing_tilt_deg"] + ANGLE_DEG),
            "above_shoulder_mm": round(dz, 3), "axis_offset_mm": round(lat, 3), "tilt_deg": round(tl, 3)}


def shim_seated(row, spec):
    lc = spec["locator"]; Lx, Ty, Hz = spec["shim"]["size"]; p, Rm = upright(*pose(row, "shim")); cx, cy = lc["center_xy"]
    corners = [p + Rm @ np.array([sx * Lx / 2, sy * Ty / 2, -Hz / 2]) for sx in (-1, 1) for sy in (-1, 1)]
    dz = (min(c[2] for c in corners) - lc["slot_floor_z"]) * 1000; tl = tilt_deg(Rm)
    inside = all(abs(c[0] - cx) <= lc["slot_length"] / 2 + 1e-4 and abs(c[1] - cy) <= lc["slot_width"] / 2 + 3e-4 for c in corners)
    return {"ok": bool(-TOL["shim_below_floor_mm"] <= dz <= TOL["shim_floor_mm"] + POSE_MM and inside and tl <= TOL["shim_tilt_deg"] + ANGLE_DEG),
            "bottom_above_floor_mm": round(dz, 3), "inside_slot": bool(inside), "tilt_deg": round(tl, 3)}


def clamp_closed(row, spec):
    bd = row.get("bolt_deg", 0.0)
    return {"ok": bool(row.get("keeper_proved") and row.get("lock_keeper_proved") and row.get("clamp_opened_once") and row.get("clamp_closed") and row.get("lock_shim_seated") and row.get("lock_bushing_seated") and bd <= TOL["clamp_tight_deg"] + ANGLE_DEG),
            "bolt_deg": bd, "closed": row.get("clamp_closed"), "was_opened": row.get("clamp_opened_once"), "shim_seated_when_closed": row.get("lock_shim_seated"),
            "bushing_seated_when_closed": row.get("lock_bushing_seated"), "n_closed": row.get("n_lock")}


def pin_set(row, spec):
    bo = spec["boss"]; c, Rm = upright(*pose(row, "pin")); tgt = 1000 * spec["pin"]["target_protrusion"]; tl = tilt_deg(Rm)
    gx, gy = bo.get("guide_xy", bo["center_xy"])
    lat = math.hypot(c[0] - gx, c[1] - gy) * 1000
    prot = ((c + Rm @ np.array([0, 0, spec["pin"]["length"] / 2]))[2] - bo["cb_floor_z"]) * 1000
    return {"ok": bool("guide_xy" in bo and abs(prot - tgt) <= TOL["pin_height_mm"] + POSE_MM and lat <= TOL["pin_lateral_mm"] + POSE_MM and tl <= TOL["pin_tilt_deg"] + ANGLE_DEG),
            "protrusion_mm": round(prot, 3), "target_mm": tgt, "lateral_mm": round(lat, 3), "tilt_deg": round(tl, 3)}


STATE = {"worn_bushing_in_bin": worn_in_bin, "new_bushing_seated": bushing_seated, "shim_seated": shim_seated, "clamp_closed": clamp_closed, "pin_set": pin_set}


def touching(row):
    """Any positive contact impulse establishes touch, including a balanced squeeze."""
    return [k for k, v in row.get("contacts", {}).items()
            if v["F"] > 0 and set(k.split("|")) & set(PARTS + ["clamp_bolt"])
            and ("tool:" in k or "robot:" in k)]


def moving(row):
    return row.get("_lin", 0.0) >= TOL["still_lin_mps"] or row.get("_ang", 0.0) >= TOL["still_ang_rps"]


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    # stillness from the recorded poses: the PhysX velocity readback of a part held by a spring shoe can report a
    # constant non-zero velocity while the pose does not change
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1) / float(np.linalg.norm(q0) * np.linalg.norm(q1))))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    last = trace[-1]; preds = {}
    bmax = max(r.get("bolt_deg", 0.0) for r in trace)
    preds["clamp_opened"] = {"ok": bool(bmax >= TOL["clamp_open_deg"] - ANGLE_DEG and last.get("clamp_opened_once")), "max_open_deg": round(bmax, 2), "thread_hand": spec["clamp"]["thread_hand"]}
    preds.update({k: f(last, spec) for k, f in STATE.items()})
    for key, limit in (("keeper", spec["bushing_boss"]["keeper_limit_N"]),
                       ("insert", spec["clamp"]["insert_limit_Nm"]),
                       ("leaf", spec["bushing_boss"].get("leaf_limit_N", 5.0))):
        present = all(key+"_load" in r and key+"_damaged" in r for r in trace)
        peak_row = max(trace, key=lambda r: r.get(key+"_load", 0))
        peak = peak_row.get(key+"_load", 0)
        first = next((r["t"] for r in trace if r.get(key+"_damaged")), None)
        preds[key+"_intact"] = {"ok": present and peak <= round(limit, 4) and first is None,
                                "first_overload_s": first, "peak_s": peak_row["t"] if peak else None,
                                "peak_median": peak, "limit": round(limit, 4)}
    # Replay the face gauges from the recorded per-body resultants. The
    # trace rounds N to 0.001 N, while the permanent latch uses full precision.
    for name, fixture in (("datum", "locator"), ("lip", "boss")):
        limit = spec[fixture].get(name + "_limit_N")
        history = [0., 0.]
        peak, peak_t = 0., None
        ok = limit is not None
        for r in trace:
            load = sum(v["N"] for k, v in r["contacts"].items() if name in k.split("|"))
            history.append(load)
            measured = sorted(history)[1]
            history.pop(0)
            if measured > peak:
                peak, peak_t = measured, r["t"]
            ok &= (r.get(name+"_damaged") is False and name+"_load" in r
                   and abs(measured - r[name+"_load"]) <= .003)
        preds[name+"_intact"] = {"ok": bool(ok and peak <= limit + .003),
                                "first_overload_s": next((r["t"] for r in trace if r.get(name+"_damaged")), None),
                                "peak_s": peak_t, "peak_median": round(peak, 3), "limit": limit}
    # Independently reconstruct the underside proof from the recorded signed
    # reaction on the buttons, ear orientation, release state and height.
    bb = spec["bushing_boss"]
    proved = False
    ticks = 0
    for r in trace:
        p, rot = pose(r, "new_bushing")
        yaw = math.degrees(math.atan2(rot[1, 0], rot[0, 0]))
        at_backing = "backing_deg" in bb and abs((yaw-bb["backing_deg"]+90) % 180-90) <= 12 + ANGLE_DEG
        off_window = abs((yaw-bb["window_deg"]+90) % 180-90) >= 28 - ANGLE_DEG
        if not at_backing or not off_window or p[2] > bb["shoulder_z"] + (8.0 + POSE_MM) / 1000:
            ticks, proved = 0, False
        elif r.get("clamp_closed") is False and r.get("new_backing_axial_N", 0) >= 6.5:
            ticks += 1
            proved |= ticks >= 3
        else:
            ticks = 0
    preds["keeper_proved"] = {"ok": proved and last.get("keeper_proved") is True}
    tch = touching(last)
    preds["released"] = {"ok": bool(not tch and not last.get("vacuum") and not last.get("attached")), "tool_contacts": tch}
    preds["still"] = {"ok": not moving(last), "lin_mps": round(last.get("_lin", 0.0), 5), "ang_rps": round(last.get("_ang", 0.0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-4]
    span = win[-1]["t"] - win[0]["t"]; bad = None
    for i, r in enumerate(win):
        failed = [k for k, fn in STATE.items() if not fn(r, spec)["ok"]]
        # Poses are instantaneous. Contact impulses and measured speeds cover
        # the interval ending at this pose, outside the hold for its first row.
        contacts = touching(r) if i else []
        if failed or contacts or (i and moving(r)) or r.get("vacuum") or r.get("attached"):
            bad = {"t": r["t"], "failed": failed, "contacts": contacts, "lin_mps": round(r.get("_lin", 0.0), 4), "ang_rps": round(r.get("_ang", 0.0), 4)}; break
    preds["hold_1s_final"] = {"ok": bool(bad is None and span >= TOL["hold_s"] - 1e-4 and
                                         all(0 < b["t"]-a["t"] <= 1/30+1.1e-5 for a, b in zip(win, win[1:]))), "window_s": round(span, 3), "first_violation": bad}
    floor = set()
    previous = older = set()
    for r in trace:
        high = {k for k, v in r.get("contacts", {}).items()
                if "floor" in k.split("|") and set(k.split("|")) & set(PARTS)
                and v["N"] > TOL["floor_contact_N"]}
        floor.update(high & (previous | older))
        older, previous = previous, high
    zmin = {k: min(r["parts"][k]["pos"][2] for r in trace) for k in PARTS}
    preds["nothing_dropped"] = {"ok": bool(not floor and min(zmin.values()) > spec["worktop_z"] - 0.05), "floor_contacts": sorted(floor), "min_z": zmin}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": set(parts) == set(PARTS) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in preds.values()))
    conds = [lambda r: r.get("bolt_deg", 0.0) >= TOL["clamp_open_deg"] - ANGLE_DEG,
             lambda r: worn_in_bin(r, spec)["ok"],
             lambda r: r.get("keeper_proved") and bushing_seated(r, spec)["ok"],
             lambda r: clamp_closed(r, spec)["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    success = success and t_prev is not None
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
