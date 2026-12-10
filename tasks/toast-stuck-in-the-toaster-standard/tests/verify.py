#!/usr/bin/env python3
"""Verifier of toast-stuck-in-the-toaster: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the toast lies on the plate (touching only the plate; its centre within 70 mm of the plate's centre; flat:
the normal of its large faces within 20 deg of vertical) AND, for the last >= 1 s, it touches only the plate, nothing of
the robot or its tool touches it and it is still (pose finite differences: |v| < 1 cm/s) AND over the whole episode the
toast touched nothing but the toaster, the plate, the robot and its tools; the toaster was never lifted more than 5 mm,
tipped more than 5 deg or shifted more than 20 mm; the plate never shifted more than 30 mm or tipped more than 5 deg
AND physics integrity (parts dynamic with gravity; no undeclared joint).

Stages (in order, each a state of the world): toast lifted (its centre >= 30 mm above where it stood), out of the
toaster (not touching it, its lowest point above the toaster's top), on the plate (touching only the plate), lying flat
(on the plate, flat), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"centre_mm": 70.0, "flat_deg": 20.0, "still_lin_mps": 0.01, "hold_s": 1.0, "toaster_rise_mm": 5.0,
       "toaster_tilt_deg": 5.0, "toaster_shift_mm": 20.0, "plate_shift_mm": 30.0, "plate_tilt_deg": 5.0, "lifted_mm": 30.0}
ALLOWED = ("toaster", "plate", "tool:", "robot:")
STAGES = ["toast lifted", "out of the toaster", "on the plate", "lying flat", "done"]
TOASTER_H = 0.190


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, rot(q)[2, 2]))))


def flat_deg(q):
    return math.degrees(math.acos(min(1.0, abs(rot(q)[2, 2]))))       # the large faces' normal (local z) from vertical


def touching(row, part):
    out = set()
    for k in row.get("contacts", {}):
        a, _, b = k.partition("|")
        if part in (a, b):
            out.add(b if a == part else a)
    return out


def lowest_z(row, spec):
    ts = spec["toast"]; p = row["parts"]["toast"]
    return p["pos"][2] - float((np.abs(rot(p["quat_wxyz"])) @ (np.array([ts["w"], ts["h"], ts["t"]]) / 2))[2])


def on_plate(row):
    pz, pl = row["parts"]["toast"], row["parts"]["plate"]
    exy = math.hypot(pz["pos"][0] - pl["pos"][0], pz["pos"][1] - pl["pos"][1]) * 1000
    return touching(row, "toast") == {"plate"} and exy <= TOL["centre_mm"], exy


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        r1["_v"] = float(np.linalg.norm(np.array(r1["parts"]["toast"]["pos"]) - np.array(r0["parts"]["toast"]["pos"]))) / dt
    last = trace[-1]; ok_pl, exy = on_plate(last); fd = flat_deg(last["parts"]["toast"]["quat_wxyz"])
    preds = {"on_plate": {"ok": bool(ok_pl), "touching": sorted(touching(last, "toast")), "centre_offset_mm": round(exy, 1)},
             "flat": {"ok": bool(fd < TOL["flat_deg"]), "face_normal_from_vertical_deg": round(fd, 2)}}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if touching(r, "toast") != {"plate"} or r.get("_v", 0.0) >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": r["t"], "touching": sorted(touching(r, "toast")), "v_mps": round(r.get("_v", 0.0), 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    forb = {}
    for r in trace:
        for n in touching(r, "toast"):
            if not n.startswith(ALLOWED):
                forb.setdefault(n, r["t"])
    preds["clean"] = {"ok": not forb, "forbidden_contacts_first_t": forb}
    t0 = trace[0]["parts"]["toaster"]["pos"]
    rise = max(r["parts"]["toaster"]["pos"][2] - t0[2] for r in trace) * 1000
    tt = max(tilt(r["parts"]["toaster"]["quat_wxyz"]) for r in trace)
    sh = max(math.hypot(r["parts"]["toaster"]["pos"][0] - t0[0], r["parts"]["toaster"]["pos"][1] - t0[1]) for r in trace) * 1000
    preds["toaster_stays"] = {"ok": bool(rise < TOL["toaster_rise_mm"] and tt < TOL["toaster_tilt_deg"] and sh < TOL["toaster_shift_mm"]),
                              "max_rise_mm": round(rise, 1), "max_tilt_deg": round(tt, 2), "max_shift_mm": round(sh, 1)}
    p0 = trace[0]["parts"]["plate"]["pos"]
    ps = max(math.hypot(r["parts"]["plate"]["pos"][0] - p0[0], r["parts"]["plate"]["pos"][1] - p0[1]) for r in trace) * 1000
    pt = max(tilt(r["parts"]["plate"]["quat_wxyz"]) for r in trace)
    preds["plate_stays"] = {"ok": bool(ps < TOL["plate_shift_mm"] and pt < TOL["plate_tilt_deg"]), "max_shift_mm": round(ps, 1), "max_tilt_deg": round(pt, 2)}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    z0 = trace[0]["parts"]["toast"]["pos"][2]
    conds = [lambda r: r["parts"]["toast"]["pos"][2] - z0 >= TOL["lifted_mm"] / 1000,
             lambda r: "toaster" not in touching(r, "toast") and lowest_z(r, spec) > r["parts"]["toaster"]["pos"][2] + TOASTER_H,
             lambda r: on_plate(r)[0],
             lambda r: on_plate(r)[0] and flat_deg(r["parts"]["toast"]["quat_wxyz"]) < TOL["flat_deg"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
