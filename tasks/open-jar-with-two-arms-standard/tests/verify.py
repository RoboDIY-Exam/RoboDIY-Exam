#!/usr/bin/env python3
"""Verifier of open-jar-with-two-arms: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: lid_turned_deg
(the lid's rotation relative to the jar, counter-clockwise from above positive = loosening), lid_max_deg,
thread_engaged, jar_turned_deg (the jar's own turn on the counter).

Success = the lid is unscrewed (the declared thread released: the lid turned >= 360 deg relative to the jar) AND the lid
is on the plate (its centre within 70 mm of the plate's centre, its lowest point within 5 mm of the plate's floor, in any
orientation) AND the jar stands upright on the counter (tilt < 5 deg, its bottom within 3 mm of the counter top) AND,
for the last >= 1 s, all of this holds, nothing of either robot arm or its tool touches the jar or the lid, no vacuum
hold, and both are still (pose finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s) AND neither ever touched the floor AND
physics integrity (parts dynamic with gravity at the end; every joint on a part is declared).

Stages (in order, each a state of the world): lid loosening (turned 90 deg relative to the jar), lid unscrewed, lid off
the jar (its bottom 10 mm above the jar's shoulder), lid on the plate, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"lid_on_plate_r_mm": 70.0, "lid_floor_mm": 5.0, "jar_tilt_deg": 5.0, "jar_bottom_mm": 3.0, "still_lin_mps": 0.01,
       "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5, "loosening_deg": 90.0, "lid_off_mm": 10.0}
STAGES = ["lid loosening", "lid unscrewed", "lid off the jar", "lid on the plate", "done"]
LID_R, LID_H, JAR_H = 0.050, 0.016, 0.120
PARTS = ("jar", "lid")


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def lid_low_z(c):
    """Lowest point of the lid (a 100 x 16 mm cylinder, frame origin at its bottom centre) for any orientation."""
    p = np.array(c["pos"], float); ax = rot(c["quat_wxyz"])[:, 2]; rad = LID_R * math.sqrt(max(0.0, 1 - ax[2] ** 2))
    return min(p[2], p[2] + LID_H * ax[2]) - rad


def lid_on_plate(row, spec):
    c = row["parts"]["lid"]; p = np.array(c["pos"], float); b = spec["plate"]; B = np.array(b["center_xy"])
    d = math.hypot(p[0] - B[0], p[1] - B[1]) * 1000; low = lid_low_z(c)
    return {"ok": bool(d <= TOL["lid_on_plate_r_mm"] and low - b["floor_z"] <= TOL["lid_floor_mm"] / 1000 and low > b["floor_z"] - 0.003),
            "offset_from_plate_centre_mm": round(d, 1), "lowest_point_above_plate_mm": round((low - b["floor_z"]) * 1000, 2),
            "lid_tilt_deg": round(tilt_deg(c["quat_wxyz"]), 1)}


def jar_upright(row, spec):
    j = row["parts"]["jar"]; p = np.array(j["pos"], float); tl = tilt_deg(j["quat_wxyz"]); dz = (p[2] - spec["jar"]["bottom_z"]) * 1000
    return {"ok": bool(tl < TOL["jar_tilt_deg"] and abs(dz) <= TOL["jar_bottom_mm"]), "tilt_deg": round(tl, 2), "bottom_above_counter_mm": round(dz, 2),
            "moved_mm": round(math.hypot(p[0] - spec["jar"]["center_xy"][0], p[1] - spec["jar"]["center_xy"][1]) * 1000, 1)}


def state_preds(row, spec):
    return {"lid_unscrewed": {"ok": bool(not row.get("thread_engaged", True)), "lid_turned_deg": row.get("lid_turned_deg"),
                              "jar_turned_deg": row.get("jar_turned_deg"), "release_after_deg": spec["lid"]["release_deg"]},
            "lid_on_plate": lid_on_plate(row, spec), "jar_upright": jar_upright(row, spec)}


def robot_contacts(row):
    """Contact pairs of either arm (or its tool) with the jar or the lid that carry a force (> 5 mN)."""
    out = []
    for k, v in row.get("contacts", {}).items():
        f = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(p in k for p in PARTS) and ("tool:" in k or "robot:" in k) and f > 0.005:
            out.append(k)
    return out


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    final = state_preds(trace[-1], spec)
    tch = robot_contacts(trace[-1])
    final["released"] = {"ok": bool(not tch and not trace[-1].get("vacuum") and not trace[-1].get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        sp_ = state_preds(r, spec)
        if robot_contacts(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not all(v["ok"] for v in sp_.values()):
            hold_ok = False; bad = {"t": r["t"], "failed": [k for k, v in sp_.items() if not v["ok"]], "contacts": robot_contacts(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if any(p in k for p in PARTS) and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints, "declared_joint_changes": audit.get("declared_joint_changes")}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("lid_max_deg", 0.0)) >= TOL["loosening_deg"],
             lambda r: not r.get("thread_engaged", True),
             lambda r: not r.get("thread_engaged", True) and r["parts"]["lid"]["pos"][2] - (r["parts"]["jar"]["pos"][2] + JAR_H) >= TOL["lid_off_mm"] / 1000,
             lambda r: lid_on_plate(r, spec)["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
