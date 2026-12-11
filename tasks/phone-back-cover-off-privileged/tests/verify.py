#!/usr/bin/env python3
"""Verifier of phone-back-cover-off: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: cover_rise_mm (its
highest corner above its seated height), cover_low_mm (its lowest corner above it), cover_tilt_deg, tray_dx_mm /
tray_dy_mm (its centre from the tray's middle, along the tray), tray_low_mm (its lowest corner above the tray's floor),
off_phone_mm (its centre from the phone's centre, horizontal), clips_let_go (latched: how many snap clips have let go).

Success = at the end the cover lies in the parts tray (its whole footprint, 146 x 71 mm, inside the tray's inner
rectangle, 165 x 95 mm, in the tray's frame; flat: tilted less than 6 deg, its plate's lowest corner within -1..+4 mm of
the tray's floor: it rests on its 3 mm skirt) AND it touches only the tray (nothing of the robot or its tool, not the phone, not the bench) AND, for the
last >= 1 s, it lies so and is still (speed below 1 cm/s) AND it never touched the bench or the floor (not dropped) AND
physics integrity (the cover dynamic with gravity at the end; every joint on it declared: the snap clips).

Stages (in order, each a state of the world): cover loosened (a snap clip has let go: the scene's latched clips_let_go),
cover off the phone (not touching the phone, its lowest corner >= 10 mm above its seat or its centre >= 90 mm from the
phone's centre), in the tray, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"tilt_deg": 6.0, "low_mm": [-1.0, 4.0], "still_lin_mps": 0.01, "hold_s": 1.0, "off_low_mm": 10.0, "off_center_mm": 90.0}
STAGES = ["cover loosened", "cover off the phone", "in the tray", "done"]
COVER = (0.146, 0.071)


def touching(row, part):
    """What the part touches: the contact pairs that carry a force (> 5 mN)."""
    out = set()
    for k, v in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        f = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if part in (a, b) and f > 0.005:
            out.add(b if a == part else a)
    return out


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def inside_tray(row, spec):
    """The worst corner of the cover's footprint outside the tray's inner rectangle (mm; <= 0: inside)."""
    st = row["parts"]["cover"]; t = spec["tray"]
    yc = yaw_of(st["quat_wxyz"]); c, s = math.cos(yc), math.sin(yc); p = st["pos"]
    ty = math.radians(t["yaw_deg"]); ct, sn = math.cos(ty), math.sin(ty)
    IX, IY = t["inner"][0] / 2, t["inner"][1] / 2; worst = -1e9
    for u in (-COVER[0] / 2, COVER[0] / 2):
        for v in (-COVER[1] / 2, COVER[1] / 2):
            x, y = p[0] + c * u - s * v - t["center_xy"][0], p[1] + s * u + c * v - t["center_xy"][1]
            a, b = ct * x + sn * y, -sn * x + ct * y
            worst = max(worst, abs(a) - IX, abs(b) - IY)
    return 1000.0 * worst


def in_tray(row, spec):
    lo, hi = TOL["low_mm"]
    return (inside_tray(row, spec) <= 0.0 and float(row.get("cover_tilt_deg", 90)) < TOL["tilt_deg"]
            and lo <= float(row.get("tray_low_mm", 1e3)) <= hi and touching(row, "cover") == {"tray"})


def dropped(row):
    return any(n == "bench_mat" or "Ground" in n or "floor" in n.lower() for n in touching(row, "cover"))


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
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["cover"]["pos"]) - np.array(r0["parts"]["cover"]["pos"]))) / dt
    last = trace[-1]; final = {}
    lo, hi = TOL["low_mm"]
    final["in_tray"] = {"ok": bool(inside_tray(last, spec) <= 0.0 and lo <= float(last.get("tray_low_mm", 1e3)) <= hi),
                        "worst_corner_outside_mm": round(inside_tray(last, spec), 1), "tray_low_mm": last.get("tray_low_mm")}
    final["flat"] = {"ok": bool(float(last.get("cover_tilt_deg", 90)) < TOL["tilt_deg"]), "tilt_deg": last.get("cover_tilt_deg")}
    tc = touching(last, "cover")
    final["touches_only_tray"] = {"ok": tc == {"tray"}, "touching": sorted(tc)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if not in_tray(r, spec) or r.get("_lin", 0.0) >= TOL["still_lin_mps"] or r.get("attached"):
            hold_ok = False; bad = {"t": r["t"], "in_tray": in_tray(r, spec), "touching": sorted(touching(r, "cover")),
                                    "v_mps": round(r.get("_lin", 0.0), 4)}
            break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    td = next((r["t"] for r in trace if dropped(r)), None)
    final["not_dropped"] = {"ok": td is None, "first_drop_t": td}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: int(r.get("clips_let_go", 0)) >= 1,
             lambda r: "phone" not in touching(r, "cover") and (float(r.get("cover_low_mm", 0)) >= TOL["off_low_mm"]
                                                              or float(r.get("off_phone_mm", 0)) >= TOL["off_center_mm"]),
             lambda r: in_tray(r, spec)]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
