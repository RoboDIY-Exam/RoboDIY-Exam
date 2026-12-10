#!/usr/bin/env python3
"""Verifier of fixture-changeover-with-clamp-bolt: judges the recorded live episode from its files, with no learned judge
and nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success =
  clamp_opened           the clamp bolt was loosened >= 360 deg (in its own opening direction) at some time, which freed
                         the declared pad lock;
  shim_seated            shim's lowest point within 0.6 mm above (and no more than 1.0 mm below) the slot floor, inside
                         the slot, tilt < 3 deg;
  shim_clamped           at the end the clamp bolt is within 30 deg of its seat, the pad lock is engaged, and it was
                         (last) engaged while the shim was seated;
  pin_inserted           pin top 12.0 +- 0.3 mm above the counterbore floor, axis within 0.3 mm, tilt < 2 deg;
  clamp_pocket_undamaged the robot/tool never pressed on the clamp boss with > 150 N (median over any 0.1 s window);
  released, still, hold_1s_final   no robot/tool contact with the shim, the pin or the clamp bolt, no vacuum; shim and pin
                         still (pose finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s); all of the above for the last >= 1 s;
  no_part_dropped        no part touched the floor (> 0.5 N), never below the bench;
  physics_integrity      parts dynamic with gravity; no joint references a part.

Stages (in order, each a state of the world): clamp bolt opened, shim seated, shim clamped, pin set to height, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"shim_floor_mm": 0.6, "shim_below_floor_mm": 1.0, "shim_tilt_deg": 3.0, "pin_height_mm": 0.3, "pin_lateral_mm": 0.3, "pin_tilt_deg": 2.0,
       "clamp_open_deg": 360.0, "clamp_tight_deg": 30.0, "clamp_boss_force_N": 150.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["clamp bolt opened", "shim seated", "shim clamped", "pin set to height", "done"]
PARTS = ["shim", "pin"]


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_deg(q):
    return math.degrees(math.acos(max(-1., min(1., R(q)[2, 2]))))


def state_preds(row, spec):
    out = {}
    lc = spec["locator"]; sh = spec["shim"]; Lx, Ty, Hz = sh["size"]
    s = row["parts"]["shim"]; p = np.array(s["pos"]); Rm = R(s["quat_wxyz"])
    corners = [p + Rm @ np.array([sx * Lx / 2, sy * Ty / 2, -Hz / 2]) for sx in (-1, 1) for sy in (-1, 1)]
    bottom = min(c[2] for c in corners)
    dz = (bottom - lc["slot_floor_z"]) * 1000
    cx, cy = lc["center_xy"]
    inside = all(abs(c[0] - cx) <= lc["slot_length"] / 2 + 1e-4 and abs(c[1] - cy) <= lc["slot_width"] / 2 + 3e-4 for c in corners)
    out["shim_seated"] = {"ok": bool(dz <= TOL["shim_floor_mm"] and dz >= -TOL["shim_below_floor_mm"] and inside and tilt_deg(s["quat_wxyz"]) < TOL["shim_tilt_deg"]),
                          "bottom_above_floor_mm": round(dz, 3), "inside_slot": bool(inside), "tilt_deg": round(tilt_deg(s["quat_wxyz"]), 3)}
    bd = row.get("bolt_deg", 0.0)
    out["shim_clamped"] = {"ok": bool(row.get("pad_released_once") and row.get("pad_locked") and row.get("lock_shim_seated") and bd <= TOL["clamp_tight_deg"]),
                           "bolt_deg": bd, "pad_locked": row.get("pad_locked"), "pad_was_released": row.get("pad_released_once"),
                           "shim_seated_when_locked": row.get("lock_shim_seated"), "n_lock": row.get("n_lock"), "thread_hand": spec["clamp"]["thread_hand"]}
    bo = spec["boss"]; pn = row["parts"]["pin"]; c = np.array(pn["pos"]); Rp = R(pn["quat_wxyz"])
    lat = math.hypot(c[0] - bo["center_xy"][0], c[1] - bo["center_xy"][1]) * 1000
    pt = c + Rp @ np.array([0, 0, spec["pin"]["length"] / 2])
    prot = (pt[2] - bo["cb_floor_z"]) * 1000; tgt = 1000 * spec["pin"]["target_protrusion"]
    out["pin_inserted"] = {"ok": bool(abs(prot - tgt) <= TOL["pin_height_mm"] and lat < TOL["pin_lateral_mm"] and tilt_deg(pn["quat_wxyz"]) < TOL["pin_tilt_deg"]),
                           "protrusion_mm": round(prot, 3), "target_mm": tgt, "lateral_mm": round(lat, 3), "tilt_deg": round(tilt_deg(pn["quat_wxyz"]), 3)}
    return out


def touching(row):
    return [k for k in row.get("contacts", {}) if any(pp in k for pp in PARTS + ["clamp_bolt"]) and ("tool:" in k or "robot:" in k)]


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    events = json.loads((ep / "events.json").read_text()) if (ep / "events.json").exists() else []
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    # stillness from the recorded POSES (finite differences between consecutive 30 Hz samples): the PhysX velocity
    # readback of a part clamped by a spring shoe can report a constant non-zero velocity while the pose does not change
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin, ang = 0.0, 0.0
        for k in PARTS:
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_fd_lin"], r1["_fd_ang"] = lin, ang
    last = trace[-1]
    final = state_preds(last, spec)
    bmax = max(r.get("bolt_deg", 0.0) for r in trace)
    final["clamp_opened"] = {"ok": bool(bmax >= TOL["clamp_open_deg"] and any(e.get("kind") == "pad_lock_released" for e in events)),
                             "max_open_deg": round(bmax, 2), "thread_hand": spec["clamp"]["thread_hand"],
                             "first_open_t": next((r["t"] for r in trace if r.get("bolt_deg", 0.0) >= TOL["clamp_open_deg"]), None)}
    tch = touching(last)
    final["released"] = {"ok": bool(not tch and not last.get("vacuum") and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(last.get("_fd_lin", 0) < TOL["still_lin_mps"] and last.get("_fd_ang", 0) < TOL["still_ang_rps"]),
                      "max_lin_mps": round(float(last.get("_fd_lin", 0)), 5), "max_ang_rps": round(float(last.get("_fd_ang", 0)), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        sp_ = state_preds(r, spec)
        if touching(r) or r.get("_fd_lin", 0) >= TOL["still_lin_mps"] or r.get("_fd_ang", 0) >= TOL["still_ang_rps"] or not all(v["ok"] for v in sp_.values()):
            hold_ok = False; bad = {"t": r["t"], "failed": [k for k, v in sp_.items() if not v["ok"]], "contacts": touching(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    fs = []
    for r in trace:
        f, pr = 0.0, None
        for k, v in r.get("contacts", {}).items():
            if ("tool:" in k or "robot:" in k) and "clamp_boss" in k and v["F"] > f:
                f, pr = v["F"], {"t": r["t"], "pair": k, "z": v["z"]}
        fs.append((f, pr))
    fmax, where = 0.0, None
    for i in range(len(fs) - 2):
        med = sorted(x[0] for x in fs[i:i + 3])[1]
        if med > fmax:
            fmax, where = med, fs[i + 1][1]
    final["clamp_pocket_undamaged"] = {"ok": bool(fmax <= TOL["clamp_boss_force_N"]), "peak_force_N_0p1s_median": round(fmax, 2), "at": where,
                                       "raw_single_sample_max_N": round(max([f for f, _ in fs] or [0.0]), 2)}
    floor_touch = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if "floor" in k and any(p in k for p in PARTS) and v["F"] > TOL["floor_contact_N"]})
    zmin = {k: min(r["parts"][k]["pos"][2] for r in trace) for k in PARTS}
    dropped = bool(floor_touch) or any(z < spec["worktop_z"] - 0.05 for z in zmin.values())
    final["no_part_dropped"] = {"ok": bool(not dropped), "floor_contacts": floor_touch, "min_z": {k: round(v, 4) for k, v in zmin.items()}}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and not j.get("enabled") for j in joints), "parts": parts, "joints": joints}
    order = ["clamp_opened", "shim_seated", "shim_clamped", "pin_inserted", "clamp_pocket_undamaged", "released", "still", "hold_1s_final",
             "no_part_dropped", "physics_integrity"]
    preds = {k: final[k] for k in order}
    success = bool(all(v["ok"] for v in preds.values()))
    conds = [lambda r: r.get("bolt_deg", 0.0) >= TOL["clamp_open_deg"], lambda r: state_preds(r, spec)["shim_seated"]["ok"],
             lambda r: state_preds(r, spec)["shim_clamped"]["ok"], lambda r: state_preds(r, spec)["pin_inserted"]["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    locks = [{k: e.get(k) for k in ("kind", "t", "bolt_deg", "pad_s_mm", "pad_force_N")} for e in events if e.get("kind", "").startswith("pad_lock")]
    return {"success": success, "predicates": preds, "stages": stages, "pad_lock_events": locks, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
