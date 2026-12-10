#!/usr/bin/env python3
"""Verifier of reset-button-in-a-pinhole: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: button_in_mm (how
far the reset button is pushed in), hold_s (how long it has been held at least 0.45 mm in without a break),
router_reset (latched once the hold reached 3 s).

Success = the router counted a reset (the button held at least 0.45 mm in for 3 s without a break) AND the button was
never pressed with more than 20 N (median over any 0.1 s window of the 30 Hz contact log, robot and tools on the
button) AND the router was not moved (its centre within 10 mm of where it lay, tilted less than 3 deg) AND, for the last
>= 1 s, the button is out again (less than 0.1 mm in), nothing of the robot or its tool touches the router or the
button, no vacuum hold, and the router is still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND the router never touched the floor
AND physics integrity (parts dynamic with gravity at the end; every joint on a part is declared).

Stages (in order, each a state of the world): button reached (0.1 mm in), button pressed (0.45 mm in), held for 3 s,
done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"pressed_mm": 0.45, "reached_mm": 0.1, "out_mm": 0.1, "max_force_N": 20.0, "force_window_s": 0.1, "router_move_mm": 10.0,
       "router_tilt_deg": 3.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["button reached", "button pressed", "held for 3 s", "done"]
PARTS = ("router",)


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def robot_on(row, names):
    """Contact pairs of the robot (or its tool) with any of `names` that carry a force (> 5 mN), and their force sum."""
    keys, f = [], 0.0
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > 0.005:
            keys.append(k); f += ff
    return keys, f


def router_in_place(row, spec):
    r = row["parts"]["router"]; p = r["pos"]; c = spec["router"]["center_xy"]
    d = math.hypot(p[0] - c[0], p[1] - c[1]) * 1000; tl = tilt_deg(r["quat_wxyz"])
    return {"ok": bool(d <= TOL["router_move_mm"] and tl < TOL["router_tilt_deg"]), "moved_mm": round(d, 2), "tilt_deg": round(tl, 2)}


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
    last = trace[-1]; final = {}
    final["router_reset"] = {"ok": bool(any(r.get("router_reset") for r in trace)), "longest_hold_s": round(max(float(r.get("hold_s", 0.0)) for r in trace), 2)}
    # pressing force on the button: the median over every 0.1 s window (3 rows at 30 Hz)
    fs = [robot_on(r, ("button",))[1] for r in trace]; n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["button_not_broken"] = {"ok": bool(peak <= TOL["max_force_N"]), "peak_median_force_N": round(peak, 2)}
    final["router_in_place"] = router_in_place(last, spec)
    final["button_out"] = {"ok": bool(float(last.get("button_in_mm", 0.0)) < TOL["out_mm"]), "button_in_mm": last.get("button_in_mm")}
    tch, _ = robot_on(last, ("router", "button"))
    final["released"] = {"ok": bool(not tch and not last.get("vacuum") and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(last.get("_lin", 0) < TOL["still_lin_mps"] and last.get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(last.get("_lin", 0), 5), "ang_rps": round(last.get("_ang", 0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_, _ = robot_on(r, ("router", "button"))
        if k_ or float(r.get("button_in_mm", 0.0)) >= TOL["out_mm"] or not router_in_place(r, spec)["ok"] \
                or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "button_in_mm": r.get("button_in_mm")}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "router" in k.split("|") and "floor" in k and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("button_in_mm", 0.0)) >= TOL["reached_mm"],
             lambda r: float(r.get("button_in_mm", 0.0)) >= TOL["pressed_mm"],
             lambda r: bool(r.get("router_reset"))]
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
