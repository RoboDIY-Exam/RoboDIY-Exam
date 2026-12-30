#!/usr/bin/env python3
"""Verifier of valve-service-with-vent-plug: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success requires the ordered service stages, fitted and released parts, intact materials and physics integrity.
The pose and head-angle comparisons allow for measurement and settling at the stated service tolerances.

Stages (in order, each a state of the world): vent plug opened, bonnet released (clamp released and both noses withdrawn), old gasket in the
bin, new gasket seated, bonnet retained, screws tight, vent plug closed, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# Fixed tolerances. Individual spring, flange and pressure ratings come from the episode record.
TOL = {"catch_play_mm": 1., "gasket_axis_mm": 0.4, "gasket_floor_mm": 0.4, "gasket_tilt_deg": 1.5, "cover_seat_mm": 0.4, "cover_axis_mm": 1.0, "cover_tilt_deg": 1.0,
       "cover_yaw_deg": 5.0, "screw_tight_deg": 30.0, "tab_error_deg": 8.0, "jaw_N": 16.0, "trapped_tab_N": 2.0, "lift_offset_mm": 7.0, "vent_open_deg": 360.0, "vent_tight_deg": 30.0, "vent_boss_force_N": 150.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.5, "touch_gasket_N": 0.05}
STAGES = ["vent plug opened", "bonnet released", "old gasket in the bin", "new gasket seated", "bonnet retained", "screws tight",
          "vent plug closed", "done"]
G_T, COVER_T = 0.0025, 0.008


# Small reading allowances, in addition to the nominal service tolerances above.
FIT_MM, TILT_DEG, INDEX_DEG, THREAD_DEG = .05, .1, .2, .1


def yaw_deg(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def tilt_deg(q):
    w, x, y, z = q
    # This ratio is unchanged by rounding the quaternion's length or reversing its sign.
    return math.degrees(2 * math.atan2(math.hypot(x, y), math.hypot(w, z)))


def touches(row, things, by):
    """Contact pairs of the row between one of things and a body whose name starts with one of by, from the touch limit on."""
    out = []
    for k, v in row.get("contacts", {}).items():
        names = set(k.split("|")); lim = TOL["touch_gasket_N"] if names & {"old_gasket", "new_gasket"} else TOL["touch_N"]
        if names & set(things) and any(n.startswith(by) for n in names) and v["F"] >= lim:
            out.append(k)
    return out


def state_preds(row, spec):
    v = spec["valve"]; C = np.array(v["center_xy"]); out = {}
    og = row["parts"]["old_gasket"]; p = np.array(og["pos"]); b = spec["bin"]; B = np.array(b["center_xy"])
    fit_m = FIT_MM / 1000.
    inside = (abs(p[0] - B[0]) <= b["inner"][0] / 2 + fit_m and
              abs(p[1] - B[1]) <= b["inner"][1] / 2 + fit_m and
              p[2] <= b["floor_z"] + b["wall_h"] + fit_m)
    out["old_gasket_in_bin"] = {"ok": bool(inside), "offset_from_bin_centre_mm": [round((p[0] - B[0]) * 1000, 1), round((p[1] - B[1]) * 1000, 1)],
                                "height_above_bin_floor_mm": round((p[2] - b["floor_z"]) * 1000, 1)}
    ng = row["parts"]["new_gasket"]; p = np.array(ng["pos"])
    lat = float(np.linalg.norm(p[:2] - C)) * 1000; dz = (p[2] - G_T / 2 - v["groove"]["floor_z"]) * 1000
    tl = tilt_deg(ng["quat_wxyz"]); tl = min(tl, 180.0 - tl)          # the ring has no upper side
    out["new_gasket_seated"] = {"ok": bool(lat <= TOL["gasket_axis_mm"] + FIT_MM and abs(dz) <= TOL["gasket_floor_mm"] + FIT_MM and tl <= TOL["gasket_tilt_deg"] + TILT_DEG),
                                "axis_offset_mm": round(lat, 3), "bottom_above_groove_floor_mm": round(dz, 3), "tilt_deg": round(tl, 3)}
    err = row.get("_tab_error_deg")
    out["tab_registered"] = {"ok": err is not None and err <= TOL["tab_error_deg"] + INDEX_DEG, "error_deg": err}
    catches = row["bonnet_catches"]
    play = (TOL["catch_play_mm"] + FIT_MM) / 1000.
    out["bonnet_catches_home"] = {
        "ok": all(not detent and abs(c["bolt_m"]) <= play and abs(c["handle_m"]) <= play
                  for detent, c in zip(row["_catch_detents"], catches)),
        "bolt_mm": [round(1000*c["bolt_m"], 3) for c in catches],
        "handle_mm": [round(1000*c["handle_m"], 3) for c in catches]}
    cv = row["parts"]["cover"]; p = np.array(cv["pos"])
    lat = float(np.linalg.norm(p[:2] - C)) * 1000; dz = (p[2] - COVER_T / 2 - v["seat_z"]) * 1000; tl = tilt_deg(cv["quat_wxyz"])
    dy = (yaw_deg(cv["quat_wxyz"]) - v["yaw_deg"] + 180.0) % 360.0 - 180.0; dy = min(abs(dy), abs(abs(dy) - 180.0))
    out["cover_closed"] = {"ok": bool(lat <= TOL["cover_axis_mm"] + FIT_MM and abs(dz) <= TOL["cover_seat_mm"] + FIT_MM and tl <= TOL["cover_tilt_deg"] + TILT_DEG and dy <= TOL["cover_yaw_deg"] + INDEX_DEG),
                           "axis_offset_mm": round(lat, 3), "bottom_above_seat_mm": round(dz, 3), "tilt_deg": round(tl, 3), "yaw_off_deg": round(dy, 2)}
    sd = row.get("screw_deg", [0.0, 0.0])
    out["screws_tight"] = {"ok": bool(row.get("clamp_released_once") and row.get("clamp") and all(a <= TOL["screw_tight_deg"] + THREAD_DEG for a in sd)),
                           "screw_deg": sd, "screw_max_deg": row.get("screw_max_deg"), "clamp_engaged": row.get("clamp"), "clamp_was_released": row.get("clamp_released_once")}
    vd = row.get("vent_deg", 0.0); vm = row.get("vent_max_deg", 0.0)
    out["vent_closed"] = {"ok": bool(vm >= TOL["vent_open_deg"] - THREAD_DEG and vd <= TOL["vent_tight_deg"] + THREAD_DEG), "vent_deg": vd, "vent_max_deg": vm,
                          "thread_hand": spec["vent"]["thread_hand"]}
    return out


def rotation(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def material_peaks(trace, spec):
    """Replay damage from actual body poses, head rotation and per-carriage pair N."""
    gasket = spec["gasket"]
    v = spec["valve"]
    notch_yaw = v["yaw_deg"] + v["groove"]["notch"]["register_deg"]
    phase = math.radians(gasket["tab_deg"])
    rx, ry = math.cos(phase), math.sin(phase)
    loads = []
    joint = None
    heights = []
    midpoint = np.mean(spec["cover"]["strap_rivets_m"], axis=0)
    for r in trace:
        ring = r["parts"]["new_gasket"]
        w, x, y, z = ring["quat_wxyz"]
        dx = (1 - 2*(y*y + z*z))*rx + 2*(x*y - w*z)*ry
        dy = 2*(x*y + w*z)*rx + (1 - 2*(x*x + z*z))*ry
        error = abs((math.degrees(math.atan2(dy, dx)) - notch_yaw + 180.) % 360. - 180.)
        r["_tab_error_deg"] = error
        left = right = cover_push = support = insert_load = 0.
        for pair, reading in r["contacts"].items():
            names = pair.split("|")
            if "seat_insert" in names and any(n.startswith(("tool:", "robot:")) for n in names):
                insert_load += reading["N"]
            if "new_gasket" not in names:
                continue
            other = names[1 - names.index("new_gasket")]
            if other.endswith("/left"):
                left += reading["N"]
            elif other.endswith("/right"):
                right += reading["N"]
            elif other == "cover":
                cover_push = reading["N"]
            elif other in ("valve", "seat_insert"):
                support += reading["N"]
        near = math.dist(ring["pos"][:2], v["center_xy"]) < v["recess_r"]
        cover = r["parts"]["cover"]["pos"]
        over_seat = (math.dist(cover[:2], v["center_xy"]) < .005 and
                     abs(cover[2] - COVER_T/2 - v["seat_z"]) < .005)
        drawdown = [720. - min(720., max(0., angle)) for angle in r["screw_deg"]]
        lead = abs(drawdown[0] - drawdown[1]) if over_seat and r["clamp_released_once"] else 0.
        release = [min(300., max(0., a)) for a in r["screw_deg"]]
        opening = abs(release[1] - release[0]) if not r["clamp_released_once"] else 0.
        offset = 0.
        heights = (heights + [cover[2]])[-3:]
        if r["attached"] == "cover":
            if joint != r["cup_joint"]:
                joint = r["cup_joint"]
                first_z = sorted(heights)[len(heights)//2]
            if cover[2] > first_z + .001:
                lip = np.array(r["hand_pos"]) + rotation(r["hand_quat"]) @ r["cup_lip_hand_m"]
                local = rotation(r["parts"]["cover"]["quat_wxyz"]).T @ (lip - cover)
                offset = 1000. * float(np.linalg.norm(local[:2] - midpoint))
        else:
            joint = None
        # The signed resultant acts on the first body in each recorded pair.
        plug_z = sum(vec[2] if pair.startswith("vent_plug|") else -vec[2]
                     for pair, vec in r["vent_pair_vectors_N"].items())
        loads.append((left + right if left and right else 0.,
                      cover_push if near and support and error > TOL["tab_error_deg"] + INDEX_DEG else 0., lead, opening, offset, max(0., -plug_z), insert_load))
    a = np.array(loads)
    return np.median(np.stack((a[:-2], a[1:-1], a[2:])), axis=0).max(axis=0)


def replay_catches(trace, spec):
    """Recover detents from lever travel, and overloads from each independent contact channel."""
    detents = [False, False]
    peaks = [0., 0.]
    windows = [[], []]
    both_clear = None
    for row in trace:
        for k, cam in enumerate(spec["catches"]):
            lever = row["bonnet_catches"][k]["handle_m"] * cam["release_sign"]
            if lever >= cam["open_stroke"]:
                detents[k] = True
            elif -lever >= cam["close_stroke"]:
                detents[k] = False
            label = f"catch_handle{k}"
            load = sum(v["N"] for key, v in row["contacts"].items()
                       if label in key.split("|") and any(n.startswith(("tool:", "robot:")) for n in key.split("|")))
            window = windows[k]
            window.append(load)
            if len(window) == 3:
                peaks[k] = max(peaks[k], sorted(window)[1])
                del window[0]
        row["_catch_detents"] = tuple(detents)
        row["_catches_clear"] = all(detents) and all(abs(c["bolt_m"]-.013) <= (TOL["catch_play_mm"] + FIT_MM) / 1000. for c in row["bonnet_catches"])
        if both_clear is None and row["_catches_clear"]:
            both_clear = row["t"]
    return both_clear, peaks


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    has_tab = "tab_deg" in spec["gasket"]
    ratings = {k: spec["screws"][k] for k in ("release_lead_deg", "flange_lead_deg") if k in spec["screws"]}
    if "collar_N" in spec["vent"] and "insert_N" in spec["valve"]:
        ratings.update(vent_thrust_N=spec["vent"]["collar_N"], insert_N=spec["valve"]["insert_N"])
    elif ("collar_N" not in spec["vent"] and "insert_N" not in spec["valve"]
          and not {"vent.collar_N", "valve.insert_N"}.intersection(spec.get("hidden", []))):
        # Before the pressure switches were fitted both load ratings were fixed.
        ratings.update(vent_thrust_N=60., insert_N=24.)
    limits = {**TOL, **ratings}
    cams = spec.get("catches", [])
    cam_fields = {"release_sign", "open_stroke", "close_stroke", "leaf_limit_N"}
    recorded_catches = (len(cams) == 2 and all(cam_fields <= cam.keys() for cam in cams)
                        and all(len(r.get("bonnet_catches", [])) == 2 and
                                all("bolt_m" in c and "handle_m" in c for c in r["bonnet_catches"])
                                for r in trace))
    if not recorded_catches or len(ratings) != 4 or "register_deg" not in spec["valve"]["groove"]["notch"] or len(trace) < 40 or "drive_pocket_deg" not in spec["valve"]["groove"]["notch"] or not has_tab or "strap_rivets_m" not in spec["cover"] or any("cup_joint" not in row or "vent_pair_vectors_N" not in row for row in trace):
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace), "indexed_seal_record": has_tab, "catch_record": recorded_catches}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": limits}
    parts = ["cover", "old_gasket", "new_gasket"]
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in ("cover", "new_gasket"):
            q0 = np.asarray(r0["parts"][k]["quat_wxyz"], dtype=float)
            q1 = np.asarray(r1["parts"][k]["quat_wxyz"], dtype=float)
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            # Rounded, non-unit quaternions and q/-q denote the same resting pose.
            q0 /= np.linalg.norm(q0)
            q1 /= np.linalg.norm(q1)
            if q0 @ q1 < 0:
                q1 = -q1
            angle = 4 * math.atan2(np.linalg.norm(q1 - q0), np.linalg.norm(q1 + q0))
            ang = max(ang, angle / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    both_clear, catch_peaks = replay_catches(trace, spec)
    peaks = material_peaks(trace, spec)
    final = state_preds(trace[-1], spec)
    final["bonnet_catches_released"] = {"ok": both_clear is not None, "first_both_clear_s": both_clear}
    leaf_limits = [cam["leaf_limit_N"] for cam in spec["catches"]]
    final["catch_leaves_intact"] = {"ok": all(a <= b for a,b in zip(catch_peaks, leaf_limits)),
                                    "peak_pair_push_N": catch_peaks, "limits_N": leaf_limits}
    def touching(r):
        return touches(r, parts + ["vent_plug", "catch_handle0", "catch_handle1", "catch_bolt0", "catch_bolt1"], ("tool:", "robot:"))
    tch = touching(trace[-1])
    final["released"] = {"ok": bool(not tch and not trace[-1].get("vacuum") and not trace[-1].get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for i, r in enumerate(win):
        sp_ = state_preds(r, spec)
        # The velocity ending at the first pose describes motion before the hold.
        moving = i > 0 and (r["_lin"] >= TOL["still_lin_mps"] or r["_ang"] >= TOL["still_ang_rps"])
        if touching(r) or moving or r.get("vacuum") or r.get("attached") or not all(v["ok"] for v in sp_.values()):
            hold_ok = False; bad = {"t": r["t"], "failed": [k for k, v in sp_.items() if not v["ok"]], "contacts": touching(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k in touches(r, parts, ("floor",))})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    vmax = max(r.get("vent_deg", 0.0) for r in trace)
    final["vent_opened"] = {"ok": bool(vmax >= TOL["vent_open_deg"] - THREAD_DEG), "max_open_deg": round(vmax, 2), "thread_hand": spec["vent"]["thread_hand"],
                            "first_open_t": next((r["t"] for r in trace if r.get("vent_deg", 0.0) >= TOL["vent_open_deg"] - THREAD_DEG), None)}
    fs = []
    for r in trace:
        f, top, pr = 0.0, 0.0, None                          # the pushes of the hand, the fingers and the tool added up
        for k, v in r.get("contacts", {}).items():
            names = k.split("|"); n = v.get("N", v["F"])      # records older than platform 0.5.0 have no N
            if "vent_boss" in names and any(b.startswith(("tool:", "robot:")) for b in names):
                f += n
                if n > top: top, pr = n, {"t": r["t"], "pair": k, "z": v["z"]}
        fs.append((f, pr))
    fmax, where, first_over = 0.0, None, None
    for i in range(len(fs) - 2):
        med, sample = sorted(fs[i:i + 3], key=lambda item: item[0])[1]
        if med > fmax:
            fmax, where = med, sample
        if first_over is None and med > TOL["vent_boss_force_N"]:
            first_over = trace[i + 2]["t"]
    final["vent_pocket_undamaged"] = {"ok": bool(fmax <= TOL["vent_boss_force_N"]), "peak_force_N_0p1s_median": round(fmax, 2), "at": where, "first_over_s": first_over,
                                      "raw_single_sample_max_N": round(max([f for f, _ in fs] or [0.0]), 2)}
    for peak, (key, threshold) in zip(peaks, (("seal_skin_intact", "jaw_N"), ("tab_intact", "trapped_tab_N"),
                                             ("flange_intact", "flange_lead_deg"), ("retainer_intact", "release_lead_deg"),
                                             ("facing_intact", "lift_offset_mm"), ("vent_thrust_collar_intact", "vent_thrust_N"),
                                             ("seat_insert_intact", "insert_N"))):
        allowance = FIT_MM if threshold == "lift_offset_mm" else 0.
        final[key] = {"ok": bool(peak <= limits[threshold] + allowance), "peak_0p1s_median": round(float(peak), 3), "limit": limits[threshold]}
    pa = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(pa) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in pa.values())
                                  and all(j.get("declared") for j in joints), "parts": pa, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    sp = lambda r, k: state_preds(r, spec)[k]["ok"]
    conds = [lambda r: r.get("vent_deg", 0.0) >= TOL["vent_open_deg"] - THREAD_DEG, lambda r: bool(r.get("clamp_released_once") and not r["clamp"] and r["_catches_clear"]),
             lambda r: sp(r, "old_gasket_in_bin"), lambda r: sp(r, "new_gasket_seated"), lambda r: sp(r, "cover_closed") and sp(r, "bonnet_catches_home"),
             lambda r: sp(r, "screws_tight"), lambda r: sp(r, "vent_closed")]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    success = success and t_prev is not None
    stages.append({"name": "done", "ok": success, "t": tf if success else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": limits, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
