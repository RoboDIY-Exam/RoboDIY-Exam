#!/usr/bin/env python3
"""Verifier of prepare-the-digestion-run: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the used (brown) stir bar lies in the wash tray AND the clean (white) one on the floor of the vessel's bore AND
the cap, unscrewed, lies in the green tray AND the open tube hangs upright in the vessel, its collar on the holder ring,
and was never tilted, let fall or pressed on the way AND the lid is back on its seat AND both screws are tight again after
having been loosened, each by a full turn or more with the lid on its seat AND the robot never pressed on the vessel with
more than 25 N AND all of this held for the last
>= 1 s with everything released and still AND nothing ever touched the floor AND physics integrity (parts dynamic with
gravity, every joint on a part declared). The numbers are in TOL, the same as in instruction.md.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# Published ratings. Small comparison allowances cover pose and encoder resolution.
TOL = {"rack_yield_mm": 1.25, "bar_margin_mm": 2.0, "bar_floor_mm": 5.0, "cap_floor_mm": 4.0, "tube_axis_mm": 2.0, "tube_seat_mm": 1.0, "tube_tilt_deg": 3.0,
       "open_tilt_deg": 15.0, "tube_fall_mps": 0.05, "tube_press_N": 25.0, "vessel_force_N": 25.0,
       "lid_seat_mm": 0.4, "lid_axis_mm": 1.0, "lid_tilt_deg": 1.0, "lid_yaw_deg": 6.0, "screw_tight_deg": 30.0, "screw_turn_deg": 360.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.04, "floor_contact_N": 0.5,
       "guide_yield_mm": [2.2, 1.8], "keeper_proof_mm": 0.22, "seal_split_mm": .14, "glass_load_N": 14., "cap_release_kpa": 12.}
POSE_MM = 0.1
POSE_M = POSE_MM / 1000
ANGLE_DEG = 0.1
ENCODER_DEG = 0.3        # compliance at the mechanical stop
FORCE_N = 0.05           # comparison allowance at the 25 N vessel rating
STAGES = ["lid screws loosened", "used stir bar out of the vessel", "used stir bar in the wash tray", "clean stir bar in the vessel",
          "sample tube out of the rack", "cap unscrewed", "cap in the green tray", "open tube in the holder ring", "lid closed", "screws tight", "done"]
PARTS = ("old_bar", "clean_bar", "lid", "tube", "cap")
LID_T, COLLAR_Z, CAP_R, CAP_H = 0.008, 0.060, 0.0125, 0.020      # as in scene.py


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, R(q)[2, 2]))))


def yaw(q):
    return math.degrees(math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))


def in_tray(p, tray, margin=0.0):
    d = [abs(p[i] - tray["center_xy"][i]) for i in (0, 1)]
    return all(d[i] <= tray["inner"][i] / 2 - margin + POSE_M for i in (0, 1)) and tray["floor_z"] - 0.001 <= p[2] <= tray["floor_z"] + tray["wall_h"] + POSE_M


def used_bar(row, spec):
    p = row["parts"]["old_bar"]["pos"]; t = spec["wash_tray"]
    return {"ok": bool(in_tray(p, t, TOL["bar_margin_mm"] / 1000)), "offset_mm": [round(1000 * (p[i] - t["center_xy"][i]), 1) for i in (0, 1)], "above_floor_mm": round(1000 * (p[2] - t["floor_z"]), 2)}


def clean_bar(row, spec):
    p = row["parts"]["clean_bar"]["pos"]; v = spec["vessel"]
    rad = math.hypot(p[0] - v["center_xy"][0], p[1] - v["center_xy"][1]); dz = 1000 * (p[2] - v["floor_z"])
    return {"ok": bool(rad <= v["bore_d"] / 2 + POSE_M and -POSE_MM <= dz <= TOL["bar_floor_mm"] + POSE_MM), "off_axis_mm": round(1000 * rad, 2), "centre_above_floor_mm": round(dz, 2)}


def cap_in_tray(row, spec):
    c = row["parts"]["cap"]; p = np.array(c["pos"]); ax = R(c["quat_wxyz"])[:, 2]; t = spec["cap_tray"]; mid = p + ax * CAP_H / 2
    low = min(p[2], p[2] + CAP_H * ax[2]) - CAP_R * math.sqrt(max(0.0, 1 - ax[2] ** 2))         # its lowest point, lying any way
    cap = spec["cap"]
    if "flange_r" in cap:
        low = min(low, p[2] + min(cap["flange_bottom"]*ax[2], cap["flange_top"]*ax[2])
                  - cap["flange_r"]*math.sqrt(max(0., 1.-ax[2]**2)))
    inside = all(abs(mid[i] - t["center_xy"][i]) <= t["inner"][i] / 2 + POSE_M for i in (0, 1))
    return {"ok": bool(not row["cap_thread"] and inside and abs(low - t["floor_z"]) <= (TOL["cap_floor_mm"] + POSE_MM) / 1000), "unscrewed": not row["cap_thread"],
            "offset_mm": [round(1000 * (mid[i] - t["center_xy"][i]), 1) for i in (0, 1)], "lowest_above_floor_mm": round(1000 * (low - t["floor_z"]), 2)}


def check_keeper(trace, spec):
    """Proof belongs to this engagement. Losing angular coverage or lifting out
    cancels it. Both the pointer lift and the collar-to-keeper contact are recorded."""
    lower_clock = spec["holder"]["clock_deg"][1]
    v = spec["vessel"]
    proved = False
    # Check each end of each ear's outside edge against the actual slot azimuth,
    # including offset and tilt of the tube.
    tips = np.array([[.0135 * math.cos(math.radians(a+b)), .0135 * math.sin(math.radians(a+b)), COLLAR_Z+.003]
                     for a in (0,120,240) for b in (-7.,7.)])
    for row in trace:
        row["_keeper_proved"] = False
        tube = row["parts"]["tube"]
        if row["cap_thread"] or math.dist(tube["pos"][:2], v["center_xy"]) > COLLAR_Z + .0145:
            proved = False
            continue
        p = np.asarray(tube["pos"]) + tips @ R(tube["quat_wxyz"]).T
        xy = p[:, :2] - v["center_xy"]
        angles = np.degrees(np.arctan2(xy[:,1], xy[:,0]))
        offset = (angles - lower_clock + 60.) % 120. - 60.
        # Both corners must be in the same uninterrupted land.
        side = (angles - lower_clock) % 120.
        covered = np.all(abs(offset) >= 21. - ANGLE_DEG) and np.all(abs(side[::2]-side[1::2]) < 60.)
        hand = spec["holder"].get("ramp_hand")
        if hand:
            # Three of eight sectors on the handed end have a sloping underside.
            along = ((angles-lower_clock-21.) % 120. if hand > 0 else
                     (lower_clock-angles-21.) % 120.)
            covered = covered and np.all(along >= 3*78./8.-ANGLE_DEG) and np.all(along <= 78.+ANGLE_DEG)
        travel = row["guide_travel_mm"][1]
        underside = v["ring_z"] + .0065 - .0014 + travel/1000
        # The foot can swing off centre while the collar is engaged. Test the ears
        # at the moving underside, allowing a small contact/pose overlap.
        under_keeper = p[:,2].max() <= underside + .0005
        radial = np.linalg.norm(xy, axis=1)
        overlaps_land = np.all(radial >= .0092 - POSE_M) and np.linalg.norm(xy.mean(axis=0)) < .0145
        if not (covered and under_keeper and overlaps_land):
            proved = False
        elif (travel >= TOL["keeper_proof_mm"] - .005 and push(row, lambda n: n == "tube", "guide1") >= TOL["touch_N"] - .001
              and direct_load(row, "guide1") < TOL["touch_N"] + .001):
            proved = True
        row["_keeper_proved"] = bool(proved)


def tube_seated(row, spec):
    t = row["parts"]["tube"]; v = spec["vessel"]; c = np.array(t["pos"]) + R(t["quat_wxyz"])[:, 2] * COLLAR_Z
    lat = 1000 * math.hypot(c[0] - v["center_xy"][0], c[1] - v["center_xy"][1]); dz = 1000 * (c[2] - v["ring_z"]); tl = tilt(t["quat_wxyz"])
    return {"ok": bool(row["_keeper_proved"] and not row["cap_thread"] and lat <= TOL["tube_axis_mm"] + POSE_MM and abs(dz) <= TOL["tube_seat_mm"] + POSE_MM and tl <= TOL["tube_tilt_deg"] + ANGLE_DEG),
            "keeper_proved": row["_keeper_proved"], "axis_offset_mm": round(lat, 3), "collar_above_ring_mm": round(dz, 3), "tilt_deg": round(tl, 3)}


def lid_closed(row, spec):
    cv = spec["lid"]; hx, hy = spec["vessel"]["center_xy"]; c = row["parts"]["lid"]; p = c["pos"]
    lat = math.hypot(p[0] - hx, p[1] - hy) * 1000; dz = (p[2] - LID_T / 2 - cv["seat_z"]) * 1000; tl = tilt(c["quat_wxyz"])
    dy = abs((yaw(c["quat_wxyz"]) - cv["yaw_deg"] + 180.0) % 360.0 - 180.0); dy = min(dy, 180.0 - dy)
    return {"ok": bool(lat <= TOL["lid_axis_mm"] + POSE_MM and abs(dz) <= TOL["lid_seat_mm"] + POSE_MM and tl <= TOL["lid_tilt_deg"] + ANGLE_DEG and dy <= TOL["lid_yaw_deg"] + ANGLE_DEG),
            "axis_offset_mm": round(lat, 3), "bottom_above_seat_mm": round(dz, 3), "tilt_deg": round(tl, 3), "yaw_off_deg": round(dy, 2)}


def screws_tight(row, spec):
    sd = row["screw_deg"]
    return {"ok": bool(row["clamp_released_once"] and row["clamp"] and all(a <= TOL["screw_tight_deg"] + ENCODER_DEG for a in sd) and min(row["_tightened"]) >= TOL["screw_turn_deg"] - ENCODER_DEG),
            "screw_deg": sd, "screw_max_deg": row["screw_max_deg"], "tightened_with_lid_on_deg": row["_tightened"],
            "clamp_engaged": row["clamp"], "clamp_was_released": row["clamp_released_once"]}


def count_tightening(trace, spec):
    """row["_tightened"]: how far each screw has been turned the tightening way since the lid came back onto its seat."""
    turns = [0., 0.]
    previous = None
    hx, hy = spec["vessel"]["center_xy"]
    for r in trace:
        lid = r["parts"]["lid"]["pos"]
        # Taking the lid right out of its recess starts a new installation.
        if lid[2] - LID_T/2 > spec["vessel"]["rim_z"] + POSE_M or math.hypot(lid[0]-hx, lid[1]-hy) > spec["lid"]["recess_r"]:
            turns = [0., 0.]
        seated = lid_closed(r, spec)["ok"]
        if seated and previous is not None:
            turns = [max(0., t + a - b) for t, a, b in zip(turns, previous, r["screw_deg"])]
        previous = r["screw_deg"] if seated else None
        r["_tightened"] = turns


STATE = {"used_bar_in_wash_tray": used_bar, "clean_bar_in_vessel": clean_bar, "cap_in_green_tray": cap_in_tray, "tube_in_holder_ring": tube_seated,
         "lid_closed": lid_closed, "screws_tight": screws_tight}


def median_peak(f):
    """The largest median over any 0.1 s window (3 rows of the 30 Hz log) and its row."""
    m = [sorted(f[i:i + 3])[1] for i in range(len(f) - 2)] or [0.0]
    i = int(np.argmax(m)); return m[i], i + 1


def push(row, a, b):
    """The push (N: the vector sum, averaged over the row's 1/30 s) on body b of all bodies for which a(name) holds, added over
    the pairs. A record from before platform 0.5.0 has only F, which is never smaller."""
    return sum(v.get("N", v["F"]) for k, v in row.get("contacts", {}).items() for x, y in [k.split("|", 1)] if (a(x) and y == b) or (a(y) and x == b))


def robot(name):
    return name.startswith(("tool:", "robot:"))


def direct_load(row, body):
    pairs = row.get("vessel_tool_pair_N")
    if pairs is None:
        # Earlier records are sufficient when neither jaw touched. A combined
        # tool reading cannot certify a squeeze; report the missing measurement.
        for pair, contact in row.get("contacts", {}).items():
            a, b = pair.split("|")
            if ((a == body and b.startswith("tool:")) or (b == body and a.startswith("tool:"))) and contact["F"] > 0:
                return math.inf
        pairs = {}
    return (sum(value for key, value in pairs.items() if key.split("/")[0] == body)
            + push(row, lambda name: name.startswith("robot:"), body))


def part_loads(row):
    pairs = row.get("part_tool_pair_N")
    if pairs is not None:
        return {p: sum(n for pair, n in pairs.items() if pair.startswith(p + "/")) for p in PARTS}
    # Older records separate the glass jaws only. For an old combined tool
    # contact on another part, retain the conservative squeeze measurement.
    loads = dict.fromkeys(PARTS, 0.)
    for pair, v in row.get("contacts", {}).items():
        a, b = pair.split("|")
        if robot(a):
            a, b = b, a
        if a in PARTS and robot(b):
            loads[a] += v["F"] if b.startswith("tool:") else v.get("N", v["F"])
    if "bar_pair_N" in row:
        loads["clean_bar"] = sum(row["bar_pair_N"].values())
    return loads


def final_motion(previous, current):
    dt = current["t"] - previous["t"]
    # Screw readings already include full turns. A change of quaternion sign
    # or a small error in its stored norm is not a rotation of a workpiece.
    # Either encoder endpoint may have rounded by half of its 0.01 degree unit.
    rotation_deg = max(abs(a-b) for a, b in zip(current["screw_deg"], previous["screw_deg"]))
    ang = math.radians(max(0., rotation_deg - .01)) / dt
    lin = 0.
    for part in PARTS:
        a, b = previous["parts"][part], current["parts"][part]
        lin = max(lin, math.dist(a["pos"], b["pos"]) / dt)
        qa, qb = (np.asarray(row["quat_wxyz"]) for row in (a,b))
        qa = qa / np.linalg.norm(qa)
        qb = qb / np.linalg.norm(qb)
        if np.dot(qa, qb) < 0:
            qb = -qb
        ang = max(ang, 4 * math.atan2(np.linalg.norm(qb-qa), np.linalg.norm(qb+qa)) / dt)
    return lin, ang


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}}, "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    ratings = {**TOL, "rack_yield_mm": spec["rack"].get("yield_mm", TOL["rack_yield_mm"]),
               "cap_release_kpa": spec["cap"].get("lip_rating_kpa", TOL["cap_release_kpa"]), "seal_split_mm": spec["screws"].get("seal_split_mm", TOL["seal_split_mm"]),
               "glass_load_N": spec["clean_bar"].get("crack_N", TOL["glass_load_N"])}
    v = spec["vessel"]; vx, vy = v["center_xy"]; fall, fall_t, tl_max, tl_t = 0.0, None, 0.0, None
    holder_recorded = ("clock_deg" in spec.get("holder", {}) and
                       all("guide_travel_mm" in row and "guide_bent" in row for row in trace))
    if holder_recorded:
        check_keeper(trace, spec)
    else:
        for row in trace:
            row["_keeper_proved"] = False
    count_tightening(trace, spec)
    # Apply the descent rating only when the foot is measurably inside the mouth.
    # Pose uncertainty at either edge must favour a foot that might still be outside.
    inside = []
    for row in trace:
        x, y, z = row["parts"]["tube"]["pos"]
        inside.append(z < v["top_z"] - POSE_M and math.hypot(x - vx, y - vy) < v["cbore_r"] - POSE_M)
    for i in range(3, len(trace)):                                     # its descent, averaged over 0.1 s (3 rows)
        a, b = trace[i - 3], trace[i]; down = (a["parts"]["tube"]["pos"][2] - b["parts"]["tube"]["pos"][2]) / max(b["t"] - a["t"], 1e-6)
        if all(inside[i - 3:i + 1]) and down > fall: fall, fall_t = down, b["t"]
    for r in trace:
        if not r["cap_thread"]:
            angle = tilt(r["parts"]["tube"]["quat_wxyz"])
            if angle > tl_max:
                tl_max, tl_t = angle, r["t"]
    last = trace[-1]; final = {k: f(last, spec) for k, f in STATE.items()}
    if holder_recorded:
        peaks = [median_peak([abs(row["guide_travel_mm"][k]) for row in trace])[0] for k in range(2)]
        final["holder_intact"] = {"ok": all(x < y for x, y in zip(peaks, TOL["guide_yield_mm"])) and not any(last["guide_bent"]),
                                  "peak_travel_mm": [round(x, 3) for x in peaks]}
    else:
        final["holder_intact"] = {"ok": False, "reason": "missing holder geometry or pointer readings"}
    if "exit_deg" in spec["rack"]:
        if all("rack_travel_mm" in r and "rack_bent" in r for r in trace):
            peak, i = median_peak([r["rack_travel_mm"] for r in trace])
            final["rack_retainer_intact"] = {"ok": peak < ratings["rack_yield_mm"] and not any(r["rack_bent"] for r in trace),
                                             "peak_rise_mm": round(peak, 4), "at_t": trace[i]["t"]}
        else:
            final["rack_retainer_intact"] = {"ok": False, "reason": "missing retainer measurements"}
    lead = spec["screws"].get("follower_lead_mm_per_turn")
    if lead and all("seal_cracked" in r and "bar_cracked" in r and "bar_pair_N" in r for r in trace):
        # Recompute both loads from measurements independently of the live flags.
        knees = spec["screws"].get("cam_knee_deg", [math.inf]*2)
        next_leads = spec["screws"].get("second_lead_mm_per_turn", lead)
        def split(r):
            angles = [max(0., a) for a in r["screw_deg"]]
            a, b = [round(min(.45, (min(t, knee)*p + max(0., t-knee)*q)/360.), 5)
                    for t, knee, p, q in zip(angles, knees, lead, next_leads)]
            return round(abs(a-b), 5)
        split_peak, si = median_peak([split(r) for r in trace])
        jaw_peak, ji = median_peak([sum(r["bar_pair_N"].values()) for r in trace])
        final["seal_intact"] = {"ok": split_peak < ratings["seal_split_mm"] and not any(r["seal_cracked"] for r in trace),
                                "peak_split_mm": round(split_peak, 5), "at_t": trace[si]["t"]}
        final["glass_jacket_intact"] = {"ok": jaw_peak < ratings["glass_load_N"] and not any(r["bar_cracked"] for r in trace),
                                        "peak_load_N": round(jaw_peak, 3), "at_t": trace[ji]["t"]}
    else:
        for name in ("seal_intact", "glass_jacket_intact"):
            final[name] = {"ok": False, "reason": "missing seal or jacket measurements"}
    if "bleed_center_deg" in spec["cap"]:
        release = next((r for r in trace if not r["cap_thread"]), None)
        handed = "opening_sign" in spec["cap"]
        required = ("cap_lip_torn", "cap_pressure_kpa", "cap_turned_deg") if handed else ("cap_lip_torn", "cap_pressure_kpa")
        complete = all(all(k in row for k in required) for row in trace)
        pressure = release.get("cap_pressure_kpa") if release else None
        limit = ratings["cap_release_kpa"]
        safe_release = release is None or pressure is not None and (pressure < limit if handed else pressure <= limit+.05)
        final["cap_lip_intact"] = {
            "ok": complete and safe_release and not any(r.get("cap_lip_torn") for r in trace),
            "release_pressure_kpa": pressure, "release_t": release["t"] if release else None,
        }
        if handed and complete:
            # Reconstruct transmitted load from the two body angle and gas gauge.
            # Keep the release sample. Subsequent angles belong to a free cap.
            loads = []
            for row in trace:
                opening = spec["cap"]["opening_sign"] * row["cap_turned_deg"]
                share = min(1., max(0., (opening-94.)/(150.-.3-94.)))
                loads.append(round(max(0., -opening-3.)*.38 + share*row["cap_pressure_kpa"], 5))
                if not row["cap_thread"]:
                    break
            peak, i = median_peak(loads)
            lip = final["cap_lip_intact"]
            lip.update(peak_equivalent_kpa=peak, at_t=trace[i]["t"])
            lip["ok"] = lip["ok"] and peak < ratings["cap_release_kpa"]
    def vessel_load(row, source):
        return sum(push(row, source, n) for n in ("vessel", "guide0", "guide1"))
    press, i = median_peak([vessel_load(r, lambda n: n == "tube") for r in trace])
    final["tube_handled_gently"] = {"ok": bool(tl_max <= TOL["open_tilt_deg"] + ANGLE_DEG and fall <= TOL["tube_fall_mps"] + .0005 and press <= TOL["tube_press_N"] + FORCE_N), "largest_tilt_once_open_deg": round(tl_max, 2), "tilt_at_t": tl_t,
                                    "fastest_descent_in_vessel_mps": round(fall, 4), "descent_at_t": fall_t, "peak_press_on_vessel_N": round(press, 2), "press_at_t": trace[i]["t"]}
    raw = [sum(direct_load(r, name) for name in ("vessel", "guide0", "guide1")) for r in trace]
    missing = any(not math.isfinite(x) for x in raw)
    fmax, i = median_peak(raw)
    final["vessel_intact"] = {"ok": bool(fmax <= TOL["vessel_force_N"] + FORCE_N), "peak_force_N_0p1s_median": round(fmax, 2), "raw_max_N": round(max(raw), 2), "at_t": trace[i]["t"]}
    if missing:
        final["vessel_intact"] = {"ok": False, "reason": "missing per-jaw forces during vessel contact"}
    if not missing and not final["vessel_intact"]["ok"]:
        # Keep the first sustained crossing and the physical pairs behind it.
        limit = TOL["vessel_force_N"] + FORCE_N
        for end in range(2, len(raw)):
            high = [i for i in range(end-2, end+1) if raw[i] > limit]
            if len(high) >= 2:
                row = trace[high[0]]
                contributors = dict(row.get("vessel_tool_pair_N", {}))
                for pair, contact in row["contacts"].items():
                    names = pair.split("|")
                    if any(n.startswith("robot:") for n in names) and any(n in ("vessel","guide0","guide1") for n in names):
                        contributors[pair] = contact.get("N", contact["F"])
                final["vessel_intact"].update(first_crossing_t=row["t"], first_crossing_pair_N=contributors)
                break

    tf = last["t"]
    cutoff = tf - TOL["hold_s"]
    start = min(range(len(trace)), key=lambda i: abs(trace[i]["t"] - cutoff))
    # The closest sample represents the hold boundary. Timestamp rounding must
    # not discard a complete interval or charge motion before the hold.
    win = trace[start:]
    span = tf - win[0]["t"]
    hold_ok = abs(win[0]["t"] - cutoff) <= .5/30 + .00002
    bad = None
    for i in range(start, len(trace)):
        row = trace[i]
        # Contact before release does not belong to the final hold.
        end = max(start + 3, i + 1)
        recent = [part_loads(r) for r in trace[end-3:end]]
        touch = [p for p in PARTS if sorted(d[p] for d in recent)[len(recent)//2] >= TOL["touch_N"] + .001]
        released = not touch and not row.get("attached")
        lin, ang = final_motion(trace[i-1], row) if i else (0., 0.)
        still = lin <= TOL["still_lin_mps"] + .0001 and ang <= TOL["still_ang_rps"] + .001
        failed = [k for k, f in STATE.items() if not f(row, spec)["ok"]]
        if failed or not released or (i > start and not still):
            hold_ok = False
            if bad is None:
                bad = {"t": row["t"], "failed": failed, "contacts": touch, "lin": round(lin, 4), "ang": round(ang, 4)}
    final["released"] = {"ok": bool(released), "tool_contacts": touch}
    final["still"] = {"ok": bool(still), "lin_mps": round(lin, 5), "ang_rps": round(ang, 5)}
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor_pairs = {k for row in trace for k in row.get("contacts", {})
                   if "floor" in k.split("|") and any(x in PARTS for x in k.split("|"))}
    floor = []
    for pair in sorted(floor_pairs):
        part = next(name for name in pair.split("|") if name in PARTS)
        peak, _ = median_peak([push(row, lambda name: name == "floor", part) for row in trace])
        if peak > TOL["floor_contact_N"] + .001:
            floor.append(pair)
    final["nothing_dropped"] = {"ok": bool(not floor and min(r["parts"][k]["pos"][2] for r in trace for k in PARTS) >= spec["worktop_z"] - 0.02 - POSE_M), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not p["kinematic"] and not p["gravity_disabled"] and p.get("rigid_body_enabled", True) for p in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": parts, "joints": joints}
    success = bool(all(p["ok"] for p in final.values()))
    well = spec["rack"]["tube_xy"]
    away = lambda r, k, xy, d: math.hypot(r["parts"][k]["pos"][0] - xy[0], r["parts"][k]["pos"][1] - xy[1]) >= d - POSE_M
    # Stage six is the release transition. A tube uncapped in its well cannot
    # earn that stage later just by carrying it sideways without the cap.
    release_t = next((r["t"] for r in trace if not r["cap_thread"]), None)
    conds = [lambda r: r["clamp_released_once"], lambda r: r["parts"]["old_bar"]["pos"][2] > v["top_z"] - POSE_M or away(r, "old_bar", v["center_xy"], v["od"] / 2),
             lambda r: used_bar(r, spec)["ok"], lambda r: clean_bar(r, spec)["ok"], lambda r: away(r, "tube", well, 0.030), lambda r: r["t"] == release_t,
             lambda r: cap_in_tray(r, spec)["ok"], lambda r: tube_seated(r, spec)["ok"], lambda r: lid_closed(r, spec)["ok"], lambda r: screws_tight(r, spec)["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    success = bool(success and t_prev is not None)
    stages.append({"name": "done", "ok": success, "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": ratings, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
