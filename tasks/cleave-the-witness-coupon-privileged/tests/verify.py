"""Grade the physical record of the witness coupon, including irreversible damage."""
import json
import math
from pathlib import Path
import sys

import numpy as np


TOL = dict(slide_mm=22., tilt_deg=5., height_mm=.6,
           starter_mm=3., edge_outside_mm=.15, edge_mm=.6, lateral_mm=.6,
           window_s=.1, chip_N=7., cap_N=1.8, land_half_mm=2.35, fence_N=1.5, landing_mm=2., intact_Nm=.070, rib_mm=1.2, rib_half_length_mm=24., unload_N=.5,
           unload_s=2., still_m_s=.01, still_rad_s=.10, hold_s=1., contact_N=.005,
           tray_half_mm=[37., 28.], floor_N=.5, point_clearance_mm=2.,
           fresh_landing_mm=.75, step_mm=.6, reversal_mm=.1, draw_mm=.025)
# Nominal limits above are the work order. Registration, reported force and
# the time of an observed release have finite resolution.
POSE_MM = .05
FORCE_N = .01
TIME_S = 1/30
# Use the same travel resolution for a single advance and a slow loaded draw.
FLAKE_TRAVEL_MM = TOL["draw_mm"] + .005
STAGES = ["Coupon on bed", "Starter on blister street", "Cleave over rib", "done"]
DIES = ["wafer%d"%i for i in range(4)]
HALF = [.009, .006, .006, .009]


def level(s):
    _, x, y, _ = s["quat_wxyz"]
    return 1-2*(x*x+y*y) >= math.cos(math.radians(TOL["tilt_deg"] + .1))


def corners(s, h):
    w, x, y, z = s["quat_wxyz"]
    u, v, _ = s["pos"]
    for a in (-h, h):
        for b in (-.015, .015):
            yield (u+a*(1-2*(y*y+z*z))+2*b*(x*y-w*z),
                   v+2*a*(x*y+w*z)+b*(1-2*(x*x+z*z)))


def on_surface(row, sp, name, indices, hx, hy):
    x, y, z = sp[name]
    for i in indices:
        s = row["parts"][DIES[i]]
        height = z+.00025
        if name in sp.get("seats", {}):
            depth, pitch = sp["seats"][name]
            angle = math.radians(pitch)
            height = z+depth*.001 + (s["pos"][0]-x)*math.tan(angle) + .00025/math.cos(angle)
        if not level(s) or abs(s["pos"][2]-height) > (TOL["height_mm"]+POSE_MM)*.001:
            return False
        if any(abs(u-x) > hx+POSE_MM*.001 or abs(v-y) > hy+POSE_MM*.001 for u, v in corners(s, HALF[i])):
            return False
    return True


def rib_error(row, sp, j):
    # The entire proposed edge must parallel the rib, including both tips.
    x, y, z = sp["breaker"]
    s = row["parts"][DIES[j]]
    x += .001*sp.get("rib_x_mm", 0.)
    pts = list(corners(s, HALF[j]))[2:]
    if not level(s) or max(abs(v-y) for u, v in pts) > (TOL["rib_half_length_mm"]+POSE_MM)*.001:
        return math.inf
    return max(abs(u-x) for u, v in pts)*1000


def touching(row):
    return any(v["N"] > TOL["contact_N"] and ("tool:" in k or "robot:" in k)
               and any(n in DIES for n in k.split("|")) for k, v in row["contacts"].items())


def sustained(trace, sample):
    """Highest three-row median, including unloaded samples on either side."""
    a = b = peak = 0.
    when = None
    for r in trace:
        c = sample(r)
        m = sorted((a, b, c))[1]
        if m > peak:
            peak, when = m, r["t"]
        a, b = b, c
    return peak, when


def diamond_load(row):
    return sum(v["N"] for k, v in row["contacts"].items() if k.startswith("diamond|wafer"))


def moving_load(trace):
    """A draw can flake the groove at less than the indentation load."""
    old = frame = None
    def sliding(row):
        nonlocal old, frame
        uv = row["point_uv_mm"]
        current_frame = row.get("point_frame", 1)
        moving = (uv is not None and old is not None and frame == current_frame
                  and math.dist(uv, old) > FLAKE_TRAVEL_MM)
        old, frame = uv, current_frame
        return diamond_load(row) if moving else 0.
    return sustained(trace, sliding)


def slow_flake(trace, limit):
    """A slow draw can span many samples while the point remains overloaded."""
    origin = frame = None
    a = b = 0.
    for r in trace:
        c = diamond_load(r)
        load = sorted((a, b, c))[1]
        a, b = b, c
        uv = r["point_uv_mm"]
        current_frame = r.get("point_frame", 1)
        if uv is None or load <= limit+FORCE_N:
            origin = None
        elif origin is None or frame != current_frame:
            origin = uv
            frame = current_frame
        elif math.dist(uv, origin) > FLAKE_TRAVEL_MM:
            return dict(t=r["t"], load_N=round(load, 4), travel_mm=round(math.dist(uv, origin), 4))
    return None


def landing(trace):
    """Confirm seat contact in two of three samples before accepting a landing."""
    seats = {"analysis", "archive", "bench", "bed", "nest", "breaker", "rib", "rest"}
    loads = []
    for r in trace:
        forces = dict.fromkeys(DIES, 0.)
        for key, v in r["contacts"].items():
            a, b = key.split("|")
            if a in seats and b in forces:
                forces[b] += v["N"]
        loads.append(forces)
    peak, when = 0., None
    for n in range(2, len(trace)-2):
        for k in DIES:
            if loads[n][k] <= TOL["contact_N"] or max(loads[n+1][k], loads[n+2][k]) <= TOL["contact_N"]:
                continue
            dz = 1000*(trace[n-2]["parts"][k]["pos"][2]-trace[n]["parts"][k]["pos"][2])
            if dz > peak:
                peak, when = dz, trace[n]["t"]
    return peak, when


def facet_corners(s, a):
    """Endpoints of the underside of one freshly exposed fracture face."""
    w, x, y, z = s["quat_wxyz"]
    px, py, pz = s["pos"]
    for b in (-.015, .015):
        yield (px+a*(1-2*(y*y+z*z))+2*b*(x*y-w*z)-.0005*(x*z+w*y),
               py+2*a*(x*y+w*z)+b*(1-2*(x*x+z*z))-.0005*(y*z-w*x),
               pz+2*a*(x*z-w*y)+2*b*(y*z+w*x)-.00025*(1-2*(x*x+y*y)))


def fresh_landing(trace, sp):
    """Corner approach to a hard carrier, including rocking after first contact."""
    seats = sp.get("seats", {name: (0., 0.) for name in ("analysis", "archive")})
    peak, when, where = 0., None, None
    for n in range(2, len(trace)-2):
        row = trace[n]
        if not row["broken"]:
            continue
        edges = [(i, HALF[i]) for i in row["broken"]] + [(j+1, -HALF[j+1]) for j in row["broken"]]
        for name, (offset, pitch) in seats.items():
            x, y, z = sp[name]
            angle = math.radians(pitch)
            slope = math.tan(angle)
            for i, side in edges:
                k = DIES[i]
                key = name+"|"+k
                if row["contacts"].get(key, {}).get("N", 0.) <= TOL["contact_N"]:
                    continue
                if all(r["contacts"].get(key, {}).get("N", 0.) <= TOL["contact_N"] for r in trace[n+1:n+3]):
                    continue
                before = facet_corners(trace[n-2]["parts"][k], side)
                now = facet_corners(row["parts"][k], side)
                for (u0, _, h0), (u, v, h) in zip(before, now):
                    # A corner still in the air cannot have struck the insert.
                    gap = h-z-offset*.001-(u-x)*slope
                    if gap > .00015 or abs(u-x) > .0369*math.cos(angle) or abs(v-y) > .0279:
                        continue
                    fall = 1000*((h0-h)-(u0-u)*slope)
                    if fall > peak:
                        peak, when, where = fall, row["t"], name
    return peak, when, where


def scratch_report(ep, trace):
    first = next(row for row in trace if row.get("off_track"))
    report = {"t": first["t"]}
    events = ep/"events.json"
    if events.is_file():
        for event in json.loads(events.read_text()):
            if event["kind"] == "stray_scratch":
                report.update(event)
                report["target_street"] = report.pop("street")
                break
    # The robot service timestamps requests at completion, to four decimals.
    calls = ep/"api_calls.jsonl"
    if calls.is_file():
        start = 0.
        with calls.open() as log:
            for line in log:
                call = json.loads(line)
                end = call["t"]
                if start < round(first["t"], 4) <= end:
                    report["request"] = dict(name=call["call"], args=call["args"], start_s=start, end_s=end)
                    break
                start = end
    return report


def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep/"scene_spec.json").read_text())
    audit = json.loads((ep/"audit.json").read_text())
    with (ep/"trace.jsonl").open() as f:
        trace = [json.loads(line) for line in f if line.strip()]
    j = sp["blister"]
    rise_limit = sp.get("nest_rise_mm", 3.)
    flake_limit = sp.get("flake_N", 5.5)
    exit_rise = 0.
    preds = {}
    slid = bed = score = exposed = split = unloaded = None
    # Check the point independently of the slide and its return spring.
    peak, peak_at = sustained(trace, diamond_load)
    moving, moving_at = moving_load(trace)
    wrong = 0.
    cap, cap_at = sustained(trace, lambda r:r["cap_N"])
    fence, fence_at = sustained(trace, lambda r:sum(v["N"] for k, v in r["contacts"].items()
                                                     if k.startswith("fence|wafer")))
    floor, _ = sustained(trace, lambda r:sum(v["N"] for k, v in r["contacts"].items()
                                             if "floor" in k.split("|")))
    left_nest = False
    flat_exit = True
    prior_coverage = 0.
    err = None
    pushes = [0., 0.]
    for row in trace:
        push = sum(v["N"] for k, v in row["contacts"].items()
                   if k.startswith(("tool:", "robot:")) and k.split("|")[1] in DIES)
        pushes = pushes[-2:]+[push]
        t = row["t"]
        states = [row["parts"][k] for k in DIES]
        wrong = max(wrong, *[m for i, m in enumerate(row["moment"]) if i != j])
        if not left_nest and not row["broken"]:
            cy = sum(s["pos"][1] for s in states)/4
            rise = max(abs(s["pos"][2]-sp["nest"][2]-.00025) for s in states)*1000
            exit_rise = max(exit_rise, rise)
            flat_exit &= all(level(s) for s in states) and rise <= rise_limit+POSE_MM
            left_nest = sp["nest"][1]-cy >= (TOL["slide_mm"]-POSE_MM)*.001
            if left_nest and flat_exit:
                slid = t
        if slid is None:
            continue
        supported = any("bed|wafer" in k and v["N"] > TOL["contact_N"] for k, v in row["contacts"].items())
        coverage = row["stroke_mm"][j]
        if (bed is None and supported and not row["broken"] and not row["attached"]
                and not touching(row) and on_surface(row, sp, "bed", range(4), .046, .041)):
            prior_coverage = coverage
            bed = t
        if bed is None:
            continue
        if (score is None and prior_coverage < TOL["starter_mm"] and coverage > prior_coverage
                and coverage >= TOL["starter_mm"]-POSE_MM and supported
                and not row["broken"] and on_surface(row, sp, "bed", range(4), .046, .041)):
            score = t
        if score is None:
            continue
        if (exposed is None and supported and not row["broken"] and not touching(row)
                and not row["attached"] and row["parts"]["diamond"]["pos"][2] >= sp["bed"][2]+(TOL["point_clearance_mm"]-POSE_MM)*.001):
            exposed = t
        if exposed is None:
            continue
        if split is None and row["broken"] == [j]:
            # Only the release row counts. A later move onto the rib cannot fix a bad break.
            err = rib_error(row, sp, j)
            if (err <= TOL["rib_mm"]+POSE_MM and row["moment"][j] >= sp["strength"]
                    and any(k.startswith("rib|wafer") and v["N"] > TOL["contact_N"] for k, v in row["contacts"].items())):
                split = t
            else:
                split = False
        if split and unloaded is None and sorted(pushes)[1] <= TOL["unload_N"]+FORCE_N:
            unloaded = t
    end = trace[-1]
    tf = end["t"]
    preds["withdraw_flat"] = dict(ok=slid is not None, t=slid, peak_mm=round(exit_rise, 4), limit_mm=rise_limit)
    preds["bed_face_up"] = dict(ok=bed is not None, t=bed)
    preds["edge_stroke"] = dict(ok=score is not None, t=score, street=j, strokes_mm=end.get("stroke_mm"))
    preds["starter_exposed"] = dict(ok=exposed is not None, t=exposed)
    preds["no_stray_scratch"] = dict(ok=not end.get("off_track", False))
    if end.get("off_track"):
        preds["no_stray_scratch"].update(scratch_report(ep, trace))
    preds["no_chip"] = dict(ok=peak <= TOL["chip_N"]+FORCE_N, peak_N=round(peak, 4), peak_at=peak_at)
    slow = slow_flake(trace, flake_limit) if "flake_N" in sp else None
    preds["no_flaking"] = dict(ok=moving <= flake_limit+FORCE_N and slow is None,
                               limit_N=flake_limit, peak_N=round(moving, 4), peak_at=moving_at)
    if slow is not None:
        preds["no_flaking"]["overloaded_draw"] = slow
    preds["one_opening_break"] = dict(ok=bool(split) and end["broken"] == [j], t=split or None,
                                      rib_error_mm=round(err, 4) if err is not None and math.isfinite(err) else None,
                                      fractures=end["broken"], other_peak_Nm=round(wrong, 6))
    preds["unloaded"] = dict(ok=bool(unloaded and unloaded-split <= TOL["unload_s"]+TIME_S), t=unloaded)
    win = trace[-(round(TOL["hold_s"]*30)+1):]
    span = win[-1]["t"]-win[0]["t"]
    for name, indices in (("analysis", range(j+1)), ("archive", range(j+1, 4))):
        preds[name] = dict(ok=all(on_surface(r, sp, name, indices, *(v*.001 for v in TOL["tray_half_mm"])) for r in win))
    preds["released"] = dict(ok=all(not (r["vacuum"] or r["attached"] or touching(r)) for r in win))
    lin, ang = [max(float(np.linalg.norm(r["parts"][k][v])) for r in win for k in DIES) for v in ("linvel", "angvel")]
    preds["still"] = dict(ok=lin <= TOL["still_m_s"]+.0001 and ang <= TOL["still_rad_s"]+.001 and span >= TOL["hold_s"]-.0001,
                          m_s=lin, rad_s=ang, span=span)
    drop, at = landing(trace)
    preds["soft_landing"] = dict(ok=drop <= TOL["landing_mm"]+.02, peak_mm=round(drop, 4), peak_at=at)
    corner, at, tray = fresh_landing(trace, sp)
    preds["fresh_edge_landing"] = dict(ok=corner <= TOL["fresh_landing_mm"]+.01, peak_mm=round(corner, 4), peak_at=at, tray=tray)
    preds["intact_caps"] = dict(ok=cap <= TOL["cap_N"]+FORCE_N, peak_N=round(cap, 4), peak_at=cap_at)
    preds["no_edge_chip"] = dict(ok=fence <= TOL["fence_N"]+FORCE_N, peak_N=round(fence, 4), peak_at=fence_at)
    preds["no_floor"] = dict(ok=floor <= TOL["floor_N"]+FORCE_N, peak_N=round(floor, 4))
    parts = audit.get("parts", {})
    joints = audit.get("joints_referencing_parts", [])
    fused = {q["path"].rsplit("/", 1)[-1] for q in joints if q["enabled"] and "/Mech/Street" in q["path"]}
    intact = {"Street%d"%i for i in range(3) if i not in end["broken"]}
    preds["physics_integrity"] = dict(ok=set(DIES+["barrel", "diamond"]) == set(parts)
        and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
        and all(q["declared"] and (q["kind"] != "suction" or not q["enabled"]) for q in joints)
        and fused == intact and not audit.get("pose_writes_to_parts_after_reset", 0))
    ok = all(p["ok"] for p in preds.values())
    stages = [dict(name=n, ok=bool(t), t=t or None) for n, t in zip(STAGES, [bed, score, split, tf if ok else None])]
    return dict(success=ok, predicates=preds, stages=stages, tolerances=TOL, final_time_s=tf)


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=1))
    sys.exit(0 if result["success"] else 1)
