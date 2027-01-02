#!/usr/bin/env python3
"""Grade the repair in order and retain evidence for missed or invalidated tests."""
import json
import math
import sys
from pathlib import Path
from statistics import median

STAGES = ["cap in cradle", "bare inserts tracked", "three sockets seated", "done"]
PARTS = ("cap", "wire", "left", "switch", "right")
ENDS = ("left", "right")
CLIPS = {"left_clip": "left", "right_clip": "right"}
TOL = dict(cradle_xy_mm=4., cradle_z_mm=.6, upright_deg=5.,
           overlap_mm=1.5, tip_mm=1., bare_mm=3., follow_mm=2., bare_return_mm=.5,
           skirt_mm=.6, registration_mm=.8, switch_mm=2., tap_mm=2., dot_radius_mm=6., up_mm=.6,
           barb_N=14., cheek_N=2.2, rim_N=18., skirt_N=30., pilot_N=6., sleeve_N=6., clip_N=1.8, window_s=.1, hold_s=1.,
           still_m_s=.01, still_rad_s=.1, floor_N=.5)
# Allow for position readout and plastic settling. The scene uses an extra
# 0.2 mm around the dot for the finite contact patch. Lamp state is physical.
MM = .05
LEVEL = math.cos(math.radians(TOL["upright_deg"] + .2))
NOISE = .05


def touches(row):
    loads = {}
    for pair, data in row["contacts"].items():
        a,b = pair.split("|")
        for one, other in ((a,b), (b,a)):
            if one.startswith(("tool:", "robot:")):
                other = CLIPS.get(other, other)
                if other.startswith("rib"):
                    other = PARTS[2+int(other[3])]
                if other in PARTS:
                    loads[other] = loads.get(other, 0.) + data["N"]
    return {n:f for n,f in loads.items() if f > NOISE}


def cradled(row, spec):
    err = [1000*(v-u) for v,u in zip(row["parts"]["cap"]["pos"], spec["cradle"])]
    return (max(map(abs, err[:2])) <= TOL["cradle_xy_mm"]+MM and abs(err[2]) <= TOL["cradle_z_mm"]+MM
            and row["upright"] >= LEVEL and row["contacts"].get("cap|cradle", {}).get("N",0) > .005)


def engaged(row):
    return min(row["overlap"]) >= TOL["overlap_mm"]-MM and max(map(abs, row["tip_height"])) <= TOL["tip_mm"]+MM


def seated(row):
    return (row["upright"] >= LEVEL
            and all(max(abs(dx),abs(dy)) <= TOL["registration_mm"]+MM and abs(h) <= TOL["skirt_mm"]+MM
                    for dx,dy,h in row["skirt"]))


def up(row):
    return not row["lamp"] and max(map(abs, row["dot"])) <= TOL["up_mm"]+MM


def quiet(row):
    return (not touches(row) and not row["vacuum"] and not row["attached"]
            and all(math.hypot(*part["linvel"]) <= TOL["still_m_s"]*1.05
                    and math.hypot(*part["angvel"]) <= TOL["still_rad_s"]*1.05
                    for part in row["parts"].values()))


def stroke(frames, fitted, end, log, interruption=None):
    """Check the whole stroke, including approach and unloading. No one-row
    blip can poison an otherwise clean test or qualify as a second support."""
    if not frames:
        return None
    points = []
    for row,touch in frames:
        loads = touch.copy()
        if fitted:
            loads.pop("cap", None)
            for name,f in zip((*ENDS,"off_dot"), row["dot_contact"]):
                if f > NOISE:
                    loads[name+"_patch"] = f
        points.append(loads)
    labels = [n+"_patch" if fitted else n for n in ENDS]
    i = max(range(2), key=lambda j: sum(p.get(labels[j],0.) for p in points))
    target = labels[i]
    peak = max(range(len(points)), key=lambda j: points[j].get(target,0.))
    known = target in points[peak]
    if fitted and not known:
        peak = max(range(len(points)), key=lambda j: points[j].get("off_dot_patch",0.))
    guess = frames[peak][0].get("nearest_dot") if fitted else None
    info = dict(start_s=frames[0][0]["t"], end_s=end["t"], side=ENDS[i] if known else guess or "unknown")
    log.append(info)
    # Keep evidence even if the contact was removed before reaching depth.
    last = {}
    fault = None
    best = None
    for j,((r,touch),p) in enumerate(zip(frames,points)):
        for name,force in p.items():
            if name != target and j-last.get(name,-3) <= 2 and fault is None:
                fault = dict(reason="additional load" if known else "outside test area",
                             t=r["t"], where=name, load_N=round(force,4))
                if name == "off_dot_patch":
                    fault["radius_mm"] = round(r.get("off_radius_mm",0.),3)
                    if r.get("off_height_mm") is not None:
                        fault["height_mm"] = round(r["off_height_mm"],3)
            last[name] = j
        if set(p) != {target} or (fitted and "cap" not in touch):
            continue
        if fitted:
            if not (seated(r) and engaged(r)):
                continue
            down, far = r["stroke"][1], r["dot"][1-i]
            reached = r["lamp"]
        else:
            if not engaged(r):
                continue
            down, far = r["stroke"][2*i], r["stroke"][2-2*i]
            reached = down >= TOL["bare_mm"]-MM
        # Preserve simultaneity. Report the best partner stroke *while*
        # the near post or switch was down, otherwise the deepest attempt.
        candidate = (reached, far if reached else down, r["t"], down, far)
        if best is None or candidate > best:
            best = candidate
    if best:
        reached,_,t,down,far = best
        info.update(t=t, far_mm=round(far,4))
        info["switch_mm" if fitted else "pressed_mm"] = round(down,4)
    if interruption:
        info.update(reason=interruption, failed_s=end["t"])
        if interruption == "no free return":
            info.update(return_mm=end["dot"] if fitted else end["stroke"][::2],
                        lamp=end["lamp"], still_loaded=touches(end))
    elif fault:
        info.update(reason=fault["reason"], fault=fault, failed_s=fault["t"])
    elif not best:
        info.update(reason="no isolated press on target", failed_s=frames[peak][0]["t"])
    elif not reached:
        info.update(reason="lamp never lit" if fitted else "short insert stroke", failed_s=t)
    elif far < TOL["tap_mm" if fitted else "follow_mm"]-MM:
        info.update(reason="short far travel", failed_s=t)
    else:
        info["credited"] = True
        return i
    return None


def operations(rows, spec, report=None):
    times = [None]*3
    bare, taps = {}, {}
    parked = fitted = False
    frames = []
    if report is None:
        report = {}
    report.update(bare=[], taps=[], losses=[])
    bad_tip, bad_fit = [], []
    for row in rows:
        t = row["t"]
        touch = touches(row)
        free = not touch and not row["attached"] and not row["vacuum"]
        tray = cradled(row, spec)
        if tray and free:
            parked = True
            if times[0] is None:
                times[0] = t
        if not parked:
            continue
        # A single pose excursion cannot erase earlier work. No credit
        # is awarded at an out-of-tolerance pose, including on release.
        bad_tip = (bad_tip + [not engaged(row)])[-3:]
        bad_fit = (bad_fit + [not seated(row)])[-3:]
        lost = sum(bad_tip) >= 2
        if lost or (fitted and sum(bad_fit) >= 2):
            why = "lost engagement" if lost else "lost seat"
            if frames or fitted or (lost and bare):
                report["losses"].append(dict(t=t, reason=why, skirt_mm=row["skirt"],
                                             tilt_deg=math.degrees(math.acos(max(-1.,min(1.,row["upright"])))),
                                             overlap_mm=row["overlap"], tip_height_mm=row["tip_height"],
                                             cancelled_taps=list(taps), cancelled_bare=list(bare) if lost else []))
                stroke(frames, fitted, row, report["taps" if fitted else "bare"], why)
            if lost:
                bare.clear()
            taps.clear()
            frames = []
            fitted = False
            continue
        if len(bare) < 2:
            if not engaged(row) and not frames:
                continue
            if not tray:
                stroke(frames, False, row, report["bare"], "cap off cradle")
                frames = []
                continue
            released = max(map(abs, row["stroke"][::2])) <= TOL["bare_return_mm"]+MM
        elif not fitted:
            if free and up(row) and engaged(row) and seated(row):
                fitted = True
                if times[2] is None:
                    times[2] = t
            continue
        else:
            released = up(row) and seated(row)
        if touch or frames:
            frames.append((row,touch))
        if free and released and engaged(row) and frames:
            i = stroke(frames, fitted, row, report["taps" if fitted else "bare"])
            if i is not None:
                (taps if fitted else bare)[i] = t
            frames = []
            if len(bare) == 2 and times[1] is None:
                times[1] = t
    if frames:
        stroke(frames, fitted, rows[-1], report["taps" if fitted else "bare"], "no free return")
    return times, bare, fitted, taps


def peak(values):
    return max((median(a) for a in zip(values,values[1:],values[2:])), default=0.)


def damage(rows):
    """Three 30 Hz samples per window. Record the first failure even after unloading."""
    report = {}
    for kind in ("barb", "cheek", "rim", "skirt", "pilot", "sleeve", "clip"):
        limit = TOL[kind+"_N"]
        channels = [k for k in rows[-1]["loads"] if k.startswith(kind+"_")]
        maxima = {}
        first = None
        for k in channels:
            values = [r["loads"][k] for r in rows]
            high = 0.
            for j, window in enumerate(zip(values, values[1:], values[2:]), 2):
                force = median(window)
                high = max(high, force)
                if force > limit and (first is None or j < first[0]):
                    first = (j, k, force)
            maxima[k] = round(high, 3)
        result = dict(ok=bool(channels) and first is None, max_median_N=maxima)
        if first:
            j, channel, force = first
            result.update(failed_s=rows[j]["t"], channel=channel, median_N=round(force, 3))
        report[kind+"_intact"] = result
    return report


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep/"scene_spec.json").read_text())
    audit = json.loads((ep/"audit.json").read_text()) if (ep/"audit.json").exists() else {}
    rows = [json.loads(s) for s in (ep/"trace.jsonl").read_text().splitlines() if s.strip()]
    if not rows:
        return {"success": False, "predicates": {"trace":{"ok":False}},
                "stages": [dict(name=n,ok=False,t=None) for n in STAGES], "tolerances": TOL}
    report = {}
    times,bare,fitted,taps = operations(rows, spec, report)
    last = rows[-1]
    tf = last["t"]
    start = tf
    for r in reversed(rows):
        if not (quiet(r) and seated(r) and engaged(r) and up(r)):
            break
        start = r["t"]
    span = tf-start
    hold = len(taps)==2 and tf-max(start,max(taps.values())) >= TOL["hold_s"]-1e-4
    parts = audit.get("parts", {})
    joints = audit.get("joints_referencing_parts", [])
    integrity = (set((*PARTS, *CLIPS)) <= set(parts)
                 and all(not p["kinematic"] and not p["gravity_disabled"] and p.get("rigid_body_enabled", True) for p in parts.values())
                 and all(j.get("declared") and (j.get("kind") != "suction" or not j["enabled"]) for j in joints))
    floor_pairs = {k for r in rows for k in r["contacts"] if "floor" in k.split("|")
                   and any(n in PARTS or n in CLIPS or n.startswith("rib") for n in k.split("|"))}
    floor = max((peak([r["contacts"].get(k, {}).get("N",0.) for r in rows]) for k in floor_pairs), default=0.)
    preds = {"1_cradle": dict(ok=times[0] is not None, t=times[0]),
             "2_bare": dict(ok=len(bare)==2, releases=bare, attempts=report["bare"]),
             "3_fit": dict(ok=fitted and engaged(last) and seated(last), offsets_mm=last["skirt"],
                           overlap_mm=last["overlap"], losses=report["losses"]),
             "4_taps": dict(ok=len(taps)==2, releases=taps, attempts=report["taps"]),
             "4_final_hold": dict(ok=hold, span_s=round(span,5)), **damage(rows),
             "nothing_dropped": dict(ok=floor<=TOL["floor_N"], max_median_N=floor),
             "physics_integrity": dict(ok=integrity)}
    success = all(p["ok"] for p in preds.values())
    stages = [dict(name=n,ok=t is not None,t=t) for n,t in zip(STAGES, times+[tf if success else None])]
    return dict(success=success, predicates=preds, stages=stages, tolerances=TOL, final_time_s=tf)


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
