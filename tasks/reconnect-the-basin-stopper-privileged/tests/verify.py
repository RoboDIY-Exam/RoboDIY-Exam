"""Judge the measured engagement, proof pull and released handle cycle."""
import json
import math
import statistics
import sys
from collections import deque
from pathlib import Path

STAGES = ["eye caught", "retainer proved", "strap clipped", "done"]
# Work-order limits. Allow for the resolution of loads and poses at a boundary.
TOL = {"entry_N": 14., "tear_N": 10., "set_N": 18., "median_s": .1,
       "ball_mm": .7, "headroom_mm": 4., "proof_N": [3., 4.], "proof_s": .5,
       "rise_mm": 1., "level_mm": .8, "packing_ticks": [1., 5.], "crush_deg": 8., "fold_alignment_mm": .3, "spring_return_mm": .5, "reverse_mm": .5, "face_N": 3.5, "seat_mm": .5,
       "open_mm": [6., 9.], "stop_mm": .4, "released_stop_mm": .6, "release_s": 1., "still_mm": .25}
FORCE_MARGIN = .1
POSITION_MARGIN = .05
ROW_S = 1/30
UP_STOP_MM = 17.8
LINKAGE = {"rod", "nut", "stopper", "strap", "clip", "inleaf", "outleaf"}


def touched(row):
    names = set()
    for key, reading in row.get("contacts", {}).items():
        a, b = key.split("|")
        if reading.get("N", reading.get("F", 0)) <= .005:
            continue
        if a.startswith(("tool:", "robot:")):
            names.add(b)
        if b.startswith(("tool:", "robot:")):
            names.add(a)
    return names


def clip_at_stop(row):
    if "leaf_travel_mm" in row:
        return row["clip_at_stop"]
    # Older traces measured closure early. Recover both slide coordinates from
    # the recorded poses, including the clip's pitch, for those episodes.
    parts = row["parts"]
    clip = parts["clip"]
    w,x,y,z = clip["quat_wxyz"]
    u,v = math.cos(math.radians(17)), math.sin(math.radians(17))
    slide = (u*(1-2*(y*y+z*z)) + v*2*(x*z+w*y),
             u*2*(x*y+w*z) + v*2*(y*z-w*x),
             u*2*(x*z-w*y) + v*(1-2*(x*x+y*y)))
    anchor = .006*u + .00085*v
    for name,side in (("inleaf",-1),("outleaf",1)):
        pos = parts[name]["pos"]
        projection = sum((a-b)*d for a,b,d in zip(pos,clip["pos"],slide))
        if anchor-side*projection < .003-.00001:
            return False
    return True


def judge_release(window):
    """Inspect the final second in order so the verdict identifies the failing reading."""
    if not window:
        return {"ok": False, "reason": "no release record"}
    first = window[0]
    duration = window[-1]["t"] - first["t"] + ROW_S
    gap_min = gap_max = first["gap_mm"]
    handle_min = handle_max = first["handle_mm"]
    for row in window:
        gap, handle = row["gap_mm"], row["handle_mm"]
        gap_min, gap_max = min(gap_min, gap), max(gap_max, gap)
        handle_min, handle_max = min(handle_min, handle), max(handle_max, handle)
        gap_span = round(gap_max - gap_min, 4)
        handle_span = round(handle_max - handle_min, 4)
        reasons = []
        if not row["connected"]:
            reasons.append("linkage disconnected or proof lost")
        if row["cycle"] != 3:
            reasons.append("stroke incomplete")
        if row["contacts"]:
            reasons.append("hand on a part")
        if handle < UP_STOP_MM - TOL["released_stop_mm"] - POSITION_MARGIN:
            reasons.append("handle below upper stop")
        if gap > TOL["seat_mm"] + POSITION_MARGIN:
            reasons.append("cap off seat")
        if max(gap_span, handle_span) > TOL["still_mm"] + .02:
            reasons.append("cap or handle moved")
        if reasons:
            return {"ok": False, "first_failed_release_sample": {
                **row, "reasons": reasons, "gap_span_mm": gap_span, "handle_span_mm": handle_span}}
    if duration < TOL["release_s"] - 1e-5:
        return {"ok": False, "reason": "short continuous record", "duration_s": round(duration, 5),
                "continuous_from_s": first["t"]}
    return {"ok": True, "gap_span_mm": gap_span, "handle_span_mm": handle_span}


def verify(ep_dir):
    ep = Path(ep_dir)
    audit = json.loads((ep/"audit.json").read_text()) if (ep/"audit.json").exists() else {}
    stages = dict.fromkeys(STAGES)
    limits = ("entry_N","tear_N","set_N","crush_deg","face_N","reverse_mm")
    maxima = [0.] * len(limits)
    first_overload = {}
    measured = fold_measured = True
    history = deque(maxlen=3)
    tug_start = tug_base = None
    proved = False
    cycle = 0
    hole = None
    release = deque()
    unloaded = deque(maxlen=7)
    peak_gap = None
    report_proof = {}
    last = {}
    last_t = None
    for line in (ep/"trace.jsonl").open():
        if not line.strip():
            continue
        r = json.loads(line)
        if "gap_mm" not in r:
            continue
        t, gap = r["t"], r["gap_mm"]
        if last_t is not None and t-last_t > 1.5*ROW_S:
            history.clear()
            tug_base = tug_start = None
            unloaded.clear()
            cycle = 0
            release.clear()
            last = {}
        last_t = t
        contacts = touched(r)
        # Old records lack these channels. Preserve the earlier stage
        # measurements and explicitly flag the missing damage evidence.
        measured = measured and "loaded_packing_deg" in r and "wire_face_N" in r
        fold_measured = fold_measured and "loaded_reverse_mm" in r
        face_loads = r.get("wire_end_leaf_N", [r.get("wire_face_N",0.),0.])
        history.append([r["web_N"], r["pull_N"] if r.get("threaded",r["caught"]) else 0.,
                        r["clip_N"] if r["clip_N"] and clip_at_stop(r) else 0.,
                        r.get("loaded_packing_deg",0.), *face_loads, r.get("loaded_reverse_mm",0.), r["pull_N"]])
        median = [statistics.median(col) for col in zip(*history)]
        if len(history) == history.maxlen:
            # The limit belongs to one leaf. Compare the two medians after filtering.
            damage = [*median[:4], max(median[4:6]), median[6]]
            maxima = [max(a,b) for a,b in zip(maxima,damage)]
            for name,value in zip(limits,damage):
                allowance = .02 if name=="reverse_mm" else .1
                if value > TOL[name]+allowance and name not in first_overload:
                    field = {"crush_deg":"travel_deg", "reverse_mm":"reverse_mm"}.get(name,"load_N")
                    first_overload[name] = {"t": t, field: value, "phase": r.get("phase"),
                                            "active_arm": r.get("arm"), "active_tool": r.get("tool")}
                    if name == "set_N":
                        first_overload[name]["leaf_travel_mm"] = r.get("leaf_travel_mm")
        locked = r["caught"] and r["nut_closed"] and r["ball_seated"]
        if r["caught"] and stages[STAGES[0]] is None:
            stages[STAGES[0]] = t
        if not locked:
            proved = False
        level = abs(r["level_mm"]) <= TOL["level_mm"]+POSITION_MARGIN
        # Capture the height before the hand takes load, including a pull
        # that starts at first contact. An unloaded, settled grip can re-arm.
        if not locked or not level:
            tug_base = peak_gap = None
            unloaded.clear()
        elif "stopper" not in contacts:
            tug_base = peak_gap = gap
            unloaded.clear()
        else:
            if tug_base is None:
                tug_base = last.get("gap_mm", gap)
                peak_gap = max(tug_base,gap)
            if median[-1] < 1.:
                unloaded.append(gap)
                if len(unloaded)==unloaded.maxlen and max(unloaded)-min(unloaded)<=.1:
                    tug_base = statistics.median(unloaded)
                    peak_gap = max(unloaded)
            else:
                unloaded.clear()
            peak_gap = max(peak_gap,gap)
        lo,hi = TOL["proof_N"]
        in_band = lo-FORCE_MARGIN <= median[-1] <= hi+FORCE_MARGIN
        if locked and level and {"rod","stopper"} <= contacts and in_band and tug_base is not None:
            if tug_start is None:
                tug_start = t
            # A load row covers the preceding physics interval.
            duration = t-tug_start+ROW_S
            rise = peak_gap-tug_base
            room = r.get("keeper_room_mm", 22.-gap)+gap-tug_base
            if (duration >= TOL["proof_s"]-1e-5 and room >= TOL["headroom_mm"]-POSITION_MARGIN
                    and rise <= TOL["rise_mm"]+POSITION_MARGIN):
                proved = True
                if stages[STAGES[1]] is None:
                    stages[STAGES[1]] = t
                    report_proof = {"start_mm": round(tug_base,3), "rise_mm": round(rise,3),
                                    "headroom_mm": round(room,3), "duration_s": round(duration,3)}
        else:
            tug_start = None
        connected = proved and locked and r["both_leaves"] and r["clip_hole"] is not None
        if connected and stages[STAGES[2]] is None:
            stages[STAGES[2]] = t
        if not connected or r["clip_hole"] != hole or contacts & LINKAGE:
            cycle = 0
        hole = r["clip_hole"]
        high = r["handle_mm"] >= UP_STOP_MM-TOL["stop_mm"]-POSITION_MARGIN and gap <= TOL["seat_mm"]+POSITION_MARGIN
        low = r["handle_mm"] <= TOL["stop_mm"]+POSITION_MARGIN and TOL["open_mm"][0]-POSITION_MARGIN <= gap <= TOL["open_mm"][1]+POSITION_MARGIN
        if connected and "handle" in contacts and not contacts & LINKAGE:
            if high and cycle in (0,2):
                cycle += 1
            elif low and cycle == 1:
                cycle = 2
        # Rows cover the preceding physics interval. Exclude the row ending
        # at the start of the final second, even with rounded timestamps.
        while release and release[0]["t"] <= t-TOL["release_s"]+1e-5:
            release.popleft()
        release.append({"t": t, "gap_mm": gap, "handle_mm": r["handle_mm"],
                        "contacts": sorted(contacts.intersection(r["parts"])),
                        "connected": connected, "cycle": cycle})
        last = r
    # Requests are stamped on completion. Name the action spanning a crossing
    # when a call log is available; physics time excludes the print charge.
    calls = ep/"api_calls.jsonl"
    if first_overload and calls.is_file():
        pending = sorted(first_overload.values(),key=lambda entry: entry["t"])
        with calls.open() as stream:
            for line in stream:
                call = json.loads(line)
                if call.get("call") not in {"set_jaws","move_hand","move_joints","wait","set_vacuum","request_tool","finish"}:
                    continue
                while pending and call["t"]+.0001 >= pending[0]["t"]:
                    crossing = pending.pop(0)
                    crossing["request"] = call["call"]
                    crossing["args"] = call.get("args",{})
                    crossing["request_end_s"] = call["t"]
                if not pending:
                    break
    parts = audit.get("parts",{})
    integrity = bool(parts and len(parts)==8 and not audit.get("pose_writes_to_parts_after_reset",0)
                     and all(not p["kinematic"] and not p["gravity_disabled"] and p.get("rigid_body_enabled", True)
                             for p in parts.values()) and all(j.get("declared") and j.get("kind")!="suction"
                             for j in audit.get("joints_referencing_parts",[])))
    preds = {"1_eye_caught":{"ok":bool(last.get("caught"))},
             "2_retainer_and_tug":{"ok":bool(proved),**report_proof},
             "3_strap_and_leaves":{"ok":bool(last.get("both_leaves") and last.get("clip_hole") is not None),
                                   "hole":last.get("clip_hole")},
             "4_handle_cycle_and_release":{**judge_release(release),"endpoints_completed":cycle,
                                           "final_gap_mm":last.get("gap_mm")},
             "intact":{"ok":measured and fold_measured and not first_overload, "fold_measurements":fold_measured, "round2_measurements":measured, "first_overload":first_overload,
                       "web_tug_clip_peak_medians_N":[round(v,3) for v in maxima[:3]],
                       "reverse_peak_mm":round(maxima[5],4), "packing_peak_deg":round(maxima[3],3), "wire_face_peak_N":round(maxima[4],3)},
             "physics_integrity":{"ok":integrity}}
    ok = all(v["ok"] for v in preds.values())
    stages["done"] = last_t if ok else None
    return {"success":ok,"predicates":preds,"stages":[{"name":k,"ok":v is not None,"t":v} for k,v in stages.items()],
            "tolerances":TOL,"final_time_s":last_t}


if __name__ == "__main__":
    result=verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
