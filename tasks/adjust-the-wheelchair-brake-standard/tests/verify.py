"""Judge the stand readings, contact pairs and measured poses of one live episode."""
import json
import math
import sys
from itertools import chain
from pathlib import Path

TOL = dict(revolution_deg=360, off_deg=1, on_deg=59, clamp_N=[60, 85],
           same_slide_mm=.10, same_bolt_deg=.5, proof_deg=6, stroke_Nm=.1,
           proof_Nm=[.8, 1.0], proof_s=.5, slip_deg=2, clearance_mm=1,
           contact_N=.05, median_s=.1, lip_N=17, shoe_N=50, rail_N=135, surge_N=10, spring_Nm=1.45, damper_N=12, bond_N=14,
           still_mps=.01, still_radps=.1, rest_s=1, floor_N=.5)
STAGES = ["tread surveyed", "brake set", "both marks proved", "free turn", "done"]
PARTS = {"wheel", "handle", "carrier", "clamp", "lever", "shoe", "indicator"}
WORK_JOINTS = {"/World/Cell/Mech/" + name for name in (
    "Hub/Axle", "Hub/Spring", "Rail/Ways", "Rail/Knee", "Rail/Spring",
    "Gauge/Plunger", "Screw/Thread")}


# Nominal work order above. Allow small reading errors on the dial and scales.
ANGLE_PAD = .05
TORQUE_PAD = .005
# One reading represents one interval. Times in the record are rounded to 10 µs.
INTERVAL = 1/30
TIME_PAD = .00002


def touches(row):
    hits = set()
    for pair, contact in row["contacts"].items():
        a, b = pair.split("|")
        if contact["N"] <= TOL["contact_N"]:
            continue
        for arm, other in ((a, b), (b, a)):
            if arm.startswith(("tool:", "robot:")) and not other.startswith(("tool:", "robot:")):
                hits.add(other)
    return hits


def handle_contact(row):
    # A pure couple can hold the spring with zero net push. Require actual
    # impulse, not just a nearby pair. Use F only as a contact bit here.
    for pair, contact in row["contacts"].items():
        a, b = pair.split("|")
        if "handle" in (a, b) and (a if b == "handle" else b).startswith(("tool:", "robot:")):
            if contact["N"] or contact.get("F"):
                return True
    return False


def near(a, b):
    return abs((a-b+180)%360-180) <= TOL["proof_deg"] + ANGLE_PAD


def band(row):
    return TOL["clamp_N"][0] - .1 <= row["clamp_N"] <= TOL["clamp_N"][1] + .1


def open_and_clear(row):
    return (row["lever_deg"] <= TOL["off_deg"] + ANGLE_PAD
            and row["gap_mm"] >= TOL["clearance_mm"] - .02)


def settled(row):
    return (not touches(row) and not row["vacuum"] and not row["attached"]
            and band(row) and open_and_clear(row)
            and all(math.hypot(*p["linvel"]) <= TOL["still_mps"] + .0001 and
                    math.hypot(*p["angvel"]) <= TOL["still_radps"] + .001 for p in row["parts"].values()))


def rolling_medians(values):
    return (sorted(abc)[1] for abc in zip(values, values[1:], values[2:]))


def peak_median(values):
    return max(rolling_medians(values))


def load_result(rows, channels, limit_name, warning, crossings):
    """Date each entry into warning or overload on the same surface and trace clock."""
    limit = TOL[limit_name]
    unit = limit_name.split("_")[-1]
    peak = 0.
    for surface, values in channels.items():
        warned = overloaded = False
        filtered = chain((None, None), rolling_medians(values))
        for row, value, load in zip(rows, values, filtered):
            if warning is not None:
                if value >= warning and not warned:
                    crossings.append({"t": row["t"], "surface": surface, "level": "warning", unit: value})
                warned = value >= warning
            if load is not None:
                peak = max(peak, load)
                if load > limit and not overloaded:
                    crossings.append({"t": row["t"], "surface": surface, "level": "limit", unit: load})
                overloaded = load > limit
    return {"ok": peak <= limit, "peak_median_" + unit: peak}


def stroke_fault(row, stroke, mark, latched, hit):
    if not latched:
        return "brake unlatched"
    if hit - {"handle"}:
        return "contact outside handle"
    if row["torque_Nm"] * stroke["sign"] < 0:
        return "torque reversed"
    if abs(row["torque_Nm"]) > TOL["proof_Nm"][1] + TORQUE_PAD:
        return "above proof band"
    if stroke["slip"] > TOL["slip_deg"] + ANGLE_PAD:
        return "wheel slipped"
    if not near(row["wheel_deg"], mark):
        return "left tread mark"


def reject(stroke, row, reason):
    return dict(t=row["t"], start_t=stroke["start_t"], mark=["high", "low"][stroke["mark"]],
                sign=stroke["sign"], reason=reason, torque_Nm=row["torque_Nm"],
                slip_deg=round(stroke["slip"], 4), longest_hold_s=round(stroke["longest"], 5))


def inspect(rows):
    # Keep the first milestone times for progress. Only proofs at the current setting count.
    times = [None]*len(STAGES)
    marks = setting = stroke = free = None
    proofs = {}
    rejected = []
    completed = False
    span = best = 0.
    for r in rows:
        t, a = r["t"], r["wheel_deg"]
        if not marks:
            marks = r["marks"]
            if marks:
                times[0] = t
            continue
        if setting is not None and (not band(r) or
                abs(setting[0]-r["slide_mm"]) > TOL["same_slide_mm"] + .005 or
                abs(setting[1]-r["turned_deg"]) > TOL["same_bolt_deg"] + .02):
            if stroke and stroke["valid"]:
                rejected.append(reject(stroke, r, "setting changed"))
            setting = stroke = free = None
            proofs = {}
            completed, span = False, 0.
        hit = touches(r)
        latched = band(r) and r["over"] and r["lever_deg"] >= TOL["on_deg"] - ANGLE_PAD
        if latched and not hit and abs(r["torque_Nm"]) < TOL["stroke_Nm"]:
            if setting is None:
                setting = (r["slide_mm"], r["turned_deg"])
            if times[1] is None:
                times[1] = t
        if setting is None:
            continue
        tau = r["torque_Nm"]
        if abs(tau) < TOL["stroke_Nm"]:
            if stroke and stroke["valid"] and stroke.get("held"):
                key = ("high" if stroke["mark"]==0 else "low") + ("+" if stroke["sign"]>0 else "-")
                proofs.setdefault(key, dict(t=t, start_deg=stroke["start"], slip_deg=round(stroke["slip"],4)))
                if len(proofs)==4 and times[2] is None:
                    times[2] = t
            elif stroke and stroke["valid"]:
                rejected.append(reject(stroke, r, "unloaded before continuous hold"))
            stroke = None
        else:
            sign = 1 if tau > 0 else -1
            if stroke is None:
                mark = next((i for i,m in enumerate(marks) if near(a,m)), None)
                stroke = dict(mark=mark, sign=sign, start=a, start_t=t, slip=0., since=None,
                              longest=0., valid=mark is not None and latched)
            s = stroke
            s["slip"] = max(s["slip"], abs(a-s["start"]))
            if s["valid"]:
                fault = stroke_fault(r, s, marks[s["mark"]], latched, hit)
                if fault:
                    rejected.append(reject(s, r, fault))
                    s["valid"] = False
            if s["valid"] and abs(tau) >= TOL["proof_Nm"][0] - TORQUE_PAD and handle_contact(r):
                if s["since"] is None:
                    s["since"] = t
                duration = t - s["since"] + INTERVAL
                s["longest"] = max(s["longest"], duration)
                if duration >= TOL["proof_s"] - TIME_PAD:
                    s["held"] = True
            else:
                s["since"] = None
        if len(proofs) == 4 and open_and_clear(r):
            if free is None:
                free = [a,a]
            free = [min(free[0],a), max(free[1],a)]
            span = max(span, free[1]-free[0])
            best = max(best, span)
            if span >= TOL["revolution_deg"] - .1:
                completed = True
                if times[3] is None:
                    times[3] = t
        else:
            free = None
    if stroke and stroke["valid"]:
        rejected.append(reject(stroke, rows[-1], "still loaded at finish"))
    return times, dict(survey=dict(ok=bool(marks), marks_deg=marks, runout_mm=rows[-1]["runout_mm"]),
                       brake_setting=dict(ok=setting is not None, setting=setting, clamp_N=rows[-1]["clamp_N"]),
                       holding=dict(ok=len(proofs)==4, strokes=proofs, rejected_strokes=rejected),
                       free_turn=dict(ok=completed, sweep_deg=round(span,3), best_deg=round(best,3)))


def verify(ep_dir):
    ep = Path(ep_dir)
    audit = json.loads((ep/"audit.json").read_text())
    with (ep/"trace.jsonl").open() as f:
        rows = [json.loads(l) for l in f if l.strip()]
    if len(rows) < 3:
        return dict(success=False, predicates={"trace":{"ok":False}}, tolerances=TOL,
                    stages=[dict(name=name, ok=False, t=None) for name in STAGES])
    times, preds = inspect(rows)
    tf = rows[-1]["t"]
    # Intervals ending exactly at the start belong to the preceding motion.
    window = [r for r in rows if r["t"] > tf - TOL["rest_s"] + TIME_PAD]
    duration = tf - window[0]["t"] + INTERVAL
    preds["released"] = dict(ok=duration >= TOL["rest_s"] - TIME_PAD and all(map(settled, window)),
                             seconds=round(duration, 5))
    crossings = []
    for field, name, limit, warning, surfaces in (
            ("lip_loads_N", "casting", "lip_N", 9, ("lip 1", "lip 2", "lip 3", "lip 4")),
            ("bond_faces_N", "hub_bond", "bond_N", 7, ("forward bond", "reverse bond"))):
        channels = dict(zip(surfaces, zip(*(r[field] for r in rows)), strict=True))
        preds[name] = load_result(rows, channels, limit, warning, crossings)
    for field, name, limit, warning in (
            ("shoe_N", "tyre", "shoe_N", 32), ("clamp_N", "rail", "rail_N", None),
            ("damper_N", "seal", "damper_N", 6), ("surge_N", "diaphragm", "surge_N", 5),
            ("torque_Nm", "coupling", "spring_Nm", 1.10)):
        preds[name] = load_result(rows, {name: [abs(r[field]) for r in rows]}, limit, warning, crossings)
    floor_pairs = {k for r in rows for k in r["contacts"]
                   if "floor" in k.split("|") and PARTS.intersection(k.split("|"))}
    floor = {k: [r["contacts"].get(k, {}).get("N", 0.) for r in rows] for k in sorted(floor_pairs)}
    preds["no_drop"] = load_result(rows, floor, "floor_N", None, crossings)
    parts = audit.get("parts", {})
    joints = [j for j in audit.get("joints_referencing_parts", []) if j["enabled"]]
    preds["physics_integrity"] = dict(ok=PARTS==set(parts) and all(not p["kinematic"] and not p["gravity_disabled"]
        and p.get("rigid_body_enabled", True) for p in parts.values())
        and {j["path"] for j in joints} == WORK_JOINTS
        and all(j["declared"] and j["kind"] == "task_mechanism" for j in joints))
    success = all(p["ok"] for p in preds.values())
    times[-1] = tf if success else None
    return dict(success=success, predicates=preds, stages=[dict(name=n, ok=t is not None,t=t)
                for n,t in zip(STAGES,times)], tolerances=TOL, final_time_s=tf,
                load_crossings=sorted(crossings, key=lambda e: e["t"]))


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=1))
    sys.exit(0 if result["success"] else 1)
