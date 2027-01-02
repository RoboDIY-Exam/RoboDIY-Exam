"""Judge the fitted brace from the 30 Hz record and the physics audit."""
import json
import math
import sys
from pathlib import Path

STAGES = ["sector clear", "both dogs seated", "covered load test", "done"]
TOL = dict(arc_deg=2, targets_deg=[20, 80], tooth_pitch_deg=10, torque_Nm=[.30, .40],
           unloaded_Nm=.01, proof_s=.4, band_mm=.4, catch_deg=.5, final_s=1.,
           still_m_s=.01, still_rad_s=.10, touch_N=.005, window_s=.10,
           tear_N=10., flatten_N=14., chip_N=9., ear_N=14., guide_N=2.5, clip_N=9., rib_N=5.5,
           keeper_N=9., cover_N=10., catch_N=2.5, crest_lift_mm=2.5, minimum_engagement_mm=2.)
PARTS = {"upright", "rib", "extension", "flexion", "ear0", "ear1", "tab0", "tab1", "meter0", "meter1", "cover"}
FIXTURE = PARTS | {"track", "jig", "guide", "keeper"}
# Small allowances for instrument and pose resolution. Keep the nominal work order in TOL.
MARGIN = dict(angle_deg=.05, seat_mm=.05, torque_Nm=.001, load_N=.01,
              still_m_s=.0001, still_rad_s=.001, touch_N=.001)
FRAME = 1 / 30
CLOCK_EPS = .00002  # trace timestamps are rounded to five decimals


def angle(value, target=0.):
    return math.remainder(value - target, 360.)


def seated(r):
    return max(r["lift"]) <= TOL["band_mm"] + MARGIN["seat_mm"] and all(
        abs(angle(d, g)) <= TOL["tooth_pitch_deg"] / 2 + MARGIN["angle_deg"]
        for d, g in zip(r["dogs"], TOL["targets_deg"]))


def covered(r):
    tilt = abs(angle(r["lid"]))
    # Older records combined the latch and the nominal angle check. In the
    # narrow allowance above that angle the snap spring is already closing.
    closed = r.get("spring_closed", r["caught"] or tilt > TOL["catch_deg"])
    return closed and tilt <= TOL["catch_deg"] + MARGIN["angle_deg"] and seated(r)


def free(r):
    if r.get("attached") or r.get("other_arm", {}).get("attached"):
        return False
    for pair, v in r["contacts"].items():
        members = pair.split("|")
        if FIXTURE.intersection(members) and any(k.startswith(("robot:", "tool:")) for k in members):
            if v["N"] > TOL["touch_N"] + MARGIN["touch_N"]:
                return False
    return True


def quiet(r):
    return all(math.hypot(*p["linvel"]) <= TOL["still_m_s"] + MARGIN["still_m_s"]
               and math.hypot(*p["angvel"]) <= TOL["still_rad_s"] + MARGIN["still_rad_s"]
               for p in r["parts"].values())


def adjacent(before, after):
    return 0 < after - before <= FRAME + CLOCK_EPS


def proof(trace):
    """A fresh covered interval is necessary after every opening or change of seat."""
    times = [None] * 3
    visits, start, prev = [], None, 0.
    for r in trace:
        t = r["t"]
        dt = t - prev
        if not adjacent(prev, t):
            start = None
        prev = t
        if times[0] is None:
            if (r["phase"] == "program" and max(r["torque"]) <= TOL["unloaded_Nm"] + MARGIN["torque_Nm"]
                    and angle(r["arc"], r["dogs"][0]) > 0 and angle(r["dogs"][1], r["arc"]) > 0):
                times[0] = t
            continue
        if times[1] is None and seated(r):
            times[1] = t
        if not covered(r):
            visits, start = [], None
            continue
        if len(visits) == 3:
            continue
        i = len(visits) % 2
        here = abs(angle(r["arc"], TOL["targets_deg"][i])) <= TOL["arc_deg"] + MARGIN["angle_deg"]
        lo, hi = TOL["torque_Nm"]
        if len(visits) == 2:
            if here and r["torque"][0] > TOL["unloaded_Nm"] - MARGIN["torque_Nm"]:
                visits.append(t)
        elif here and lo - MARGIN["torque_Nm"] <= r["torque"][i] <= hi + MARGIN["torque_Nm"]:
            if start is None:
                # Each torque is the measured load over the interval ending at t.
                start = t - min(FRAME, max(0., dt))
            if t - start + CLOCK_EPS >= TOL["proof_s"]:
                visits.append(t)
                start = None
                if len(visits) == 2 and times[2] is None:
                    times[2] = t
        else:
            start = None
    return times, visits


def damage(trace, limit, channels):
    """Timestamp the first damaging window and earliest peak of each part."""
    peaks, peak_ends, first = [], [], []
    for loads in channels:
        peak, peak_t, breach = 0., None, None
        for i in range(2, len(loads)):
            t = trace[i]["t"]
            if not adjacent(trace[i-2]["t"], trace[i-1]["t"]) or not adjacent(trace[i-1]["t"], t):
                continue
            value = sorted(loads[i-2:i+1])[1]
            if value > peak:
                peak, peak_t = value, t
            if breach is None and value > TOL[limit] + MARGIN["load_N"]:
                breach = {"t": t, "phase": trace[i]["phase"], "load_N": value}
        peaks.append(peak)
        peak_ends.append(peak_t)
        first.append(breach)
    return {"ok": all(x is None for x in first), "peak_medians_N": peaks,
            "peak_window_end_s": peak_ends, "first_overload": first}


def verify(ep_dir):
    ep = Path(ep_dir)
    with (ep / "trace.jsonl").open() as f:
        trace = [json.loads(line) for line in f if line.strip()]
    audit = json.loads((ep / "audit.json").read_text())
    pred = {}
    times, visits = proof(trace)
    for n, t in zip(STAGES, times):
        pred[n] = {"ok": t is not None, "t": t}
    pred["uninterrupted_proof_and_return"] = {"ok": len(visits) == 3, "visits_s": visits}
    for limit in ("rib_N", "cover_N", "catch_N"):
        pred[limit] = damage(trace, limit, [[r[limit] for r in trace]])
    for j, limit in enumerate(("tear_N", "flatten_N", "chip_N", "ear_N", "guide_N", "clip_N", "keeper_N")):
        pred[limit] = damage(trace, limit, ([r["stress"][i][j] for r in trace] for i in (0, 1)))

    tf = trace[-1]["t"] if trace else 0.
    cutoff = tf - TOL["final_s"]
    last = [r for r in trace if r["t"] > cutoff + CLOCK_EPS]
    full = (bool(last) and tf + CLOCK_EPS >= TOL["final_s"] and last[0]["t"] - cutoff <= FRAME + CLOCK_EPS
            and all(adjacent(a["t"], b["t"]) for a, b in zip(last, last[1:])))
    for key, check in (("latched_and_seated", covered), ("hands_clear", free), ("at_rest", quiet)):
        bad = next((r["t"] for r in last if not check(r)), None)
        pred[key] = {"ok": full and bad is None, "first_violation": bad}
    parts = audit.get("parts", {})
    joints = audit.get("joints_referencing_parts", [])
    pred["physics_integrity"] = {"ok": PARTS <= parts.keys() and all(
        not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
        and all(j["declared"] and (j.get("kind") != "suction" or not j["enabled"]) for j in joints)}
    ok = all(v["ok"] for v in pred.values())
    times.append(tf if ok else None)
    return {"success": ok, "predicates": pred, "tolerances": TOL, "measurement_allowance": MARGIN, "final_time_s": tf,
            "stages": [{"name": n, "ok": t is not None, "t": t} for n, t in zip(STAGES, times)]}


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
