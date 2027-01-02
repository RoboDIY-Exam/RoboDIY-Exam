"""Reconstruct free returns from the 30 Hz record, independently of the timer."""
import json
import math
import sys
from pathlib import Path
from statistics import median

TOL = dict(open_deg=85, start_deg=80, split_deg=15, end_deg=1, stall_s=4,
           sweep_s=[3., 4.], latch_s=[.8, 1.3], tip_mm=2., gap_mm=2., pair=2,
           proof_N=[4., 6.], proof_s=.4, clear_s=1., touch_N=.005,
           overload_s=.1, seat_Nm=.11, ear_N=12., side_N=1.6, up_N=3.6, web_Nmm=2.4,
           still_m_s=.01, still_rad_s=.1)
STAGES = ["baseline split", "sweep in band", "timed catch", "pair and proof", "done"]
PARTS = {"leaf", "ear", "tongue", "a", "b", "seal"}
# Work-order values above are nominal. Allow for the width of the opening mark,
# contact compliance, the timer's last digit, wrist noise and one sampling interval.
MARK_DEG = .25
FIT_MM = .2
TIME_S = .01
PULL_N = .1
SAMPLE_S = 1/30
LOAD_ALLOWANCE = .005
CLOCK_EPS_S = .000011  # Trace timestamps are rounded to five decimals.


def touches(row):
    hit = set()
    for key, v in row["contacts"].items():
        if v["N"] <= TOL["touch_N"]:
            continue
        pair = key.split("|")
        if any(n.startswith(("robot:", "tool:")) for n in pair):
            hit.update(pair)
    return hit & (PARTS | {"frame"})


def still(row):
    return all(math.hypot(*s["linvel"]) < TOL["still_m_s"] and
               math.hypot(*s["angvel"]) < TOL["still_rad_s"] for s in row["parts"].values())


def latched(row):
    # The white bolt has a 1.1 mm half-thickness. The back of the strike is at 1.75 mm.
    trailing_face = 201*math.sin(math.radians(row["angle"])) + 1.1
    return trailing_face <= 1.75+FIT_MM and row["lift"] < 3.6


def in_range(value, key, allowance):
    lo, hi = TOL[key]
    return lo-allowance <= value <= hi+allowance


def overload_interval(rows, values, ceiling):
    """Require observed overload from onset through confirmation, without a gap."""
    first = None
    for i, value in enumerate(values):
        if abs(value) <= ceiling:
            first = None
            continue
        dt = rows[i]["t"] - rows[i-1]["t"] if i else 0.
        if (first is None or not 0 < dt <= SAMPLE_S + CLOCK_EPS_S
                or (value > 0) != (values[i-1] > 0)):
            first = i
        if rows[i]["t"] - rows[first]["t"] >= TOL["overload_s"] - CLOCK_EPS_S:
            return first, i
    return None


def request_at(ep, row):
    """Use the API clock's precision. A sample at a request end belongs to it."""
    if row["phase"] in {"settle", "post_finish_hold"}:
        return None
    path = ep/"api_calls.jsonl"
    if path.exists():
        previous = None
        with path.open() as calls:
            for n, line in enumerate(calls, start=1):
                call = json.loads(line)
                end = call["t"]
                if end >= round(row["t"], 4):
                    return dict(number=n, call=call["call"], args=call["args"],
                                start_s=previous, end_s=end)
                previous = end
    return None


def overload_detail(ep, rows, interval, values, key, valve):
    first, last = interval
    onset, confirmed = rows[first], rows[last]
    request = request_at(ep, onset)
    detail = dict(first_over_limit_s=onset["t"], confirmed_s=confirmed["t"],
                  first_load=values[first], confirmed_load=values[last],
                  phase=onset["phase"], request=request, confirmed_phase=confirmed["phase"],
                  confirmation_request=request_at(ep, confirmed))
    if valve is not None:
        detail["valve"] = valve
    pressure = key == "pressure_kPa" and valve is not None
    if pressure:
        detail.update(signed_kPa=values[first], last_pink_before_request_s=None,
                      pink_lit_at_start=None)
    lamp = {"web_Nmm": "Over", "side_N": "Side", "bend_Nmm": "PinStrain",
            "pressure_kPa": "Pressure"}.get(key)
    if lamp is None or request is None or request["start_s"] is None:
        return detail
    before = [r for r in rows[:first] if round(r["t"], 4) <= request["start_s"]]
    if before:
        lit = lamp in before[-1]["lamps"]
        prior = next((r["t"] for r in reversed(before) if lamp in r["lamps"]), None)
        during = next((r["t"] for r in rows[len(before):last+1]
                       if round(r["t"], 4) <= request["end_s"] and lamp in r["lamps"]), None)
        detail.update(warning_lamp=lamp, lit_at_request_start=lit,
                      last_lit_before_request_s=prior, first_lit_during_request_s=during)
        if pressure:
            i = ("a", "b").index(valve)
            detail.update(last_pink_before_request_s=prior, pink_lit_at_start=lit,
                          first_pink_during_request_to_confirmation_s=during,
                          signed_kPa_at_request_start=before[-1]["valve_kPa"][valve],
                          head_travel_to_first_over_limit_deg=round(
                              onset["depth"][i]-before[-1]["depth"][i], 4))
    return detail


def recorded_load(rows, key):
    if key == "ear_N":
        # Only an outward pull on the caught bolt loads the keeper.
        return [max(0., r[key]) if latched(r) else 0. for r in rows]
    return [r[key] for r in rows]


def peak(readings, key=None):
    """Diagnostic peak median. Offline audits can also pass rows and a load name."""
    if key is not None:
        readings = recorded_load(readings, key)
    values = list(map(abs, readings))
    return max((median(w) for w in zip(values, values[1:], values[2:])), default=0.)


def damage_result(ep, rows, key, rating):
    per_valve = {"pressure_kPa": "valve_kPa", "seat_Nm": "valve_seat_Nm"}.get(key)
    if rows and per_valve in rows[0]:
        channels = {v: [r[per_valve][v] for r in rows] for v in ("a", "b")}
    else:
        # Earlier records have only the aggregate seat torque or oil pressure.
        channels = {None: recorded_load(rows, key)}

    faults = []
    peaks = {}
    for valve, values in channels.items():
        peaks[valve] = peak(values)
        interval = overload_interval(rows, values, rating*(1+LOAD_ALLOWANCE))
        if interval is not None:
            faults.append((interval, valve))
    report = dict(ok=not faults, max_median=max(peaks.values()))
    if None not in channels:
        report["valve_peaks_kPa" if key == "pressure_kPa" else "valve_peaks_Nm"] = peaks
    if faults:
        interval, valve = min(faults, key=lambda f: (f[0][1], f[0][0]))
        report["first_overload"] = overload_detail(ep, rows, interval, channels[valve], key, valve)
    return report


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep/"scene_spec.json").read_text())
    limits = dict(TOL, bend_Nmm=spec["pin_limit_Nmm"], pressure_kPa=spec["diaphragm_limit_kPa"])
    audit = json.loads((ep/"audit.json").read_text())
    with (ep/"trace.jsonl").open() as trace:
        rows = [json.loads(line) for line in trace if line.strip()]
    times = [None]*4
    runs = []
    pair = 0
    proof = clear = pull = None
    armed = lifted = adjusted = eligible = False
    start = split = end = prev = None
    setting = None
    previous_hit = set()
    for row in rows:
        a, t = row["angle"], row["t"]
        hit = touches(row)
        gap = 210*abs(math.sin(math.radians(a)))
        caught = latched(row) and 3.6-row["lift"] >= TOL["tip_mm"]-FIT_MM and gap <= TOL["gap_mm"]+FIT_MM

        def cross(deg):
            return t - (t-prev["t"])*(deg-a)/(prev["angle"]-a)

        # Compare actual unwrapped settings. Slow motion can accumulate over
        # many samples, each individually smaller than the position deadband.
        if setting is not None and any(abs(x-y) > .01 for x, y in zip(setting, row["depth"])):
            adjusted = True
            setting = row["depth"]
            pair = 0
        if hit & {"a", "b"}:
            pair = 0
        if "tongue" in (hit | previous_hit) and row["lift"] >= 3.6-FIT_MM:
            lifted = True
        if hit:
            if armed:
                pair = 0
            armed = False
            start = split = end = None
        elif a >= TOL["open_deg"]-MARK_DEG:
            armed = True
            start = split = end = None
        elif armed and prev:
            if prev["angle"] > TOL["start_deg"] >= a:
                start = cross(TOL["start_deg"])
            if start is not None and prev["angle"] > TOL["split_deg"] >= a:
                split = cross(TOL["split_deg"])
                sweep = round(split-start, 2)
                runs.append(dict(at=round(split, 3), sweep=sweep, latch=None, caught=False))
                if lifted and times[0] is None:
                    times[0] = split
                    setting = row["depth"]
                good = adjusted and in_range(sweep, "sweep_s", TIME_S)
                if good and times[1] is None:
                    times[1] = split
            if split is not None:
                if end is None and prev["angle"] > TOL["end_deg"] >= a:
                    end = cross(TOL["end_deg"])
                    latch = round(end-split, 2)
                    runs[-1]["latch"] = latch if latch<=TOL["stall_s"] else "STALL"
                if caught and end is not None and t-split <= TOL["stall_s"]+SAMPLE_S+1e-5:
                    runs[-1]["caught"] = True
                    if good and in_range(latch, "latch_s", TIME_S):
                        pair += 1
                        eligible = pair >= TOL["pair"]
                        if times[2] is None:
                            times[2] = t
                    else:
                        pair = 0
                    armed = False
                elif t-split >= TOL["stall_s"]+SAMPLE_S:
                    if end is None or round(end-split,2) > TOL["stall_s"]:
                        runs[-1]["latch"] = "STALL"
                    armed = False
                    pair = 0

        # A proof belongs to that catch only. Picking the latch up again
        # cannot restore eligibility without another complete return.
        if not caught or pair < TOL["pair"] or "tongue" in hit:
            proof = None
            eligible = False
        if eligible and hit == {"ear"} and in_range(row["ear_N"], "proof_N", PULL_N):
            if pull is None:
                pull = t
            if t-pull+SAMPLE_S >= TOL["proof_s"]-1e-5 and proof is None:
                proof = t
                if times[3] is None:
                    times[3] = t
        else:
            pull = None
        if proof is not None and not hit and not row["attached"] and still(row):
            if clear is None:
                clear = t
        else:
            clear = None
        prev = row
        previous_hit = hit

    tf = rows[-1]["t"] if rows else 0.
    pred = {}
    for i, name in enumerate(("baseline", "adjusted_sweep", "split_and_catch")):
        pred[name] = dict(ok=times[i] is not None, t=times[i])
    pred["successive_returns"] = dict(ok=pair >= TOL["pair"], consecutive=pair, runs=runs)
    pred["ear_proof"] = dict(ok=proof is not None, at=proof)
    pred["left_caught"] = dict(ok=clear is not None and tf-clear+SAMPLE_S >= TOL["clear_s"]-1e-5, clear_since=clear)
    damage = ("seat_Nm", "ear_N", "side_N", "up_N", "bend_Nmm", "web_Nmm", "pressure_kPa")
    for key in damage:
        pred[key] = damage_result(ep, rows, key, limits[key])
    faults = [dict(load=key, **pred[key]["first_overload"]) for key in damage if not pred[key]["ok"]]
    first_fault = min(faults, key=lambda f: (f["confirmed_s"], f["first_over_limit_s"]), default=None)
    parts = audit["parts"]
    ok = PARTS <= parts.keys() and not audit.get("pose_writes_to_parts_after_reset", 0)
    ok = ok and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True)
                    for v in parts.values())
    ok = ok and all(j["declared"] and (j["kind"] != "suction" or not j["enabled"])
                    for j in audit["joints_referencing_parts"])
    pred["physics_integrity"] = dict(ok=ok)
    success = all(v["ok"] for v in pred.values())
    times.append(tf if success else None)
    stages = [dict(name=n, ok=t is not None, t=t) for n, t in zip(STAGES, times)]
    return dict(success=success, predicates=pred, first_fault=first_fault, stages=stages, tolerances=limits, final_time_s=tf)


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=1))
    sys.exit(0 if result["success"] else 1)
