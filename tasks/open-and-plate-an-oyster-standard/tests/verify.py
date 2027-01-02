"""Grade the live shucking record, including irreversible local overloads."""
import json
import math
import sys
from pathlib import Path

import numpy as np

TOL = dict(gape_mm=5., scar_mm=5., depth_mm=1., peel_deg=100., slide_mm=3.,
           cup_side_N=12., pocket_N=1.8, lip_N=2., flake_N=1.8, fringe_mm=7., tension_N=8., bruise_N=7., window_s=.1, nest_mm=6., tilt_deg=10.,
           block_mm=3., lift_mm=1., settle_mm=.5, face_mm=3., linear_mps=.01, angular_rps=.1, hold_s=1.)
STAGES = ["bill open on block", "lid released into bin", "meat slides free", "done"]


def tilt(part):
    _,x,y,_ = part["quat_wxyz"]
    return math.degrees(math.acos(max(-1.,min(1.,1-2*(x*x+y*y)))))


# Nominal limits above are the shop tolerances. Allow a small reading
# error on distances, angles and loads. Physical releases still have to occur.
POSITION_MM = .1
FINE_MM = .05
ANGLE_DEG = .1
FORCE_N = .005
CONTACT_N = .005


def contact(r,a,b):
    return r["contacts"].get("|".join(sorted((a,b))),{}).get("N",0) > CONTACT_N


def hand_load(r, parts):
    return max((v["N"] for k,v in r["contacts"].items()
                if ("robot:" in k or "tool:" in k) and parts.intersection(k.split("|"))), default=0.)


def touching(r, parts):
    return hand_load(r, parts) > CONTACT_N


def seat_pose(r,sp,where):
    cup = r["parts"]["cup"]
    return math.dist(cup["pos"],sp[where])*1000, tilt(cup)


def seated(r,sp,where,tolerance):
    error, angle = seat_pose(r,sp,where)
    return (error <= tolerance + POSITION_MM and angle <= TOL["tilt_deg"] + ANGLE_DEG
            and contact(r,"cup",where))


def sweep_failure(trace, i, spec):
    # Bridge only a missing reading bounded by real contact on both sides.
    # Check each interface separately. Never interpolate the cup pose.
    r = trace[i]
    def held(test):
        return test(r) or (0 < i < len(trace)-1 and test(trace[i-1]) and test(trace[i+1]))

    error, angle = seat_pose(r,spec,"block")
    reasons = []
    if not held(lambda row: touching(row,{"lid"})):
        reasons.append("lid_contact")
    if not held(lambda row: contact(row,"cup","block")):
        reasons.append("block_contact")
    if error > TOL["block_mm"] + POSITION_MM:
        reasons.append("block_offset")
    if angle > TOL["tilt_deg"] + ANGLE_DEG:
        reasons.append("cup_tilt")
    if reasons:
        return {"t":r["t"], "reasons":reasons, "cut_mm":r["cut_top"],
                "lid_hand_N":hand_load(r,{"lid"}), "cup_block_N":r["contacts"].get("block|cup",{}).get("N",0.),
                "block_offset_mm":error, "tilt_deg":angle}


def in_cup(r):
    x,y,z = r["meat_local"]
    pad = POSITION_MM / 1000
    return abs(x) <= .036+pad and -.017-pad <= y <= .022+pad and .005-pad <= z <= .028+pad


def in_bin(r,sp):
    x,y,z = np.subtract(r["parts"]["lid"]["pos"],sp["bin"])
    pad = POSITION_MM / 1000
    return (abs(x) <= .082+pad and abs(y) <= .066+pad and -.002-pad <= z <= .070+pad
            and contact(r,"lid","bin"))


def quiet(r):
    return all(math.hypot(*p["linvel"])<TOL["linear_mps"] and math.hypot(*p["angvel"])<TOL["angular_rps"]
               for p in r["parts"].values())


def damage(trace, series, limit, unit="N"):
    # Keep different flakes separate through the whole rolling 0.1 s
    # window. The failure time is when the first bad window closes.
    peak, first = 0., None
    margin = FORCE_N if unit == "N" else FINE_MM
    for i in range(2,len(trace)):
        for channel,values in enumerate(series):
            value = sorted(values[i-2:i+1])[1]
            peak = max(peak,value)
            if first is None and value > TOL[limit] + margin:
                first = {"t":trace[i]["t"], "first_sample_s":trace[i-2]["t"], "median_"+unit:value}
                if len(series)>1:
                    first["flake_index"] = channel
                if limit == "fringe_mm":
                    first["cup_x_mm"] = [row["meat_local"][0]*1000 for row in trace[i-2:i+1]]
    result = {"ok":first is None, "peak_median_"+unit:round(peak,4)}
    if first:
        result["first_failure"] = first
    return result


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep/"scene_spec.json").read_text())
    trace = [json.loads(line) for line in (ep/"trace.jsonl").open() if line.strip()]
    audit = json.loads((ep/"audit.json").read_text())
    preds,stages = {},[]
    times = [None]*3
    top = lift = base = None
    slide = span = 0.
    lower_length_mm = spec["lower_length"]*1000
    prior_top = prior_base = 0.
    support_failure = None
    start = None
    prev = trace[0]
    for i,r in enumerate(trace):
        if times[0] is None and r["gape_mm"]>=TOL["gape_mm"]-POSITION_MM and not r["peeled"] and seated(r,spec,"block",TOL["block_mm"]):
            times[0] = r["t"]
        if r["cut_top"]>prior_top and support_failure is None:
            support_failure = sweep_failure(trace,i,spec)
        if times[0] is not None and prior_top<TOL["scar_mm"]<=r["cut_top"]:
            top = r
        if (top and lift is None and not r["peeled"]
                and r["gape_mm"] >= top["gape_mm"] + TOL["lift_mm"] - FINE_MM
                and r["rise_mm"] <= TOL["settle_mm"] + FINE_MM):
            lift = r["t"]
        if lift and times[1] is None and r["peeled"] and in_bin(r,spec):
            times[1] = r["t"]
        if times[1] and prior_base<lower_length_mm<=r["cut_base"]:
            base = r
        prior_top,prior_base = r["cut_top"],r["cut_base"]
        # One push must do the work. Drift during handling and a later
        # touch with a wide surface do not demonstrate a successful cut.
        if base and touching(r,{"meat"}) and seated(r,spec,"block",TOL["block_mm"]):
            if start is None:
                start = prev["meat_local"][:2]
                width = 0.
            travel = 1000*math.dist(start,r["meat_local"][:2])
            width = max(width,r.get("face_span_mm",0.))
            span = max(span,width)
            if width>=TOL["face_mm"]-POSITION_MM:
                slide = max(slide,travel)
                if times[2] is None and slide>=TOL["slide_mm"]-POSITION_MM:
                    times[2] = r["t"]
        else:
            start = None
        prev = r
    last = trace[-1]
    for name,t in zip(STAGES,times):
        stages.append({"name":name,"ok":t is not None,"t":t})
        preds[name] = {"ok":t is not None}
    preds["supported_sweep"] = {"ok":support_failure is None}
    if support_failure:
        preds["supported_sweep"]["first_failure"] = support_failure
    preds["broad_face"] = {"ok":span>=TOL["face_mm"]-POSITION_MM,"span_mm":round(span,3)}
    preds["peel"] = {"ok":any(r["angle"]>TOL["peel_deg"] and r["peeled"] for r in trace)}
    preds["cuts"] = {"ok":bool(top and base and lift),"upper_mm":last["cut_top"],
                     "lower_mm":last["cut_base"],"test_lift_s":lift,"slide_mm":slide}
    for name,limit in (("pocket_N","pocket_N"),("cup_side_N","cup_side_N"),("upper_lip","lip_N"),("lower_lip","lip_N"),("tension","tension_N"),("inward","bruise_N")):
        preds[name] = damage(trace,[[r[name] for r in trace]],limit)
    preds["flake"] = damage(trace,[[r["flakes"][i] for r in trace] for i in (0,1)],"flake_N")
    # The soft skirt is measured relative to the moving cup, even in transit.
    drift = [abs(r["meat_local"][0])*1000 for r in trace]
    preds["mantle"] = damage(trace,[drift],"fringe_mm","mm")
    lost = next((r for r in trace if not in_cup(r)),None)
    preds["retained"] = {"ok":lost is None}
    if lost:
        preds["retained"]["first_failure"] = {"t":lost["t"], "meat_local":lost["meat_local"]}
    # A row's speed and contacts describe the interval ENDING there.
    # Exclude the interval just before the final second, even at rounded times.
    win = [r for r in trace if last["t"]-r["t"] < TOL["hold_s"]-1e-5]
    full_hold = last["t"]-trace[0]["t"] >= TOL["hold_s"]-1e-5
    preds["nest"] = {"ok":all(seated(r,spec,"plate",TOL["nest_mm"]) and contact(r,"meat","cup") for r in win),
                     "offset_mm":math.dist(last["parts"]["cup"]["pos"],spec["plate"])*1000}
    preds["bin"] = {"ok":all(in_bin(r,spec) for r in win)}
    preds["clear_and_still"] = {"ok":full_hold and
                                all(quiet(r) and not touching(r,set(r["parts"])) for r in win)}
    parts = audit["parts"]
    joints = audit["joints_referencing_parts"]
    preds["physics_integrity"] = {"ok":bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"]
                                and v.get("rigid_body_enabled",True) for v in parts.values()) and
                                all(j.get("declared") and (j.get("kind")!="suction" or not j.get("enabled")) for j in joints)}
    ok = all(p["ok"] for p in preds.values())
    stages.append({"name":"done","ok":ok,"t":last["t"] if ok else None})
    return {"success":ok,"predicates":preds,"stages":stages,"tolerances":TOL,"final_time_s":last["t"]}


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
