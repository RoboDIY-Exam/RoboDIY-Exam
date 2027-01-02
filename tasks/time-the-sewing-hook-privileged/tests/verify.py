"""Judge the hand setting and the uninterrupted proof from the live record."""
import json
import math
import sys
from pathlib import Path

STAGES = ["bar rising at setting height", "hook set with clamp open", "clamped crossing verified", "done"]
TOL = dict(rise_mm=[1.7,2.3], gap_mm=[.4,.9], center_mm=.5, thrust_N=[25.,35.],
           reverse_deg=.25, proof_deg=720., top_deg=5., hold_s=1., still_m_s=.01,
           still_rad_s=.1, needle_N=4., tip_N=7., hub_N=60., stud_N=18., bearing_N=6., heel_N=4., overrun_deg=4., window_s=.1)
PARTS = {"needle","hook","crosshead","slide","shaft","screw","wheel"}


# Keep nominal workshop limits in the report. Allow half a last digit on
# settings and one record unit on damage channels (pair pushes round to mN).
SETTING_MM = .005
BAND_PAD = {"rise_mm":SETTING_MM, "gap_mm":SETTING_MM, "thrust_N":.05}
ANGLE_PAD = .005
TIME_PAD = .00002


def band(x,k):
    a,b = TOL[k]
    return a-BAND_PAD[k] <= x <= b+BAND_PAD[k]


def past_bottom(a,b):
    # Compare travel with distance to the next bottom, even across top.
    return b["turn"]-a["turn"] > (180.-a["crank"]) % 360.


def rising(r):
    return 180 < r["crank"] % 360 < 270 and band(r["rise"],"rise_mm")


def robot(key):
    return "tool:" in key or "robot:" in key


def pairs(row):
    return [k for k,v in row["contacts"].items() if v["F"]>0.]


def clear(row):
    return not any(robot(k) and (set(k.split("|")) & (PARTS|{"housing"})) for k in pairs(row))


def parked(r):
    return (abs(math.remainder(r["crank"],360.)) <= TOL["top_deg"] + .05 and band(r["thrust"],"thrust_N")
            and clear(r) and not r.get("attached") and not r.get("vacuum")
            and all(math.hypot(*p["angvel"])<TOL["still_rad_s"] and math.hypot(*p["linvel"])<TOL["still_m_s"]
                    for p in r["parts"].values()))


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep/"scene_spec.json").read_text())
    audit = json.loads((ep/"audit.json").read_text())
    trace = [json.loads(line) for line in (ep/"trace.jsonl").read_text().splitlines() if line.strip()]
    stage = [None]*4
    bottom = False
    tuned = False
    check = None
    best = None
    high = trace[0]["turn"] if trace else 0.
    runs = []
    openings = 0
    for a,b in zip(trace,trace[1:]):
        t = b["t"]
        if past_bottom(a,b):
            bottom = True
        high = max(high,b["turn"])
        reverse = high-b["turn"] > TOL["reverse_deg"] + ANGLE_PAD
        if reverse:
            high = b["turn"]
            bottom = False
        at_rise = bottom and rising(b)
        if at_rise and stage[0] is None:
            stage[0] = t
        if a["locked"] and not b["locked"]:
            openings += 1
        if (at_rise and not b["locked"] and openings and abs(b["hook"])<90
                and abs(b["point"]) <= TOL["center_mm"] + SETTING_MM and band(b["gap"],"gap_mm")):
            tuned = True
            if stage[1] is None:
                stage[1] = t
        if not tuned:
            continue
        touched = any("needle" in k.split("|") or (robot(k) and set(k.split("|")) & {"hook","slide","shaft","crosshead","screw"})
                      for k in pairs(b))
        if reverse or touched or not band(b["thrust"],"thrust_N") or not b["locked"]:
            check = None
            continue
        for c in b["passages"]:
            if c["rise"] >= 16:  # the extra revolution passes the raised bar
                continue
            c = dict(c, t=t)
            valid = rising(c) and band(c["gap"],"gap_mm")
            runs.append({**c,"ok":valid})
            if not valid:
                check = None
            elif check is None:
                if stage[2] is None:
                    stage[2] = t
                check = {"start": c["turn"],"count":0,"t":c["t"]}
            else:
                check["count"] += 1
        if check:
            check["advance"] = b["turn"]-check["start"]
            if best is None or best["advance"]<check["advance"]:
                best = check.copy()
    predicates = {
        "1_forward_survey":{"ok":stage[0] is not None,"t":stage[0]},
        "2_service_alignment":{"ok":tuned,"t":stage[1],"openings":openings},
        "3_clamped_crossing":{"ok":stage[2] is not None,"t":stage[2],"passages":runs[-10:]},
        "4_forward_proof":{"ok":bool(check and check["advance"] >= TOL["proof_deg"] - ANGLE_PAD and check["count"]>=2),
                           "final":check,"longest":best}}
    tf = trace[-1]["t"] if trace else 0.
    # Speeds and contacts describe the interval ENDING at each timestamp.
    # The row at the start boundary describes motion before the last second.
    start = tf - TOL["hold_s"]
    win = [r for r in trace if r["t"] > start + TIME_PAD]
    covered = bool(trace and trace[0]["t"] <= start + TIME_PAD)
    predicates["4_top_park"] = {"ok":bool(covered and win and all(parked(r) for r in win)),
                                 "last_deg":win[-1]["crank"] if win else None}
    for limit in ("needle_N","tip_N","hub_N","stud_N","bearing_N","heel_N","overrun_deg"):
        if limit in ("bearing_N","stud_N"):
            body = "wheel" if limit=="bearing_N" else "screw"
            vals = [sum(c["N"] for k,c in r["contacts"].items() if body in k.split("|")) for r in trace]
            if body=="screw":
                vals = [max(n,r["grip_N"]) for n,r in zip(vals,trace)]
        else:
            vals = [r["thrust" if limit=="hub_N" else limit] for r in trace]
        meds = [sorted(x)[1] for x in zip(vals,vals[1:],vals[2:])]
        pad = .00001 if limit=="overrun_deg" else .001
        first = next((trace[i+2]["t"] for i,m in enumerate(meds) if m > TOL[limit]+pad),None)
        unit = "deg" if limit=="overrun_deg" else "N"
        predicates["5_"+limit] = {"ok":first is None,"first_damage_s":first,
                                  "max_median_"+unit:max(meds,default=0.)}
    parts = audit.get("parts",{})
    joints = audit.get("joints_referencing_parts",[])
    intact = (spec["task"]=="time-the-sewing-hook" and isinstance(spec["seed"],int) and set(parts)==PARTS
              and not audit.get("pose_writes_to_parts_after_reset")
              and all(not p["kinematic"] and not p["gravity_disabled"] and p.get("rigid_body_enabled",True)
                      for p in parts.values())
              and all(j.get("declared") and j["kind"]=="task_mechanism" for j in joints)
              and {j["path"].split("/")[-1] for j in joints if j["enabled"]}=={k+"Drive" for k in PARTS})
    predicates["physics_integrity"] = {"ok":intact}
    ok = all(p["ok"] for p in predicates.values())
    if ok:
        stage[-1] = tf
    return {"success":ok,"predicates":predicates,"stages":[dict(name=n,t=t,ok=t is not None) for n,t in zip(STAGES,stage)],
            "tolerances":TOL,"final_time_s":tf}


if __name__=="__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
