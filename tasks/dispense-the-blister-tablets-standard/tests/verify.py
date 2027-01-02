"""Independent geometric and process checks on the recorded episode."""
import json
import math
import sys
from pathlib import Path
from statistics import median

STAGES = ["first pocket and cup registered", "first tablet collected",
          "second tablet collected with first parked", "done"]
TOL = dict(registration_mm=2., dock_mm=6., nest_mm=4., floor_mm=2., tilt_deg=5.,
           middle_seat_mm=3., middle_lateral_mm=5.,
           end_mm=1., press_mm=1., inside_allowance_mm=.5, edge_N=2., cup_N=16., inner_N=4., face_N=30.,
           web_N=13., median_s=.1, hold_s=1., linear_mps=.01, angular_rps=.1)
PITCH = {"blue":32, "coral":-32}
# Small allowances for contact settling and the precision of recorded poses and net loads.
POSE_MM = .1
TILT_DEG = .1
LOAD_N = .0005
HOLD_ROUNDING_S = .0001
REST_SPEED_FACTOR = 1.05
SILVER_HEIGHT_M = .11455


def seated(r, sp):
    x,y,z = r["parts"]["pill_plain"]["pos"]
    return (max(abs(z-sp["worktop_z"]-SILVER_HEIGHT_M),
                abs(y-r["parts"]["strip"]["pos"][1]))*1000 <= TOL["middle_seat_mm"]+POSE_MM
            and abs(x-sp["origin"][0])*1000 <= TOL["middle_lateral_mm"]+POSE_MM)


def relative(cup,p):
    """Point in the cup frame, in millimetres."""
    w,x,y,z = cup["quat_wxyz"]
    a,b,c = [1000*(v-u) for u,v in zip(cup["pos"],p)]
    return ((1-2*(y*y+z*z))*a+2*(x*y+w*z)*b+2*(x*z-w*y)*c,
            2*(x*y-w*z)*a+(1-2*(x*x+z*z))*b+2*(y*z+w*x)*c,
            2*(x*z+w*y)*a+2*(y*z-w*x)*b+(1-2*(x*x+y*y))*c)


def upright(cup):
    _,x,y,_ = cup["quat_wxyz"]
    return 1-2*(x*x+y*y) >= math.cos(math.radians(TOL["tilt_deg"]+TILT_DEG))


def inside(row,k,which):
    cup = row["parts"]["cup_"+which]
    pill = row["parts"]["pill_"+k]
    x,y,z = relative(cup,pill["pos"])
    if not (abs(x)<=14 and abs(y)<=14 and 3<=z<=34):
        return False
    # Extent of the actual cylinder along each cup axis, including any tilt.
    w,i,j,l = pill["quat_wxyz"]
    axis = [2*(i*l+w*j),2*(j*l-w*i),1-2*(i*i+j*j)]
    q = relative(cup,[a+b*.001 for a,b in zip(cup["pos"],axis)])
    rx,ry,rz = [7*math.sqrt(max(0,1-u*u))+2.5*abs(u) for u in q]
    gap = TOL["inside_allowance_mm"]
    return abs(x)+rx<=14+gap and abs(y)+ry<=14+gap and 4-gap<=z-rz and z+rz<=33+gap


def located(r,k,sp,nest):
    cup = r["parts"]["cup_"+k]
    p = cup["pos"]
    c = sp["nests"][k] if nest else [*sp["origin"][:2],sp["worktop_z"]+.006]
    return (upright(cup) and math.dist(p[:2],c[:2])*1000<=TOL["nest_mm" if nest else "dock_mm"]+POSE_MM
            and abs(p[2]-c[2])*1000<=TOL["floor_mm"]+POSE_MM)


def registered(r,k,sp):
    return abs(r["strip_mm"]+PITCH[k])<=TOL["registration_mm"]+POSE_MM and located(r,k,sp,False)


def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep/"scene_spec.json").read_text())
    audit = json.loads((ep/"audit.json").read_text()) if (ep/"audit.json").exists() else {}
    preds = {}
    stamps = [None]*4
    order, bad, mixed = [], [], set()
    hist = []
    peaks = dict.fromkeys(("edge_N","face_N","web_N","cup_N","inner_N"), 0.)
    breaches = dict.fromkeys(peaks)
    hold, last = [], None
    middle = True
    for line in (ep/"trace.jsonl").open():
        if not line.strip():
            continue
        r = json.loads(line)
        last = r
        t = r["t"]
        hold.append(r)
        if len(hold)>31:
            hold.pop(0)
        hist.append({"edge_N":r["edges_N"], "face_N":r["face_N"], "web_N":{"strip":r["web_N"]},
                     "cup_N":r["cup_N"], "inner_N":r["inner_N"]})
        if len(hist)==3:
            for field in peaks:
                for key, sample in sorted(hist[-1][field].items()):
                    level = median(h[field][key] for h in hist)
                    peaks[field] = max(peaks[field],level)
                    if breaches[field] is None and level > TOL[field]+LOAD_N:
                        detail = dict(t=t, part=key, median_N=level, load_N=sample, limit_N=TOL[field])
                        if field in ("edge_N", "face_N"):
                            pocket = key
                            if field == "edge_N":
                                side = "left" if key.startswith("left") else "right"
                                detail["side"] = side
                                pocket = key[len(side):]
                            detail.update(part="pill_"+pocket, pocket=pocket, foil_N=r["foil_N"][pocket],
                                          opened=pocket in r["opened"])
                        breaches[field] = detail
            hist.pop(0)
        if "plain" in r["opened"]:
            middle = False
        for k in PITCH:
            if k not in r["opened"]:
                if stamps[0] is None and registered(r,k,sp):
                    stamps[0] = t
                continue
            if k not in order:
                if not registered(r,k,sp):
                    bad.append([t,k,"misregistered at rupture"])
                if order and (stamps[1] is None or not located(r,order[0],sp,True)
                              or not inside(r,order[0],order[0])):
                    bad.append([t,k,"first cup not parked with tablet"])
                order.append(k)
            other = "coral" if k=="blue" else "blue"
            if inside(r,k,other):
                mixed.add(k)
            n = order.index(k)+1
            if (stamps[n] is None and stamps[n-1] is not None and inside(r,k,k)
                    and located(r,k,sp,False) and (n==1 or
                    (located(r,order[0],sp,True) and inside(r,order[0],order[0])))):
                stamps[n] = t
    if last is None:
        return {"success":False,"predicates":{"trace":{"ok":False}},"stages":[]}
    preds["dispense_in_order"] = {"ok":not bad and stamps[2] is not None,
                                  "order":order,"violations":bad}
    preds["no_mix"] = {"ok":not mixed,"wrong_cup":sorted(mixed)}
    for key,v in peaks.items():
        preds[key] = {"ok": v<=TOL[key]+LOAD_N, "peak_median_N":v, "first_breach":breaches[key]}
    preds["middle_sealed"] = {"ok":middle and all(seated(r,sp) for r in hold)}
    for k in PITCH:
        preds[k+"_parked"] = {"ok":all(located(r,k,sp,True) and inside(r,k,k) for r in hold)}
    preds["reset"] = {"ok":all(abs(r["strip_mm"]+48)<=TOL["end_mm"]+POSE_MM and
                          abs(r["stroke_mm"])<=TOL["press_mm"]+POSE_MM for r in hold),
                      "strip_mm":last["strip_mm"],"stroke_mm":last["stroke_mm"]}
    preds["hand_clear"] = {"ok":all(not r.get("attached") and not r.get("vacuum") and
        not any(("robot:" in pair or "tool:" in pair) and contact["N"]>0
                for pair,contact in r["contacts"].items()) for r in hold)}
    span = last["t"]-hold[0]["t"]
    speeds = [max(math.hypot(*p[key]) for r in hold for p in r["parts"].values())
              for key in ("linvel","angvel")]
    preds["settled"] = {"ok":len(hold)>=31 and span>=TOL["hold_s"]-HOLD_ROUNDING_S and
        speeds[0]<=REST_SPEED_FACTOR*TOL["linear_mps"] and speeds[1]<=REST_SPEED_FACTOR*TOL["angular_rps"],
        "seconds":round(span,4),"max_mps_radps":speeds}
    parts = audit.get("parts",{})
    joints = audit.get("joints_referencing_parts",[])
    preds["physics_integrity"] = {"ok":set(parts)==set(last["parts"]) and
        all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled",True)
            for v in parts.values()) and
        all(j.get("declared") and (j.get("kind")!="suction" or not j.get("enabled")) for j in joints)}
    ok = all(p["ok"] for p in preds.values())
    if ok:
        stamps[3] = last["t"]
    return dict(success=ok,predicates=preds,stages=[dict(name=s,ok=t is not None,t=t)
                for s,t in zip(STAGES,stamps)],tolerances=TOL,final_time_s=last["t"],
                scoring_allowances=dict(placement_mm=POSE_MM, tilt_deg=TILT_DEG, load_N=LOAD_N,
                                        hold_rounding_s=HOLD_ROUNDING_S, rest_speed_factor=REST_SPEED_FACTOR))


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
