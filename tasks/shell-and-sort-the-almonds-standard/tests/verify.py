"""Score the two work cycles from the recorded mechanism and net contacts."""
import json
import math
import sys
from pathlib import Path

# Published limits. The small allowances cover contact noise and pose precision.
TOL = dict(grip_N=14., tilt_deg=4., skew_mm=9., overrun_mm=.25, end_load_N=2., lining_Nm=.014,
           paddle_N=6.8, split_N=15., puncture_N=6., median_s=.1, clear_mm=3.,
           hold_s=1., speed_m_s=.01, spin_rad_s=.5)
ALLOW = dict(grip_N=.05, tilt_deg=.03, skew_mm=.1, overrun_mm=.005, end_load_N=.05, lining_Nm=.00005,
             paddle_N=.05, split_N=.05, puncture_N=.05, clear_mm=.1, hold_s=.001,
             speed_m_s=.0005, spin_rad_s=.01)
STAGES = ["first almond registered", "first seam peeled", "first lot sorted and second registered", "done"]
FOOD = [k+i for k in ("north","south","kernel") for i in "12"]
PARTS = FOOD + ["wheel","anvil","paddle","land"]


def inside(r,origin,i):
    # Interior faces of the visible dishes, allowing 0.5 mm at a wall/rim.
    for name in ("north","south","kernel"):
        x,y,z = [round((a-b)*1000,9) for a,b in zip(r["parts"][name+i]["pos"],origin)]
        if abs(x)>54.5 or not -107.5<=z<=-55.5: return False
        if name=="kernel":
            if abs(y)>22.5: return False
        elif not 25.5<=abs(y)<=100.5: return False
    return True


def robot(k):
    return k.startswith(("robot:","tool:"))


def tilt(r):
    # Angle of the cap normal to vertical. atan2 also works for rounded quaternions.
    w,x,y,z = r["parts"]["paddle"]["quat_wxyz"]
    return 2*math.degrees(math.atan2(math.hypot(x,y),math.hypot(w,z)))


def loads(r,parts,other,opposed=False):
    total = 0.
    for pair,value in r["contacts"].items():
        a,b = pair.split("|")
        if (a in parts and other(b)) or (b in parts and other(a)):
            force = value["N"]
            if opposed:
                force = max(force,r.get("patch_N",{}).get(pair,0.))
            total += force
    return total


def wall(part):
    return part.startswith(("north","south")) or part in ("land","anvil","Stop")


def contact_evidence(row,parts,robot_only=False):
    found = {}
    for pair,load in row["contacts"].items():
        bodies = pair.split("|")
        if not parts.intersection(bodies) or (robot_only and not any(map(robot,bodies))): continue
        force = max(load["N"],row.get("patch_N",{}).get(pair,0.))
        if force>0.: found[pair] = round(force,4)
    return found


def damage_check(rows,values,limit,unit,parts):
    """Keep the first confirmed overload as well as the worst one."""
    # A difference of two recorded advances can exceed its exact decimal
    # value by a few ulps. Treat equality at the allowance consistently.
    cap = TOL[limit]+ALLOW[limit]+1.e-12
    peak = 0.
    first = None
    for j in range(2,len(values)):
        triple = values[j-2:j+1]
        middle = sorted(triple)[1]
        peak = max(peak,middle)
        if middle<=cap or first is not None: continue
        evidence = []
        for r,value in zip(rows[j-2:j+1],triple):
            if value<=cap: continue
            # Include coexisting loads on these parts for diagnosis. Each
            # entry is an observed contact, not an assertion of causality.
            evidence.append(dict(t=r["t"],value=round(value,7),contacts_N=contact_evidence(r,parts)))
        onset = j-2+next(k for k,value in enumerate(triple) if value>cap)
        r = rows[onset]
        first = dict(t=r["t"],confirmed_t=rows[j]["t"],current=r["current"],registered=r["registered"],
                     advance_mm=r["advance_mm"],unit=unit,samples=evidence)
        # Tilt and ejection can persist after the hand has withdrawn.
        for k in range(onset,-1,-1):
            contacts = contact_evidence(rows[k],parts,robot_only=True)
            if contacts:
                first["last_robot_contact"] = dict(t=rows[k]["t"],contacts_N=contacts)
                break
    result = {"ok":first is None,"peak_"+unit:round(peak,6)}
    if first is not None: result["first_damage"] = first
    return result


def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep/"scene_spec.json").read_text())
    audit = json.loads((ep/"audit.json").read_text())
    trace = [json.loads(line) for line in (ep/"trace.jsonl").open() if line.strip()]
    if len(trace)<3:
        return dict(success=False,predicates={"trace":{"ok":False}},
                    stages=[dict(name=n,ok=False,t=None) for n in STAGES],tolerances=TOL)
    o = sp["origin"]
    pred = {}
    def test(key,ok,**kw):
        pred[key] = dict(ok=bool(ok),**kw)
    def when(start,cond):
        if start is None: return None
        return next((r["t"] for r in trace if r["t"]>=start and cond(r)),None)
    t1 = when(0,lambda r:r["current"]=="1" and r["registered"])
    t2 = when(t1,lambda r:r["current"]=="1" and r["peeled"])
    second = next((r for r in trace if r["current"]=="2" and r["registered"]),None)
    t3 = second["t"] if t2 is not None and second and inside(second,o,"1") else None
    t4 = when(t3,lambda r:r["current"]=="2" and r["peeled"] and r["off_rails"]==2)
    test("first_registered",t1 is not None,t=t1)
    test("first_peeled",t2 is not None,t=t2)
    test("sorted_and_fed",t3 is not None,t=t3)
    test("second_peeled",t4 is not None,t=t4)

    paddle = {"paddle"}
    def check(name,rows,values,limit,unit,parts):
        pred[name] = damage_check(rows,values,limit,unit,parts)
    check("feed_spring",trace,[max(r.get("paddle_N",0.),loads(r,paddle,robot,True))
                                for r in trace],"paddle_N","N",paddle)
    check("feed_flexure",trace,[tilt(r) for r in trace],"tilt_deg","deg",paddle)
    for i,nut in zip("12",sp["nuts"]):
        shells = {"north"+i,"south"+i}
        kernel = {"kernel"+i}
        squeeze = [loads(r,shells,robot,True) if r["current"]==i and not r["cracked"] else 0. for r in trace]
        check("shoulders_"+i,trace,squeeze,"grip_N","N",shells)
        rows = [r for r in trace if r["current"]==i and r["cracked"]]
        first = rows[0]["advance_mm"] if rows else 0.
        loaded = TOL["end_load_N"] + ALLOW["end_load_N"]
        excess = [max(0.,r["advance_mm"]-first) if not r["peeled"] and r["axial_N"]>loaded else 0. for r in rows]
        check("rib_"+i,rows,excess,"overrun_mm","mm",shells|{"wheel","land","anvil","Stop"})
        side = "north" if nut["bound"]==1 else "south"
        check("lining_"+i,rows,[r[side+"_Nm"] for r in rows],"lining_Nm","Nm",{side+i})
        skew = [r["skew_mm"] if r["current"]==i else 0. for r in trace]
        check("ejector_"+i,trace,skew,"skew_mm","mm",shells)
        check("whole_"+i,trace,[loads(r,kernel,wall) for r in trace],"split_N","N",kernel)
        skin = [max(r.get("skin_N"+i,0.),loads(r,kernel,robot,True)) for r in trace]
        check("skin_"+i,trace,skin,"puncture_N","N",kernel)

    end = trace[-1]["t"]
    start = len(trace)-1
    while start>0 and end-trace[start]["t"]<TOL["hold_s"]-ALLOW["hold_s"]:
        start -= 1
    win = trace[start:]
    test("held",end-win[0]["t"]>=TOL["hold_s"]-ALLOW["hold_s"])
    for i in "12":
        test("dishes_"+i,all(inside(r,o,i) for r in win))
    gap = min(5.5-r["advance_mm"] for r in win)
    test("screw_open",gap>=TOL["clear_mm"]-ALLOW["clear_mm"],clearance_mm=round(gap,3))
    touching = sorted({k for r in win for k,v in r["contacts"].items()
                       if any(robot(p) for p in k.split("|")) and v["N"]>.005})
    test("hands_clear",not touching and not any(r.get("attached") for r in win),contacts=touching)
    for key,limit in [("linvel","speed_m_s"),("angvel","spin_rad_s")]:
        speed,k = max((math.hypot(*r["parts"][k][key]),k) for r in win for k in FOOD)
        test("still_"+key,speed<=TOL[limit]+ALLOW[limit],maximum=round(speed,5),part=k)
    parts = audit.get("parts",{})
    good = set(parts)==set(PARTS) and all(not v["kinematic"] and not v["gravity_disabled"]
             and v.get("rigid_body_enabled",True) for v in parts.values())
    joints = audit.get("joints_referencing_parts",[])
    test("physics_integrity",good and not audit.get("pose_writes_to_parts_after_reset") and
         all(j.get("declared") and (j["kind"]!="suction" or not j.get("enabled")) for j in joints))
    ok = all(p["ok"] for p in pred.values())
    first = min((dict(predicate=k,**p["first_damage"]) for k,p in pred.items() if "first_damage" in p),
                key=lambda d:(d["confirmed_t"],d["t"]),default=None)
    ts = [t1,t2,t3,end if ok else None]
    return dict(success=ok,predicates=pred,stages=[dict(name=n,ok=t is not None,t=t) for n,t in zip(STAGES,ts)],
                first_damage=first,tolerances=TOL,allowances=ALLOW,final_time_s=end)


if __name__=="__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result,indent=1))
    sys.exit(0 if result["success"] else 1)
