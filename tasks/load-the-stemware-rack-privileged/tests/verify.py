"""Offline geometric and contact checks for the pull-out stemware rack."""
import json
import math
import sys
from pathlib import Path

import numpy as np


TOL = dict(rim_center_mm=4., rim_plane_mm=1., stem_mm=5., wire_sum_N=.15,
           tab_mm=.7, gap_mm=3., home_mm=1.5, rise_mm=[2.,4.], revolution_deg=360.,
           stem_N=9., wire_N=12., bar_N=6., stop_N=8., side_N=4., click_N=2.4, window_s=.1, touch_N=.02,
           hold_s=1., drift_mm=1., drift_deg=1.)
# Nominal acceptance limits above. Small one-sided allowances cover facet,
# pose and time resolution. Never award a missing support or a partial sweep.
POSITION_MM = .1
PLANE_MM = .2
INDEX_MM = .05
SWEEP_DEG = .25
TIME_S = .0001
SUPPORT_N = .01
HOLD_ANGLE_DEG = .05
# Compare sustained loads to the service rating with one centinewton of slack.
LOAD_MARGIN_N = .01
STAGES = ["both stems seated","combs set for clearance","rack home","done"]
GLASSES = ["wine","flute"]


def axis(part):
    w,x,y,z = part["quat_wxyz"]
    return np.array([2*(w*y+x*z),2*(y*z-w*x),1-2*(x*x+y*y)])


def position(part):
    return np.array(part["pos"])*1000


def measure(row,spec,neighbors=()):
    """Work in the rotating saddle frames. Test the entire rim against the plane of the wires."""
    b = row["parts"]
    pivot = position(b["rack"])
    delta = pivot-1000*np.array(spec["origin"])
    home = (abs(delta[1]-spec["home_mm"])<=TOL["home_mm"]+POSITION_MM and
            TOL["rise_mm"][0]-POSITION_MM<=delta[2]<=TOL["rise_mm"][1]+POSITION_MM)
    gap,headroom = 0.,1e6
    seated,locked = True,True
    info = {}
    for name,side,radius in zip(GLASSES,(1,-1),(23.5,19.)):
        g,c,tab = (b[name+s] for s in ("","Comb","Tab"))
        n = axis(c)
        B = np.array([[n[2],0,-n[0]],[0,1,0],n])
        rim = B@(position(g)-position(c))
        v = axis(g)
        local = B@v
        plane = abs(rim[2])+radius*math.hypot(*local[:2])
        stem = rim+local*((101-rim[2])/max(.00001,local[2]))
        wires = sum(row["wire_stem_N"][name][:2])
        # Bridge an isolated load dropout only while the glass still touches its own
        # fixture and both neighbouring readings confirm support. Geometry is never filtered.
        support_min = TOL["wire_sum_N"]-SUPPORT_N
        if (wires < support_min and len(neighbors) == 2 and
                row["contacts"].get(name+"|"+name+"Comb", {}).get("F", 0.) > 0):
            wires = max(wires, min(sum(r["wire_stem_N"][name][:2]) for r in neighbors))
        # The whole-edge bound already limits tilt. Only the sign is
        # needed to distinguish an inverted glass from an upright one.
        seat = (local[2]>0 and math.hypot(*rim[:2])<=TOL["rim_center_mm"]+POSITION_MM
                and plane<=TOL["rim_plane_mm"]+PLANE_MM
                and math.hypot(*stem[:2])<=TOL["stem_mm"]+POSITION_MM
                and wires>=support_min)
        seated &= bool(seat)
        angle = -side*math.degrees(math.atan2(n[0],n[2]))
        lift = (position(tab)-position(c))@n-82
        # Radial lift and lateral displacement of the index stripe from the nearest valley.
        index = math.hypot(lift,65*math.sin(math.radians(min(abs(angle-i) for i in spec["valleys_deg"]))))
        locked &= index<=TOL["tab_mm"]+INDEX_MM
        # Signed separating distance on the line joining the two pivots, including the bowls.
        foot_r = spec["foot_radii_mm"][name]
        profile = [(0,radius),(35,radius+1),(68,6.3),(160.5,foot_r-3.5),(163.4,foot_r),(165,foot_r)]
        gap += side*position(g)[0]+min(side*v[0]*z-r*math.hypot(v[1],v[2]) for z,r in profile)
        high = position(g)[2]+165*v[2]+foot_r*math.hypot(*v[:2])
        headroom = min(headroom,spec["hub"][2]*1000-high)
        info[name] = dict(rim_mm=rim.round(3).tolist(),plane_mm=round(float(plane),3),
                          stem_mm=stem[:2].round(3).tolist(),angle_deg=round(angle,3),
                          stripe_mm=round(index,3),support_N=round(wires,3))
    w,x,y,z = b["bar"]["quat_wxyz"]
    theta = math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    return bool(seated),bool(locked),float(gap),float(headroom),bool(home),theta,info


def robot(row,except_bar=False):
    for pair,f in row["contacts"].items():
        a,b = pair.split("|")
        if not (a.startswith(("robot:","tool:")) or b.startswith(("robot:","tool:"))):
            continue
        names = {a,b} & row["parts"].keys()
        if except_bar:
            names.discard("bar")
        if names and f["F"]>TOL["touch_N"]:
            return True
    return bool(row.get("attached"))


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep/"scene_spec.json").read_text())
    audit = json.loads((ep/"audit.json").read_text()) if (ep/"audit.json").exists() else {}
    trace = [json.loads(l) for l in (ep/"trace.jsonl").read_text().splitlines() if l.strip()]
    limits = dict(TOL)
    for g,ratings in spec.get("bead_limits_N",{}).items():
        limits.update({g+"."+k:v for k,v in ratings.items()})
    limits["clip_N"] = spec.get("clip_limit_N")
    final = {}
    times = [None]*4
    first_by_feature = {}
    if not trace or trace[-1]["t"]-trace[0]["t"]<TOL["hold_s"]-TIME_S:
        final["record"] = {"ok":False}
    elif not {"home_mm","foot_radii_mm","valleys_deg"} <= spec.keys():
        final["record"] = {"ok":False,"reason":"Missing rail or foot geometry"}
    elif (not all(isinstance(limits.get(g+"."+k),(int,float)) and limits[g+"."+k]>0
                  for g in GLASSES for k in ("edge","thin"))
          or not isinstance(limits["clip_N"],(int,float)) or limits["clip_N"]<=0
          or spec.get("ratchet_hand") not in (-1,1)
          or any("click_N" not in row for row in trace)):
        final["record"] = {"ok":False,"reason":"Missing part ratings or measured ratchet load"}
    elif any("rail_clip|slide" in r["contacts"] and "N" not in r["contacts"]["rail_clip|slide"] for r in trace):
        final["record"] = {"ok":False,"reason":"Missing net rail clip load"}
    elif any(not all({"edge","thin","stop","side"} <= row.get("service_N",{}).get(g,{}).keys()
                     for g in GLASSES) for row in trace):
        final["record"] = {"ok":False,"reason":"Missing measured bead or pawl contact loads"}
    else:
        tf = trace[-1]["t"]
        # Accumulate the unwrapped angle only inside a continuous, loaded proof.
        prev,lo,sweep,theta = None,0.,0.,0.
        first = None
        hold = True
        drift = turn = 0.
        peaks = {}
        past = {}
        for irow,r in enumerate(trace):
            t = r["t"]
            neighbors = (trace[irow-1], trace[irow+1]) if 0 < irow < len(trace)-1 else ()
            seated,locked,gap,above,home,a,info = measure(r,spec,neighbors)
            separated = gap>=TOL["gap_mm"]-POSITION_MM
            adjusted = seated and locked and separated and above>=-POSITION_MM
            # A tool pressing a spring down can briefly mimic a good setting on the lower rails.
            free = not robot(r,True)
            rise = position(r["parts"]["rack"])[2]-1000*spec["origin"][2]
            ready = adjusted and (home or above>=3.-rise-POSITION_MM)
            for i,test in enumerate((seated and free,ready and free,adjusted and home and free)):
                if test and times[i] is None and (i==0 or times[i-1] is not None):
                    times[i] = t
            touch = False
            loads = {"hub.click":r["click_N"], "slide.clip": r["contacts"].get("rail_clip|slide", {}).get("N", 0.)}
            for name,forces in r["wire_stem_N"].items():
                for feature,value in zip(("wire1","wire2","stem"),forces):
                    loads[name+"."+feature] = value
            for name in GLASSES:
                f = r["contacts"].get("bar|"+name,{})
                # Any rotor brush spoils the proof. Only a load on the foot cracks it.
                loads[name+".bar"] = r["foot_N"][name]
                touch |= f.get("F",0.)>TOL["touch_N"]
                for feature in ("edge","thin","stop","side"):
                    loads[name+"."+feature] = r["service_N"][name][feature]
            for key in sorted(loads.keys()|past.keys()):
                history = past.setdefault(key,[0.,0.])
                history.append(loads.get(key,0.))
                median = sorted(history)[1]
                history.pop(0)
                peaks[key] = max(peaks.get(key,0.),median)
                glass,feature = key.split(".")
                limit = limits[key] if key in limits else limits[("wire" if feature.startswith("wire") else feature)+"_N"]
                if median>limit+LOAD_MARGIN_N and key not in first_by_feature:
                    if feature in ("clip","click"):
                        rail = feature=="clip"
                        first_by_feature[key] = dict(t=t,part="rail clip" if rail else "hub click",failure="split rail clip" if rail else "sheared hub click",
                                feature=feature,against="slide keeper" if rail else "ratchet wheel",load_N=median,limit_N=limit,
                                phase=r["phase"],tool=r["tool"])
                        continue
                    source = glass.removesuffix("_cross")
                    other = "flute" if source=="wine" else "wine"
                    fixture = other if glass.endswith("_cross") else source
                    failure = {"wire1":"rim chip","wire2":"rim chip","stem":"broken stem",
                               "bar":"cracked foot","edge":"chipped foot bead","thin":"chipped ground edge",
                               "stop":"torn keeper","side":"sheared pawl tongue"}[feature]
                    part = source+"Tab" if feature in ("stop","side") else source
                    first_by_feature[key] = dict(t=t,part=part,failure=failure,glass=source,
                                          feature="foot" if feature=="bar" else feature,
                                          against={"bar":"bar","edge":"gripper at foot edge","thin":"gripper on unbanded edge","stop":source+"Tab stop",
                                                   "side":source+"Tab at engaged tooth"}.get(feature,fixture+"Comb"),
                                          load_N=median,limit_N=limit,phase=r["phase"],tool=r["tool"])
            if not (adjusted and home) or touch or not free:
                prev,lo,sweep,theta = None,0.,0.,0.
            else:
                if prev is not None:
                    theta += spec["ratchet_hand"]*((a-prev+180)%360-180)
                lo = min(lo,theta)
                sweep = max(sweep,theta-lo)
                prev = a
            complete = sweep>=TOL["revolution_deg"]-SWEEP_DEG
            if t>=tf-TOL["hold_s"]-TIME_S:
                if first is None:
                    first = r
                hold &= adjusted and home and not robot(r) and not touch and complete
                for name,p in r["parts"].items():
                    p0 = first["parts"][name]
                    drift = max(drift,math.dist(p["pos"],p0["pos"])*1000)
                    q,q0 = np.array(p["quat_wxyz"]),np.array(p0["quat_wxyz"])
                    turn = max(turn,math.degrees(2*math.acos(min(1,abs(float(q@q0))/(np.linalg.norm(q)*np.linalg.norm(q0))))))
        final["both_supported"] = {"ok":seated,**info}
        final["tabs_down"] = {"ok":locked}
        final["separation"] = {"ok":separated,"gap_mm":round(gap,3)}
        final["home"] = {"ok":home}
        final["clean_revolution"] = {"ok":complete,"degrees":round(sweep,2),"headroom_mm":round(above,3)}
        for kind in ["stem","wire","bar","edge","thin","stop","side","clip","click"]:
            vals = {k:v for k,v in peaks.items() if "."+kind in k}
            final[kind+"_intact"] = {"ok":bool(vals) and all(k not in first_by_feature for k in vals),"median_peaks_N":vals}
        final["released_and_still"] = {"ok":bool(hold and tf-first["t"]>=TOL["hold_s"]-TIME_S
                                                 and drift<=TOL["drift_mm"]+POSITION_MM
                                                 and turn<=TOL["drift_deg"]+HOLD_ANGLE_DEG),"drift_mm":round(drift,3),"turn_deg":round(turn,3)}
    parts = audit.get("parts",{})
    joints = audit.get("joints_referencing_parts",[])
    final["physics_integrity"] = {"ok":bool(trace and parts and set(parts)==set(trace[-1]["parts"]))
        and all(not p["kinematic"] and not p["gravity_disabled"] and p.get("rigid_body_enabled",True) for p in parts.values())
        and all(j.get("declared") and (j.get("kind")!="suction" or not j.get("enabled")) for j in joints)}
    success = all(p["ok"] for p in final.values()) and times[2] is not None
    if success:
        times[-1] = trace[-1]["t"]
    stages = [dict(name=n,t=t,ok=t is not None) for n,t in zip(STAGES,times)]
    return dict(success=success,predicates=final,stages=stages,tolerances=limits,
                grading_allowances=dict(position_mm=POSITION_MM, rim_plane_mm=PLANE_MM,
                    stripe_mm=INDEX_MM, support_N=SUPPORT_N, sweep_deg=SWEEP_DEG,
                    hold_s=TIME_S, hold_angle_deg=HOLD_ANGLE_DEG, damage_N=LOAD_MARGIN_N),
                first_overload=next(iter(first_by_feature.values()), None),
                first_overload_by_feature=first_by_feature)


if __name__=="__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result,indent=1))
    sys.exit(0 if result["success"] else 1)
