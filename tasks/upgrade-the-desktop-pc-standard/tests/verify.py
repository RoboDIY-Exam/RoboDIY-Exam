"""Grade ordered service operations and the released assembly from the live record."""
import json
import math
import sys
from pathlib import Path
from statistics import median

PARTS=("cover","old_card","new_card","ssd","latch")
STAGES=["fasteners open","panel on mat","latch down","old card in tray","SSD in socket","SSD clipped","replacement latched","panel secured","done"]
MM_ALLOW = .1
DEG_ALLOW = .1
LOAD_EPS = 1e-6
TOL={"cam_dog_Nm":1.6,"cam_release_range_deg":[50,100],"open_overtravel_deg":12,"home_stop_deg":-.3,"unbraced_shroud_N":14,"shroud_band_half_span_mm":13,"slot_peel_deg":2.5,"skew_pull_mm":.30,"unsupported_ssd_N":2.4,
     "backed_half_span_mm":6,"bearing_active_deg":10,"cam_closed_deg":12,"mat_xy_mm":15,"mat_height_mm":1,"panel_xy_mm":2,"panel_height_mm":.8,
     "panel_tilt_deg":1,"panel_yaw_deg":2,"entry_deg":[20,25],"ssd_wrist_deg":3,"ssd_nose_mm":2,"ssd_flat_deg":1.5,"card_xyz_mm":[2,2,1],
     "card_tilt_deg":2,"clip_limit_N":30,"latch_limit_N":30,"board_limit_N":80,"force_window_s":.1,
     "latch_depth_mm":.8,"tray_floor_allowance_mm":1,"tray_support_N":.02,"floor_N":.02,"release_N":.005,"still_mps":.01,"still_radps":.2,"hold_s":1.}


def contact_readings(r):
    # The task records unrounded support loads and the sum of both jaws.
    # Older p050 traces supply the platform net push for each named pair.
    readings=r.get("contact_load_N",{}).copy()
    for pair,v in r["contacts"].items():
        bodies=pair.split("|")
        if not any(body in PARTS for body in bodies):
            continue
        if ("floor" in bodies or pair=="old_card|red tray" or
                any(body.startswith(("tool:","robot:")) for body in bodies)):
            if pair not in readings:
                readings[pair]=v["N"]
    return readings


def measure_contacts(rows):
    history=[contact_readings(r) for r in rows]
    for i,r in enumerate(rows):
        window=history[max(0,i-1):i+2]
        r["tray_support"]=False
        r["touching"]=set()
        r["ssd_contact"]=False
        r["floor_pairs"]=set()
        for pair in set().union(*window):
            # Treat the missing reading outside the episode as zero.
            loads=[sample.get(pair,0.) for sample in window]
            push=median(loads+[0.]*(3-len(loads)))
            bodies=pair.split("|")
            if pair=="old_card|red tray":
                r["tray_support"]=push>=TOL["tray_support_N"]-LOAD_EPS
            elif "floor" in bodies:
                if push>TOL["floor_N"]+LOAD_EPS:
                    r["floor_pairs"].add(pair)
            elif push>TOL["release_N"]+LOAD_EPS:
                r["touching"].update(body for body in bodies if body in PARTS)
                if "ssd" in bodies and history[i].get(pair,0.) > TOL["release_N"]+LOAD_EPS:
                    # Attribute wrist tilt only to a measured touch. A brief
                    # gap can sit between two loaded contact readings.
                    r["ssd_contact"]=True


def load_history(rows,forces,limit):
    peak=0.
    peak_t=None
    spans=[]
    above=False
    for i in range(2,len(forces)):
        load=median(forces[i-2:i+1])
        t=rows[i]["t"]  # End of the force window, on the event and API physics clock.
        if load>peak:
            peak,peak_t=load,t
        if load>limit+LOAD_EPS:
            if not above:
                spans.append(dict(first_t_s=t,peak_t_s=t,peak_N=load))
            spans[-1]["last_t_s"]=t
            if load>spans[-1]["peak_N"]:
                spans[-1].update(peak_t_s=t,peak_N=load)
        above=load>limit+LOAD_EPS
    return peak,peak_t,spans


def in_tray(r,sp):
    # Project all eight shroud corners, so a card resting across a rim fails.
    p=r["parts"]["old_card"]; w,x,y,z=p["quat_wxyz"]
    axes=((1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)),
          (2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)),(2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)))
    b=sp["bin"]; c=p["pos"]
    cx,cy,cz=[c[i]+axes[i][2]*.057 for i in range(3)]
    spans=[sum(abs(a)*h for a,h in zip(row,(.017,.075,.043))) for row in axes]
    return (abs(cx-b["center_xy"][0])+spans[0] <= b["inner"][0]/2 + MM_ALLOW/1000 and
            abs(cy-b["center_xy"][1])+spans[1] <= b["inner"][1]/2 + MM_ALLOW/1000 and
            b["floor_z"]-(TOL["tray_floor_allowance_mm"]+MM_ALLOW)/1000 <= cz-spans[2] <= b["rim_z"] + MM_ALLOW/1000 and not r["attached"] and
            r["tray_support"] and "old_card" not in r["touching"])


def on_mat(r,sp):
    p=r["parts"]["cover"]["pos"]
    return (math.dist(p[:2],sp["cover"]["rest_xy"])*1000 <= TOL["mat_xy_mm"]+MM_ALLOW
            and abs(p[2]-sp["worktop_z"]-.0015)*1000 <= TOL["mat_height_mm"]+MM_ALLOW
            and r["cover_tilt_deg"] <= TOL["panel_tilt_deg"]+DEG_ALLOW and not r["attached"])


def keeper_released(r,sp):
    # A shallow pilot can stay down by itself. At release the cross-pin is below
    # the strip and has moved into its return leg. Allow 0.1 mm in the trace.
    offset=r["parts"]["latch"]["pos"][1]-sp["latch_xyz"][1]-sp["keeper_offset_m"]
    return (r["latch_down"] and r.get("pilot_detent") and r["latch_depth_mm"]>=3.5
            and sp["keeper_hand"]*offset>=.00128)


def flat(r):
    return (r["ssd_clipped"] and abs(r["ssd_angle_deg"]) <= TOL["ssd_flat_deg"]+DEG_ALLOW
            and math.hypot(*r["ssd_error_mm"]) <= TOL["ssd_nose_mm"]+MM_ALLOW)


def home(r):
    return (r["new_latched"] and all(abs(v)<=lim+MM_ALLOW for v,lim in zip(r["new_error_mm"], TOL["card_xyz_mm"]))
            and r["new_tilt_deg"]<=TOL["card_tilt_deg"]+DEG_ALLOW
            and abs(r["latch_depth_mm"])<=TOL["latch_depth_mm"]+MM_ALLOW)


def seated(r):
    return (r["cover_xy_mm"]<=TOL["panel_xy_mm"]+MM_ALLOW and abs(r["cover_z_mm"])<=TOL["panel_height_mm"]+MM_ALLOW
            and r["cover_tilt_deg"]<=TOL["panel_tilt_deg"]+DEG_ALLOW and r["cover_yaw_deg"]<=TOL["panel_yaw_deg"]+DEG_ALLOW)


def closed(r):
    return (r["cover_opened"] and r["cover_held"] and max(map(abs,r["screw_deg"]))<=TOL["cam_closed_deg"]+DEG_ALLOW
            and seated(r))


def secured_after_seating(rows, start):
    # Both cams must move home while the panel is in the recess. Discard
    # the witness if the panel leaves before the clamp catches.
    furthest = [-math.inf, -math.inf]
    returned = [False, False]
    for j in range(start,len(rows)):
        r = rows[j]
        if not seated(r):
            furthest = [-math.inf, -math.inf]
            returned = [False, False]
            continue
        for k,angle in enumerate(r["screw_deg"]):
            if (furthest[k] > TOL["cam_closed_deg"]-DEG_ALLOW and angle < furthest[k]
                    and abs(angle) <= TOL["cam_closed_deg"]+DEG_ALLOW):
                returned[k] = True
            furthest[k] = max(furthest[k], angle)
        if all(returned) and closed(r):
            return j
    return None


def verify(ep_dir):
    ep=Path(ep_dir)
    read=lambda n:json.loads((ep/n).read_text())
    sp=read("scene_spec.json"); audit=read("audit.json")
    rows=[json.loads(l) for l in (ep/"trace.jsonl").read_text().splitlines() if l.strip()]
    try:
        if not rows:
            raise ValueError("empty trace")
        releases=sp.get("screws",{}).get("release_deg",[])
        if len(releases)!=2 or not all(50. <= v <= 100. for v in releases):
            raise ValueError("missing or invalid cam release angles")
        if sp.get("keeper_hand") not in (-1,1) or not math.isfinite(sp.get("keeper_offset_m",math.nan)):
            raise ValueError("missing keeper fitting")
        strength=sp.get("strength_N",{})
        if any(not 0 < strength.get(k,0) < math.inf for k in ("latch","guide","shoe","edge")):
            raise ValueError("missing material strengths")
        measure_contacts(rows)
    except (KeyError, ValueError) as exc:
        return {"success":False,"predicates":{"trace":{"ok":False,"reason":f"unusable episode record: {exc}"}},
                "stages":[{"name":k,"ok":False,"t":None} for k in STAGES],"tolerances":TOL}
    checks={}; stages=[]; start=0
    events=read("events.json")
    entered=next((e for e in events if e["kind"]=="ssd_entered"),{})
    entry=entered.get("angle_deg")
    # The wrist constraint applies for the whole episode.
    wrist=0.
    for r in rows:
        if not r["ssd_contact"]:
            continue
        if "wrist_tilt_deg" in r:
            wrist=max(wrist,r["wrist_tilt_deg"])
            continue
        w,x,y,z=r["hand_quat"]
        down=2*(x*x+y*y)/(w*w+x*x+y*y+z*z)-1
        wrist=max(wrist,math.degrees(math.acos(max(-1.,min(1.,down)))))
    sequence=[lambda r:r["cover_opened"] and all(a>=b-DEG_ALLOW for a,b in zip(r["screw_deg"],releases)),lambda r:on_mat(r,sp),
              lambda r:keeper_released(r,sp),lambda r:r["old_out"] and in_tray(r,sp),
              lambda r:r["ssd_inserted"] and entry is not None and TOL["entry_deg"][0]-DEG_ALLOW<=entry<=TOL["entry_deg"][1]+DEG_ALLOW and wrist<=TOL["ssd_wrist_deg"]+DEG_ALLOW,flat,home,closed]
    clicks={3:"latch_down",5:"ssd_entered",6:"ssd_clipped",7:"card_home"}
    next_event = 0
    for i,(name,cond) in enumerate(zip(STAGES,sequence),1):
        # A click must occur after the previous operation. A persistent latch bit
        # alone would credit installing the replacement before clipping the SSD.
        previous=stages[-1]["t"] if stages and stages[-1]["ok"] else 0.
        click=previous
        if i in clicks:
            pos=next((j for j in range(next_event,len(events)) if events[j]["kind"]==clicks[i]
                      and events[j]["t"]>=previous-.0001),None)
            click=math.inf if pos is None else events[pos]["t"]
            if pos is not None:
                next_event=pos+1
        if i==8:
            index=secured_after_seating(rows,start)
        else:
            index=next((j for j in range(start,len(rows)) if rows[j]["t"]>=click-.0001 and cond(rows[j])),None)
        stage={"name":name,"ok":index is not None,"t":rows[index]["t"] if index is not None else None}
        checks[f"{i:02d}_"+name.replace(" ","_")]={k:stage[k] for k in ("ok","t")}
        stages.append(stage); start=len(rows) if index is None else index
    fifth=checks["05_SSD_in_socket"]
    fifth.update(max_wrist_deg=round(wrist,3),entry_deg=entry)
    # On the SSD the full vertical load counts, even when the jaws balance at the wrist.
    peaks={}; contact={}; peak_times={}; overloads={}
    top=lambda fs:max((median(fs[i-2:i+1]) for i in range(2,len(fs))),default=0.)
    for k in ("ssd","latch","case","m2 socket","slot","cooler"):
        fs=[r["vertical_load_N"].get(k,0.) for r in rows]
        contact[k]=top(fs)
        graded=fs if k=="ssd" else [min(f,r["wrist_N"]) for f,r in zip(fs,rows)]
        limit={"ssd":TOL["clip_limit_N"], "latch":TOL["latch_limit_N"]}.get(k,TOL["board_limit_N"])
        peaks[k],peak_times[k],spans=load_history(rows,graded,limit)
        if spans:
            overloads[k]=spans
    checks["09_load_limits"]={"ok":not overloads,"peak_N":peaks,"peak_t_s":peak_times,"overloads":overloads,"peak_contact_N":contact,
                              "peak_wrist_N":top([r["wrist_N"] for r in rows])}
    limits={"skew_pull_mm":TOL["skew_pull_mm"], "unsupported_N":TOL["unsupported_ssd_N"]}
    pairs={"sustained_cam_Nm":(("cam0_Nm",TOL["cam_dog_Nm"]),("cam1_Nm",TOL["cam_dog_Nm"])),
           "sustained_wall_N":(("old_shroud_N",TOL["unbraced_shroud_N"]),("shroud_N",TOL["unbraced_shroud_N"])),
           "sustained_service_N":(("clipped_shoe_N",strength["shoe"]),("card_edge_N",strength["edge"])),
           "sustained_keeper_N":(("button_N",strength["latch"]),("carriage_side_N",strength["guide"]))}
    required=set(limits)|set(pairs)|{"damage","peel_deg"}
    if all(required.issubset(r) and all(
            len(r[k])==2 and all(math.isfinite(v) and v>=0 for v in r[k]) for k in pairs) for r in rows):
        fragile={key:top([r[key] for r in rows]) for key in limits}
        # Paired channels already contain peak rolling physics-rate medians.
        for source,channels in pairs.items():
            for i,(key,limit) in enumerate(channels):
                limits[key]=limit
                fragile[key]=max(r[source][i] for r in rows)
        damaged=sorted({name for r in rows for name in r["damage"]})
        checks["13_fragile_parts"]={"ok":not damaged and all(fragile[k]<=v+LOAD_EPS for k,v in limits.items()),
                                   "damage":damaged,"peak_medians":fragile,"limits":limits,
                                   "peak_gripped_skew_deg":top([r["peel_deg"] for r in rows])}
    else:
        checks["13_fragile_parts"]={"ok":False,"reason":"missing fracture measurements"}
    drops=sorted(set().union(*(r["floor_pairs"] for r in rows)))
    checks["10_nothing_on_floor"]={"ok":not drops,"pairs":drops}
    cutoff=rows[-1]["t"]-TOL["hold_s"]
    win=[r for r in rows if r["t"]>=cutoff-1e-5]
    def still(r):
        for k in PARTS:
            p=r["parts"][k]
            if math.hypot(*p["linvel"])>TOL["still_mps"]+.0001 or math.hypot(*p["angvel"])>TOL["still_radps"]+.001: return False
        return not r["attached"] and not r["touching"]
    bad=next((r["t"] for r in win if not (in_tray(r,sp) and flat(r) and home(r) and closed(r) and still(r))),None)
    tick=1/30+.0001
    covered=(rows[0]["t"]<=cutoff+.0001 and win[0]["t"]<=cutoff+tick
             and all(0 < b["t"]-a["t"] <= tick for a,b in zip(win,win[1:])))
    checks["11_released_still"]={"ok":bad is None and covered,"first_violation":bad}
    parts=audit.get("parts",{}); joints=audit.get("joints_referencing_parts",[])
    checks["physics_integrity"]={"number":12,"ok":set(PARTS)==set(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled",True) for v in parts.values())
                                    and all(j.get("declared") and (j.get("kind")!="suction" or not j.get("enabled")) for j in joints)}
    success=all(v["ok"] for v in checks.values())
    stages.append({"name":"done","ok":success,"t":rows[-1]["t"] if success else None})
    return {"success":success,"predicates":checks,"stages":stages,"tolerances":TOL,"final_time_s":rows[-1]["t"]}


if __name__=="__main__":
    result=verify(sys.argv[1]); print(json.dumps(result,indent=2)); sys.exit(0 if result["success"] else 1)
