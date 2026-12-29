"""Grade the recorded physical service sequence, including the settled final assembly."""
import json
import math
import sys
from pathlib import Path
from collections import deque, namedtuple

STAGES = ["bolt released", "yoke clear", "regulator retired", "seal discarded", "seal seated",
          "cap discarded", "regulator seated", "yoke secured", "done"]
TOL = dict(open_deg=720., clear_deg=65., pin_tilt_deg=4., lift_mm=16., seal_xy_mm=.5, seal_z_mm=.40,
           seal_tilt_deg=2., pin_error_mm=.80, foot_z_mm=.5, foot_tilt_deg=1.5, cover_mm=4.,
           bar_deg=2., tight_deg=15., bar_back_deg=10., bolt_open_deg=360., face_N=24., torque_Nm=5., guard_N=150.,
           stand_displacement_mm=3., stand_tilt_deg=3., floor_N=.5,
           cross_deg=60., catch_tilt_deg=2.5, jam_damage_Nm=2., washer_low_Nm=1.9, washer_high_Nm=3.3, washer_hold_s=.3,
           hold_s=1., linear_mps=.01, angular_rps=.10)
# Allow for camera registration, faceted contact edges and pose rounding.
ANGLE_MARGIN = .1  # degrees
FIT_MARGIN = .05   # millimetres
RACK_MARGIN = .1   # millimetres
PARTS = ("yoke","old_reg","unit_a","unit_b","cap_a","cap_b","stud_a","stud_b","old_seal","new_seal")
HoldSample = namedtuple("HoldSample", "row released moving geometry_ok metrics")

def tilt(q):
    w,x,y,z=q
    return math.degrees(math.acos(max(-1.,min(1.,1.-2.*(x*x+y*y)/sum(v*v for v in q)))))

def world_point(body, dx,dy,dz=0.):
    x,y,z=body["pos"]; w,i,j,k=body["quat_wxyz"]
    return (x+(1-2*(j*j+k*k))*dx+2*(i*j-w*k)*dy+2*(i*k+w*j)*dz,
            y+2*(i*j+w*k)*dx+(1-2*(i*i+k*k))*dy+2*(j*k-w*i)*dz,
            z+2*(i*k-w*j)*dx+2*(j*k+w*i)*dy+(1-2*(i*i+j*j))*dz)

# Foot-plane landmarks, the old ring centre and the shoe footprint used by the work order.
TRAYS = {
    "regulator_retired": ("old_reg","red_xy",.133,.105,.801,.816,
        (("centre",0,0),("left shoulder",-.045,0),("right shoulder",.045,0),("back shoulder",0,-.030),("front shoulder",0,.030))),
    "seal_discarded": ("old_seal","scrap_xy",.093,.082,.801,.832,(("centre",0,0),)),
    "cap_discarded": ("cap_","waste_xy",.126,.151,.800,.838,
        (("heel",0,-.018),("toe",0,.108),("right rim",.025,.083),("left rim",-.025,.083))),
}

def tray_check(row, spec, chosen, rule, detail=False):
    part, dest, width, depth, lo, hi, marks = TRAYS[rule]
    if part == "cap_": part += chosen
    bx, by = spec[dest]
    misses = []
    for label, dx, dy in marks:
        x, y, z = world_point(row["parts"][part], dx, dy)
        # Use the very same surfaces for the decision and for the miss distances.
        offsets = (abs(x-bx)-width/2, abs(y-by)-depth/2, lo-z, z-hi)
        if max(offsets) <= .00025: continue
        if not detail: return {"ok": False}
        faces = ("+x wall" if x>bx else "-x wall", "+y wall" if y>by else "-y wall", "bottom", "top")
        misses.append(dict(point=label, world_xyz_m=[x,y,z],
            outside_mm={face:1000*(d-.00025) for face,d in zip(faces,offsets) if d>.00025}))
    ok = not misses and (rule != "cap_discarded" or not row["snaps"][chosen])
    return {"ok":ok, "missed_points":misses} if detail else {"ok":ok}

def related_loads(row, related):
    return {pair:c["N"] for pair,c in row["contacts"].items()
            if c["N"]>0 and related.intersection(pair.split("|"))}

def is_robot_pair(pair):
    return any(n.startswith(("robot:", "tool:")) for n in pair.split("|"))

def evidence(row, related):
    return dict(t=row["t"], tool=row["tool"], tcp_m=row["tcp"], hand_quat=row["hand_quat"],
                joint_targets_rad_m=row["q_cmd"], jaw_m=row["jaw"], wrist_N=row["wrist_N"], contacts_N=related_loads(row,related),
                poses={k:row["parts"][k] for k in related if k in row["parts"]})

def metrics(row, spec, chosen):
    p=row["parts"]; other="b" if chosen=="a" else "a"
    valve=spec["valve"]; cx,cy=valve["center_xy"]; z=valve["top_z"]
    bins = {rule: tray_check(row, spec, chosen, rule) for rule in TRAYS}
    r=p["new_seal"]; x,y,h=r["pos"]; lat=1000*math.hypot(x-cx,y-cy); dz=1000*(h-.0015-spec["groove_z"])
    seal_tilt=tilt(r["quat_wxyz"]); seal_tilt=min(seal_tilt,180.-seal_tilt)   # both faces of the ring are alike
    seal=lat<=TOL["seal_xy_mm"]+FIT_MARGIN and abs(dz)<=TOL["seal_z_mm"]+FIT_MARGIN and seal_tilt<=TOL["seal_tilt_deg"]+ANGLE_MARGIN
    body=p["unit_"+chosen]; foot_z=1000*(body["pos"][2]-z); foot_tilt=tilt(body["quat_wxyz"])
    holes=[world_point(body,*hole) for hole in spec["holes"][chosen]]
    # Both pin patterns also take their foot half a turn round; only on the first does it then still cover the seal (1 mm off centre, not 12).
    errs=min(([1000*math.hypot(h[0]-cx-pin[0],h[1]-cy-pin[1]) for pin,h in zip(valve["pins"],hs)] for hs in (holes,holes[::-1])),key=max)
    contact_pair="|".join(sorted(("unit_"+chosen,"new_seal")))
    seal_contact=contact_pair in row["contacts"] and row["contacts"][contact_pair]["N"]>0.
    offset=1000.*math.hypot(body["pos"][0]-cx,body["pos"][1]-cy)
    covers=offset<=TOL["cover_mm"]+FIT_MARGIN   # half the foot is 13 mm wide, the ring's radius 9 mm
    down=max(errs)<=TOL["pin_error_mm"]+FIT_MARGIN and abs(foot_z)<=TOL["foot_z_mm"]+FIT_MARGIN and covers
    fitted=down and foot_tilt<=TOL["foot_tilt_deg"]+ANGLE_MARGIN and seal_contact
    bar_back=down and abs(row["yoke_deg"])<=TOL["bar_back_deg"]+ANGLE_MARGIN and row["bolt_deg"]>=TOL["bolt_open_deg"]-ANGLE_MARGIN
    spare=p["unit_"+other]; ref=[*spec["stands"][other],spec["worktop_z"]+.047]
    stand=math.dist(spare["pos"],ref)*1000
    tight=(row["clamped"] and abs(row["yoke_deg"])<=TOL["bar_deg"]+ANGLE_MARGIN and abs(row["bolt_deg"])<=TOL["tight_deg"]+ANGLE_MARGIN)
    return {**bins,
            "seal_seated":{"ok":seal,"axis_mm":lat,"floor_error_mm":dz,"tilt_deg":seal_tilt},
            "regulator_seated":{"ok":fitted,"hole_errors_mm":errs,"seal_contact":seal_contact,"height_error_mm":foot_z,"centre_error_mm":offset,"tilt_deg":foot_tilt},
            "yoke_secured":{"ok":tight,"bolt_deg":row["bolt_deg"],"bar_deg":row["yoke_deg"],"bar_back_before_tightening":bar_back},
            "spare_in_stand":{"ok":row["snaps"][other] and not row["protector"][other]["first_click"],
                              "displacement_mm":stand,"tilt_deg":tilt(spare["quat_wxyz"])}}


class SustainedLimit:
    """Keep the measured peak and the first sustained violation with their source rows."""
    def __init__(self, limit, part, related):
        self.limit = limit
        self.part = part
        self.related = set(related)
        self.history = deque(maxlen=3)
        self.raw_peak = self.peak = 0.
        self.first_bad = self.peak_at = None
        self.last_robot_contact = None

    def update(self, row, value, **components):
        self.raw_peak = max(self.raw_peak, value)
        # A spare can coast after the tool has let go. Retain the last
        # loaded robot contact with any part of the monitored assembly.
        robot_loads = {pair:v for pair,v in related_loads(row,self.related).items() if is_robot_pair(pair)}
        if robot_loads:
            self.last_robot_contact = dict(t=row["t"], tool=row["tool"], contacts_N=robot_loads)
        self.history.append((value, row, self.last_robot_contact, components))
        if len(self.history) < 3:
            return
        median_item = sorted(self.history, key=lambda item:item[0])[1]
        sustained = median_item[0]
        def describe(item):
            v, sample, last, details = item
            result=dict(**evidence(sample,self.related), value=v, confirmed_at=row["t"],
                        part=self.part, last_robot_contact=last, **details)
            if self.part in sample["parts"]:
                result["pose"]=sample["parts"][self.part]
            return result
        if sustained > self.peak:
            self.peak = sustained
            self.peak_at = describe(median_item)
        if sustained > self.limit and self.first_bad is None:
            first = next(item for item in self.history if item[0] > self.limit)
            self.first_bad = describe(first)
            self.first_bad.update(sustained=sustained,
                window=[{"t":r["t"], "value":v, "tcp_m":r["tcp"], "hand_quat":r["hand_quat"],
                         "joint_targets_rad_m":r["q_cmd"], "wrist_N":r["wrist_N"],
                         "contacts_N":related_loads(r,self.related), **d} for v,r,_,d in self.history])
        return sustained


def verify(ep_dir):
    ep=Path(ep_dir); spec=json.loads((ep/"scene_spec.json").read_text())
    chosen=next(l for l in "ab" if spec["holes"][l]==spec["valve"]["pins"])
    audit=json.loads((ep/"audit.json").read_text())
    stages=[]; win=deque()
    force_limits = {name:SustainedLimit(TOL[key]+.01, part, [part])
                    for name,key,part in (("seal_face_protected","face_N","new_seal"),
                                          ("tightening_torque","torque_Nm","bolt"),("guard_load","guard_N","guard"))}
    guard_history=deque(maxlen=3); guard_component_peaks=[0.,0.]
    damage={}; floor_evidence={}
    associations = {"regulator_retired":{"old_reg"}, "seal_discarded":{"old_seal"},
                    "cap_discarded":{"cap_"+chosen,"stud_"+chosen}, "seal_seated":{"new_seal"},
                    "regulator_seated":{"unit_"+chosen}, "yoke_secured":{"yoke","bolt"}}
    last_touch={}; last_separation={}; airborne_separation={}
    first_bench_contact=None
    replacement="unit_"+chosen
    bench_pair="bench|"+replacement
    maximum_turn=0.; floor=set(); spare_ok=True
    spare_click=washer_peak_at=best_hold_at=None
    other="b" if chosen=="a" else "a"
    rack_parts=("unit_"+other, "cap_"+other, "stud_"+other)
    stand_travel=SustainedLimit(TOL["stand_displacement_mm"]+RACK_MARGIN, rack_parts[0], rack_parts)
    stand_tilt=SustainedLimit(TOL["stand_tilt_deg"]+ANGLE_MARGIN, rack_parts[0], rack_parts)
    pin_tilt=SustainedLimit(TOL["pin_tilt_deg"]+ANGLE_MARGIN, "old_reg", ["old_reg"])
    lift_history=deque(maxlen=3)
    thread_intact=washer_intact=True
    protector_intact=[True,True]; protector_peak=[0.,0.]
    keeper_passage=None
    thread_started=False; washer_set=False; dwell=best_dwell=washer_peak=jam_peak=0.
    floor_history=deque(maxlen=3)
    prev=None; t=None; withdrew=False; bar_back=False; seated=False
    for line in (ep/"trace.jsonl").open():
        if not line.strip(): continue
        row=json.loads(line); t=row["t"]; parts=row["parts"]
        if prev is None:
            missing=sorted({"thread_state","thread_intact","washer_intact","washer_set",
                            "closing_median_Nm","washer_bearing","washer_median_Nm","protector"}-row.keys())
            if missing:
                return {"success":False,"predicates":{"record":{"ok":False,"missing":missing}},
                        "stages":[],"tolerances":TOL}
        for letter,latch in row["protector"].items():
            for i in range(2):
                part = ("cap_" if i==0 else "stud_")+letter
                if not latch["intact"][i] and part not in damage:
                    damage[part] = dict(**evidence(row,{part,"cap_"+letter,"stud_"+letter,"unit_"+letter}),
                                        strain_mm=latch["peak_mm"][i])
                protector_intact[i] &= latch["intact"][i]
                protector_peak[i] = max(protector_peak[i],latch["peak_mm"][i])
        if prev and prev["snaps"][chosen] and not row["snaps"][chosen]:
            cap=parts["cap_"+chosen]; unit=parts["unit_"+chosen]; stud=parts["stud_"+chosen]
            def projection(parent,child,direction):
                axis=world_point(parent,*direction)
                return sum((tip-base)*(v-base) for tip,base,v in zip(axis,parent["pos"],child["pos"]))
            x_mm=1000*projection(cap,stud,(1,0,0))
            draw_mm=1000*projection(unit,cap,(0,1,0))
            error=abs(x_mm-1000*spec["keeper_x"][chosen])
            # The live keeper releases only through its throat or by fracture.
            # A sampled pose after release is diagnostic, not another physical catch.
            keeper_passage={"ok":row["protector"][chosen]["first_click"] and row["protector"][chosen]["intact"][0],
                            **evidence(row,{"cap_"+chosen,"stud_"+chosen,"unit_"+chosen}),
                            "exit_error_mm":error,"draw_mm":draw_mm}
        final=metrics(row,spec,chosen)
        state=row["thread_state"]; closing=row["closing_median_Nm"]
        if state=="jammed": jam_peak=max(jam_peak,closing)
        if not row["thread_intact"] and "thread" not in damage:
            damage["thread"]=dict(**evidence(row,{"bolt","guard"}),torque_Nm=closing)
        if not row["washer_intact"] and "washer" not in damage:
            damage["washer"]=dict(**evidence(row,{"bolt","new_seal","unit_"+chosen}),torque_Nm=row["washer_median_Nm"])
        thread_intact &= row["thread_intact"]
        washer_intact &= row["washer_intact"]
        if state in ("loose","search","jammed","caught"):
            thread_started=False
        if state=="started": thread_started=True
        if state=="seated" and row["washer_bearing"]:
            washer=row["washer_median_Nm"]
            if washer>washer_peak:
                washer_peak=washer
                washer_peak_at=dict(**evidence(row,{"bolt","new_seal","unit_"+chosen}),torque_Nm=washer)
            washer_intact &= washer<=TOL["washer_high_Nm"]+.01
            dt=min(1./30,max(0.,t-prev["t"])) if prev else 0.
            dwell=dwell+dt if final["regulator_seated"]["ok"] and TOL["washer_low_Nm"]-.01<=washer<=TOL["washer_high_Nm"]+.01 else 0.
            if dwell>best_dwell:
                best_dwell=dwell
                best_hold_at={"from_s":t-dwell,"to_s":t}
            washer_set |= dwell+1e-4>=TOL["washer_hold_s"]
        else:
            dwell=0.
            if state!="seated": washer_set=False
        maximum_turn=max(maximum_turn,row["bolt_deg"])
        # The bolt must be tightened onto the bar, not the bar pushed under a tight bolt.
        yoke=final["yoke_secured"]; bar_back|=yoke["bar_back_before_tightening"]
        yoke.update(ok=yoke["ok"] and bar_back,bar_back_before_tightening=bar_back)
        seated|=final["regulator_seated"]["ok"]   # whatever is still to be put away
        conditions=[row["bolt_deg"]>=TOL["open_deg"]-ANGLE_MARGIN and not row["clamped"],
                    abs(row["yoke_deg"])>=TOL["clear_deg"]-ANGLE_MARGIN and not row["clamped"]]
        conditions.extend(final[k]["ok"] for k in ("regulator_retired","seal_discarded","seal_seated","cap_discarded","regulator_seated","yoke_secured"))
        while len(stages)<len(conditions) and conditions[len(stages)]:
            stages.append({"name":STAGES[len(stages)],"ok":True,"t":t})
        retired=parts["old_reg"]
        lift=1000.*(retired["pos"][2]-spec["valve"]["top_z"])
        spare=final["spare_in_stand"]
        if not spare["ok"] and spare_click is None:
            spare_click=evidence(row,set(rack_parts))
        lift_history.append(lift)
        clear_height=TOL["lift_mm"]-.1
        if not withdrew:
            # Only poses below the pins contribute to the tilt limit. A single
            # high position estimate cannot permanently clear the lift check.
            pin_tilt.update(row, tilt(retired["quat_wxyz"]) if lift<clear_height else 0.)
            withdrew=len(lift_history)==3 and sorted(lift_history)[1]>=clear_height
        travel=stand_travel.update(row, spare["displacement_mm"])
        lean=stand_tilt.update(row, spare["tilt_deg"])
        if travel is not None:
            spare["ok"] &= travel<=stand_travel.limit and lean<=stand_tilt.limit
        spare_ok &= spare["ok"]
        guard=0.; floor_row=set(); release=not row["attached"] and not row["vacuum"]
        for pair,c in row["contacts"].items():
            a,b=pair.split("|"); robot=a.startswith(("robot:","tool:")) or b.startswith(("robot:","tool:"))
            if robot and c["F"]>0 and (a in PARTS or b in PARTS or "bolt" in (a,b)): release=False   # 0: near, not touching
            if robot and "guard" in (a,b): guard+=c["N"]
            if "floor" in (a,b) and (a in PARTS or b in PARTS or "bolt" in (a,b)) and c["N"]>TOL["floor_N"]+.005: floor_row.add(pair)
        floor_history.append((floor_row,row))
        if len(floor_history)==3:
            a,b,c=(pairs for pairs,_ in floor_history)
            confirmed=(a&b)|(a&c)|(b&c)
            for pair in confirmed-floor:
                first=next(r for pairs,r in floor_history if pair in pairs)
                floor_evidence[pair]=dict(**evidence(first,set(pair.split("|"))),confirmed_at=t)
            floor.update(confirmed)
        wrist=row["wrist_N"]   # opposed contacts of a tight socket cancel at the wrist: the smaller number is the push
        force_limits["seal_face_protected"].update(row,row["face_load_N"])
        force_limits["tightening_torque"].update(row,row["bolt_torque_Nm"] if seated else 0.)
        force_limits["guard_load"].update(row,min(guard,wrist),guard_push_N=guard)
        guard_history.append((guard,wrist if guard else 0.))
        if len(guard_history)==3:
            for i,values in enumerate(zip(*guard_history)):
                guard_component_peaks[i]=max(guard_component_peaks[i],sorted(values)[1])
        # Save actual separation, including motion and support at the time. A
        # final bad fit alone cannot tell when the operator lost a carried part.
        robot_parts={n for pair,c in row["contacts"].items() if c["N"]>0 and is_robot_pair(pair) for n in pair.split("|")}
        for rule,related in associations.items():
            if related & robot_parts:
                last_touch[rule]=row
            elif prev is not None and last_touch.get(rule) is prev:
                loss=dict(**evidence(row,related),last_loaded=evidence(prev,related))
                if rule in TRAYS: loss["tray"]=tray_check(row,spec,chosen,rule,detail=True)
                last_separation[rule]=loss
                if not loss["contacts_N"]: airborne_separation[rule]=loss
        if first_bench_contact is None and row["contacts"].get(bench_pair,{}).get("N",0)>0:
            first_bench_contact=dict(**evidence(row,{replacement}),
                                     preceding=evidence(prev,{replacement}) if prev else None)
        moving={}
        if prev is not None:
            dt=max(t-prev["t"],1e-6)
            bolt_speed=math.radians(abs(row["bolt_deg"]-prev["bolt_deg"]))/dt
            if bolt_speed>TOL["angular_rps"]+.001: moving["bolt"]={"angular_rps":bolt_speed}
            for k in PARTS:
                a=prev["parts"][k]; b=parts[k]; speed=math.dist(a["pos"],b["pos"])/dt
                q=a["quat_wxyz"]; u=b["quat_wxyz"]
                dot=abs(sum(x*y for x,y in zip(q,u)))/math.sqrt(sum(x*x for x in q)*sum(x*x for x in u))
                spin=2*math.acos(min(1.,dot))/dt
                if speed>TOL["linear_mps"]+.0001 or spin>TOL["angular_rps"]+.001:
                    moving[k]=dict(linear_mps=speed,angular_rps=spin)
        win.append(HoldSample(row,release,moving,all(v["ok"] for v in final.values()),final))
        while win[0].row["t"]<t-TOL["hold_s"]-1e-4: win.popleft()
        prev=row
    if t is None: return {"success":False,"predicates":{"record":{"ok":False}},"stages":[],"tolerances":TOL}
    final["spare_in_stand"].update(ok=spare_ok,max_displacement_mm=stand_travel.peak,max_tilt_deg=stand_tilt.peak,
        raw_max_displacement_mm=stand_travel.raw_peak,raw_max_tilt_deg=stand_tilt.raw_peak,
        first_bad_travel=stand_travel.first_bad,first_bad_tilt=stand_tilt.first_bad,first_catch_open=spare_click)
    final["bolt_released"]={"ok":maximum_turn>=TOL["open_deg"]-ANGLE_MARGIN,"maximum_deg":maximum_turn}
    final["straight_removal"]={"ok":withdrew and pin_tilt.first_bad is None,"tilt_deg":pin_tilt.peak,
                              "raw_max_tilt_deg":pin_tilt.raw_peak,"first_bad_tilt":pin_tilt.first_bad}
    for name,measurement in force_limits.items():
        final[name]={"ok":measurement.first_bad is None,"peak_median":measurement.peak,
                     "limit":round(measurement.limit-.01,3),"peak_at":measurement.peak_at,"first_bad":measurement.first_bad}
    final["guard_load"].update(peak_median_contact_N=guard_component_peaks[0],peak_median_wrist_N=guard_component_peaks[1])
    final["keeper_passage"]=keeper_passage or {"ok":False}
    for i,(key,limit) in enumerate((("keeper_intact",4.0),("button_root_intact",1.2))):
        final[key]={"ok":protector_intact[i] and protector_peak[i]<=limit+.01,
                    "first_damage":{k:v for k,v in damage.items() if k.startswith(("cap_","stud_")[i])},
                    "peak_median_strain_mm":protector_peak[i],"yield_mm":limit}
    final["thread_started"]={"ok":thread_started}
    final["thread_intact"]={"ok":thread_intact,"peak_jammed_tightening_Nm":jam_peak,"first_damage":damage.get("thread")}
    final["washer_tightened"]={"ok":washer_set and row["washer_set"],"longest_hold_s":best_dwell,"best_interval":best_hold_at}
    final["washer_intact"]={"ok":washer_intact,"peak_seated_tightening_Nm":washer_peak,
                            "peak_at":washer_peak_at,"first_damage":damage.get("washer")}
    final["ordered_stages"]={"ok":len(stages)==len(STAGES)-1,"completed":len(stages)}
    final["released"]={"ok":all(w.released for w in win)}
    final["still"]={"ok":all(not w.moving for w in win)}
    span=t-win[0].row["t"]
    final["final_hold"]={"ok":span>=TOL["hold_s"]-.035 and all(w.geometry_ok for w in win),"span_s":span}
    final["nothing_dropped"]={"ok":not floor,"floor_contacts":sorted(floor),"first_bad":floor_evidence}
    for rule,related in associations.items():
        miss=next((w for w in win if not w.metrics[rule]["ok"]),None)
        if miss is None: continue
        first=miss.row
        details=dict(**evidence(first,related),metrics={k:v for k,v in miss.metrics[rule].items() if k!="ok"})
        if rule in TRAYS:
            details.update(tray_check(first,spec,chosen,rule,detail=True))
        final[rule].update(first_bad_in_final_hold=details,last_separation=last_separation.get(rule),
                           last_unsupported_separation=airborne_separation.get(rule))
        if not final[rule]["ok"] and rule in TRAYS:
            final[rule]["end_placement"]=dict(**evidence(row,related),**tray_check(row,spec,chosen,rule,detail=True))
    if not final["regulator_seated"]["ok"]:
        final["regulator_seated"]["first_bench_contact"]=first_bench_contact
    for observation in win:
        sample=observation.row
        if not observation.released and "first_bad" not in final["released"]:
            final["released"]["first_bad"]=dict(**evidence(sample,set(PARTS)|{"bolt"}),
                attached=sample["attached"],vacuum=sample["vacuum"],
                robot_contacts={k:c for k,c in sample["contacts"].items() if is_robot_pair(k) and c["F"]>0
                                and (set(PARTS)|{"bolt"}).intersection(k.split("|"))})
        if observation.moving and "first_bad" not in final["still"]:
            final["still"]["first_bad"]=dict(**evidence(sample,set(observation.moving)),moving=observation.moving)
    bodies=audit.get("parts",{}); js=audit.get("joints_referencing_parts",[])
    final["physics_integrity"]={"ok":all(k in bodies and not bodies[k]["kinematic"] and not bodies[k]["gravity_disabled"] and bodies[k].get("rigid_body_enabled",True) for k in PARTS) and all(j["declared"] for j in js) and audit.get("pose_writes_to_parts_after_reset")==0}
    success=all(v["ok"] for v in final.values())
    stages.extend({"name":name,"ok":False,"t":None} for name in STAGES[len(stages):-1])
    stages.append({"name":"done","ok":success,"t":t if success else None})
    return dict(success=success,predicates=final,stages=stages,tolerances=TOL,final_time_s=t)

if __name__=="__main__":
    result=verify(sys.argv[1]); print(json.dumps(result,indent=2)); sys.exit(0 if result["success"] else 1)
