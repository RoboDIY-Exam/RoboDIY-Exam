"""Score the physical record in time order, including the two readings of each pair."""
import json
import math
import statistics
import sys
from pathlib import Path

STAGES = ["mirror retained", "near then far read", "both centred and clamped", "done"]
TOL = {"pad_gap_mm": .4, "keeper_witness_mm": .4, "sill_height_mm": .7, "lateral_mm": 1.5,
       "circle_mm": 1., "flag_stop_deg": 5., "setting_repeat_deg": .5,
       "reading_s": 1., "bevel_N": 8., "bend_Nm": .10, "keeper_ear_N": 2., "clamp_leaf_Nm": .004, "silver_N": .50, "button_pin_N": 5., "stop_leaf_N": .40, "median_s": .1}
MOUNTS = {"blank","keeper","keeper_ear","mirror1","mirror2","stem1","stem2","clamp1","clamp2",
          "mount1","mount2","mount hardware"}


# Published limits above are nominal. Allow one record interval at a timed
# boundary, and small placement, readout and load measurement margins.
POSITION_MARGIN_MM = .05
ANGLE_MARGIN_DEG = .05
HOLD_S = TOL["reading_s"] - 1/30 - 1e-5
# The trace stores loads to at most six decimal places. Keep equality at
# the 0.5% allowance inclusive for both N and N·m.
LOAD_LIMITS = tuple(round(TOL[key] * 1.005, 6) for key in ("bevel_N", "bend_Nm", "bend_Nm"))


def head_change(a,b):
    # These are accumulated screw turns. One full turn advances the screw.
    return round(max(abs(x-y) for x,y in zip(a,b)), 3)


def strongest_pair(pairs):
    names=sorted(set().union(*pairs))
    samples=[(name,[p.get(name,0.) for p in pairs]) for name in names]
    return max(samples,key=lambda pair: statistics.median(pair[1]),default=(None,[0.]*3))


def load_window(rows):
    # Old records contain just the already combined bevel channel.
    pairs=[r.get("bevel_pairs_N",{"blank":r["bevel_N"]}) for r in rows]
    return [strongest_pair(pairs),
            *(strongest_pair([r["bend_pairs_Nm"][i] if "bend_pairs_Nm" in r else
                              {"stem"+str(i+1):r["bend_Nm"][i]} for r in rows]) for i in range(2)),
            *(strongest_pair([r.get("tab_pairs",[{}, {}, {}])[i] for r in rows]) for i in range(3)),
            strongest_pair([r.get("silver_pairs_N",{}) for r in rows]),
            *(strongest_pair([r[key][i] if len(r.get(key,[]))==2 else {} for r in rows])
              for key in ("button_pairs_N","stop_pairs_N") for i in range(2))]



def action_at(ep, row):
    t=row["t"]
    info={"t":t,"phase":row.get("phase"),
          "tool":row.get("tool"),"tcp_m":row.get("tcp"),"jaw_m":row.get("jaw")}
    if row.get("phase") in ("settle","post_finish_hold","init"):
        info["move"]=row["phase"]
        return info
    # API calls are stamped at completion (four decimal places). Keep the
    # first advancing request ending on or after the given trace row.
    log=ep/"api_calls.jsonl"
    if log.exists():
        with log.open() as f:
            for line in f:
                call=json.loads(line)
                if call["t"] >= t-.00006 and call["call"] in (
                    "move_hand","move_joints","set_jaws","set_vacuum","request_tool","wait"):
                    info.update(move=call["call"],args=call["args"],call_end_s=call["t"])
                    break
    return info


def touches(row,names):
    # This detects touch, including opposed jaws whose net wrist push is zero.
    for pair,v in row.get("contacts",{}).items():
        bodies=pair.split("|")
        if names.intersection(bodies) and any(b.startswith(("tool:","robot:")) for b in bodies) and v["F"]>.05:
            return True
    return False


def verify(ep_dir):
    ep=Path(ep_dir)
    audit=json.loads((ep/"audit.json").read_text()) if (ep/"audit.json").exists() else {}
    times=[None]*4
    open_near=None
    open_pair=False
    first_lock=False
    read_near=None
    first_read=False
    reopened=False
    measured_lock=None
    compensated=False
    locked_setting=None
    near_start=far_start=None
    near_held=False
    spec_path=ep/"scene_spec.json"
    spec=json.loads(spec_path.read_text()) if spec_path.exists() else {}
    bevel_limit=spec.get("bevel_rating_N",LOAD_LIMITS[0])
    pin_limits=spec.get("pin_rating_N",[TOL["button_pin_N"]]*2)
    stem_limits=spec.get("stem_rating_Nm",LOAD_LIMITS[1:])
    ear_limit=spec.get("ear_rating_N",TOL["keeper_ear_N"])
    spring_calibrated=("stem_rating_Nm" in spec and "ear_rating_N" in spec)
    springs_recorded=True
    limits=(bevel_limit,*stem_limits,ear_limit,TOL["clamp_leaf_Nm"],TOL["clamp_leaf_Nm"],TOL["silver_N"],
            *pin_limits,TOL["stop_leaf_N"],TOL["stop_leaf_N"])
    peaks=[0.]*len(limits)
    overloads=[None]*len(limits)
    calibrated="bevel_rating_N" in spec and "pin_rating_N" in spec
    ratings_recorded=True
    stops_recorded=True
    buttons_recorded=True
    silver_recorded=True
    tabs_recorded=True
    recent_rows=[]
    last={}
    with (ep/"trace.jsonl").open() as f:
        for line in f:
            if not line.strip():
                continue
            row=json.loads(line)
            last=row
            t=row["t"]
            if "white_windows" in row:
                ratings_recorded=ratings_recorded and calibrated
            if "bend_pairs_Nm" in row or len(row.get("white_windows",[]))>=6 or spring_calibrated:
                springs_recorded=springs_recorded and spring_calibrated and len(row.get("bend_pairs_Nm",[]))==2
            stops_recorded=stops_recorded and len(row.get("stop_pairs_N",[]))==2
            buttons_recorded=buttons_recorded and len(row.get("button_pairs_N",[]))==2
            silver_recorded=silver_recorded and "silver_pairs_N" in row
            tabs_recorded=tabs_recorded and len(row.get("tab_pairs",[]))==3
            recent_rows=(recent_rows+[row])[-3:]
            if len(recent_rows)==3:
                for i,(part,q) in enumerate(load_window(recent_rows)):
                    load=statistics.median(q)
                    peaks[i]=max(peaks[i],load)
                    limit=limits[i]
                    if load>limit and overloads[i] is None:
                        first=next(r for r,v in zip(recent_rows,q) if v>limit)
                        overloads[i]={**action_at(ep,row),"load":load,"body":part,
                            "window_start_s":round(recent_rows[0]["t"]-1/30,5),
                            "first_high_sample":action_at(ep,first)}
            fitted=row["seated"] and row["keeper_closed"] and not touches(row,{"blank"})
            if times[0] is None and fitted and not row.get("attached"):
                times[0]=t
            ang=row["flag_deg"]
            up=abs(ang)<=TOL["flag_stop_deg"]+ANGLE_MARGIN_DEG and row["target"]=="near"
            down=abs(ang+90)<=TOL["flag_stop_deg"]+ANGLE_MARGIN_DEG and row["target"]=="far"
            centred=row["spot_mm"] is not None and math.hypot(*row["spot_mm"])<=TOL["circle_mm"]+POSITION_MARGIN_MM
            setting=row["adjust_deg"]
            locked=all(row["locked"])
            both_open=row.get("clamps_open",not any(row["locked"]))
            clear=not touches(row,MOUNTS) and not row.get("attached")
            if fitted and both_open and clear:
                if up and centred:
                    open_near=setting
                if down and open_near is not None:
                    if times[1] is None:
                        times[1]=t
                    if centred and head_change(open_near,setting)<=TOL["setting_repeat_deg"]+ANGLE_MARGIN_DEG:
                        open_pair=True
                if first_read:
                    reopened=True
                    if measured_lock is not None and head_change(setting,measured_lock)>=TOL["setting_repeat_deg"]-ANGLE_MARGIN_DEG:
                        compensated=True
            if not both_open or not row["seated"] or not row["keeper_closed"]:
                open_near=None
            if locked and open_pair and fitted:
                first_lock=True
                if clear and up:
                    read_near=setting
                if clear and down and read_near is not None and head_change(read_near,setting)<=TOL["setting_repeat_deg"]+ANGLE_MARGIN_DEG:
                    if not first_read:
                        measured_lock=setting
                    first_read=True
            else:
                read_near=None
            if compensated and locked and fitted and clear:
                if locked_setting is not None and head_change(locked_setting,setting)>TOL["setting_repeat_deg"]+ANGLE_MARGIN_DEG:
                    locked_setting=None
                    near_held=False
                    near_start=far_start=None
                if up and centred:
                    if near_start is None:
                        near_start=t
                        if not near_held:
                            locked_setting=setting
                    if t-near_start>=HOLD_S:
                        near_held=True
                else:
                    near_start=None
                if near_held and down and centred and not touches(row,{"flag","lower_button","raise_button","lower_stop","raise_stop","flag striker"}):
                    if times[2] is None:
                        times[2]=t
                    if far_start is None:
                        far_start=t
                else:
                    far_start=None
            else:
                locked_setting=None
                near_start=far_start=None
                near_held=False
    tf=last.get("t",0.)
    far_duration=tf-far_start if far_start is not None else 0.
    parts=audit.get("parts",{})
    required=set(["blank","keeper","flag","lower_button","raise_button","lower_stop","raise_stop"]+[k+str(i) for i in (1,2) for k in ("stem","clamp","mirror")])
    if spring_calibrated:
        required.add("keeper_ear")
    integrity=required<=parts.keys() and all(v.get("rigid_body_enabled",True) and not v["kinematic"]
        and not v["gravity_disabled"] for v in parts.values()) and all(j.get("declared") and
        (j.get("kind")!="suction" or not j["enabled"]) for j in audit.get("joints_referencing_parts",[]))
    preds={
        "mirror_fit":{"ok":times[0] is not None and last.get("seated",False) and last.get("keeper_closed",False),
                      "seated":last.get("seated"),"keeper_closed":last.get("keeper_closed"),
                      "rear_pad_gaps_mm":last.get("gaps_mm"),
                      "fit":{k:last.get(k) for k in ("front_out","pads_covered","lateral_mm","height_mm","witness_mm")},
                      "released":not touches(last,{"blank"}) and not last.get("attached")},
        "near_then_far":{"ok":times[1] is not None},
        "two_distance_alignment":{"ok":open_pair},
        "lock_read_and_retest":{"ok":first_lock and first_read and reopened and compensated and all(last.get("locked",[False]))},
        "final_readings":{"ok":near_held and far_duration>=HOLD_S,
                          "far_hold_s":round(far_duration,3),"far_xy_mm":last.get("spot_mm")},
        "bevel_intact":{"ok":ratings_recorded and overloads[0] is None,"rating_N":bevel_limit,"peak_median_N":round(peaks[0],4),"first_overload":overloads[0]},
        "stems_intact":{"ok":springs_recorded and not any(overloads[1:3]),"ratings_Nm":stem_limits,"peak_median_Nm":peaks[1:3],"first_overload":overloads[1:3]},
        "keeper_ear_intact":{"ok":tabs_recorded and springs_recorded and overloads[3] is None,"rating_N":ear_limit,
                             "peak_median_N":peaks[3],"first_overload":overloads[3]},
        "clamp_leaves_intact":{"ok":tabs_recorded and not any(overloads[4:6]),
                               "peak_median_Nm":peaks[4:6],"first_overload":overloads[4:6]},
        "silver_intact":{"ok":silver_recorded and overloads[6] is None,
                         "peak_median_N":peaks[6],"first_overload":overloads[6]},
        "flag_pins_intact":{"ok":ratings_recorded and buttons_recorded and not any(overloads[7:9]),
                            "ratings_N":pin_limits,"peak_median_N":peaks[7:9],"first_overload":overloads[7:9]},
        "flag_stops_intact":{"ok":stops_recorded and not any(overloads[9:11]),
                            "peak_median_N":peaks[9:11],"first_overload":overloads[9:11]},
        "physics_integrity":{"ok":bool(integrity)}}
    success=all(v["ok"] for v in preds.values()) and all(t is not None for t in times[:3])
    times[3]=tf if success else None
    return {"success":success,"predicates":preds,"stages":[{"name":n,"ok":t is not None,"t":t}
            for n,t in zip(STAGES,times)],"tolerances":{**TOL,"bevel_N":bevel_limit,"bend_Nm":stem_limits,"keeper_ear_N":ear_limit,"button_pin_N":pin_limits},"final_time_s":tf}


if __name__=="__main__":
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
