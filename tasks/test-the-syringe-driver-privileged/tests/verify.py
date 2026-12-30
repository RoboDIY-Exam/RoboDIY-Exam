"""Grade the service test from the recorded motion, loads and drive commands."""
import json
import math
import sys
from pathlib import Path

STAGES = ["barrel clamped", "carriage meshed", "reverse pickup", "done"]
TOL = {"ear_mm": .7, "clamp_closed_mm": 1., "release_lift_mm": 3., "flush_mm": .30,
       "approach_mm": [-69.,-59.], "tip_overlap_mm": 1., "pocket_clearance_mm": .4,
       "start_gap_mm": 1., "entry_advance_mm": .7, "entry_gap_mm": .4,
       "zero_mm": .6, "unloaded_N": .25, "reverse_jog_mm": 1., "tap_hold_s": 1.75, "pickup_mm": .7,
       "alarm_N": [13.,17.], "unload_N": 1., "ear_limit_N":16., "nut_limit_N":12.,
       "rocker_stop_limit_N":8., "wall_limit_N":18., "gauge_stop_limit_N":12., "guide_limit_N":7.5, "tab_pair_limit_N":12., "load_window_s": .1, "free_hold_s": 1., "still_mps": .01, "still_radps": .10}

# Witness lines, face positions and the force scale have finite resolution.
# Damage thresholds are material limits and do not use these allowances.
MM_ALLOWANCE = .05
SCALE_ALLOWANCE_N = .02
# The painted zero line is 0.28 mm wide.
ZERO_LINE_HALF_MM = .14


def seated(r):
    return r["groove"] and max(map(abs,r["ear_mm"]))<=TOL["ear_mm"]+MM_ALLOWANCE


def clamped(r):
    return seated(r) and r["clamp_closed"] and r["clamp_mm"]<=TOL["clamp_closed_mm"]+MM_ALLOWANCE


def flush(r):
    return abs(r["proud_mm"])<=TOL["flush_mm"]+MM_ALLOWANCE


def catch_faults(r):
    faults=[]
    if any(r["detents_open"]): faults.append("catch open")
    if min(r["overlap_mm"])<TOL["tip_overlap_mm"]-MM_ALLOWANCE: faults.append("tip overlap")
    if max(map(abs,r["pocket_gap_mm"]))>TOL["pocket_clearance_mm"]+MM_ALLOWANCE: faults.append("retaining face gap")
    return faults


def interfering_contacts(r, rocker_allowed=False):
    found={}
    for key,val in r["contacts"].items():
        # F also detects opposing contacts from a tool still holding a part.
        if ("robot:" in key or "tool:" in key) and val.get("F",0.)>.05:
            if rocker_allowed and "rocker" in key.split("|"): continue
            if any(x in r["parts"] or x.startswith(("Ledge","tray_")) or x in ("housing","guide_lip","switch_stop") for x in key.split("|")):
                found[key]=val["F"]
    return found


def clear(r, rocker_allowed=False):
    return not (r.get("attached") or r.get("vacuum") or interfering_contacts(r,rocker_allowed))


def free(r):
    return clear(r) and all(math.hypot(*s["linvel"])<TOL["still_mps"] and math.hypot(*s["angvel"])<TOL["still_radps"]
               for s in r["parts"].values())


def alarm_reading_ok(value):
    lo,hi=TOL["alarm_N"]
    return value is not None and lo-SCALE_ALLOWANCE_N<=value<=hi+SCALE_ALLOWANCE_N


def witnesses(r):
    keys=("t","ear_mm","groove","clamp_closed","clamp_mm","proud_mm","detents_open",
          "overlap_mm","pocket_gap_mm","plate_gap_mm","plunger_mm","scale_N","car_mm",
          "jog","jog_count","target_mm","rack_mm","tripped","vacuum","attached")
    return {**{k:r.get(k) for k in keys}, "interfering_contacts_N":interfering_contacts(r,True)}


def drive_faults(r):
    faults=[]
    if not clamped(r): faults.append("barrel seating or clamp")
    if not flush(r): faults.append("nut proud")
    if r.get("vacuum") or r.get("attached"): faults.append("vacuum or attachment")
    if interfering_contacts(r,True): faults.append("fixture contact")
    return faults


class ReverseTap:
    """Measure every attempted pickup, including strokes that fail a start check."""
    def __init__(self, start, press_t, entered):
        self.start=start
        self.press_t=press_t
        self.release_t=None
        self.last_motion_t=press_t
        self.faults={}
        faults=drive_faults(start)+catch_faults(start)
        if not entered: faults.append("no current open entry")
        if abs(start["plunger_mm"])>TOL["zero_mm"]+ZERO_LINE_HALF_MM: faults.append("start index off zero")
        if start["scale_N"]>TOL["unloaded_N"]+SCALE_ALLOWANCE_N: faults.append("start spring loaded")
        self.record(start,faults)

    def record(self,r,faults):
        for fault in faults:
            if fault not in self.faults:
                self.faults[fault]=witnesses(r)

    def observe(self,r,previous):
        faults=drive_faults(r)+catch_faults(r)
        if r["jog_count"]!=self.start["jog_count"]-1: faults.append("reverse command count")
        self.record(r,faults)
        if r["jog"]==0 and self.release_t is None:
            self.release_t=r["t"]
        if any(abs(r[k]-previous[k])>.005 for k in ("target_mm","rack_mm","car_mm","plunger_mm")):
            self.last_motion_t=r["t"]
        return self.release_t is not None and r["t"]-self.last_motion_t>.1

    def finish(self,end):
        drive=round(self.start["target_mm"]-end["target_mm"],4)
        follow=round(self.start["plunger_mm"]-end["plunger_mm"],4)
        faults=[]
        held_s=round((self.release_t if self.release_t is not None else end["t"])-self.press_t,5)
        if self.release_t is None: faults.append("rocker not released")
        if held_s>TOL["tap_hold_s"]+1/30+.00001: faults.append("held into continuous travel")
        if abs(drive-TOL["reverse_jog_mm"])>MM_ALLOWANCE+1e-9: faults.append("drive stroke length")
        if follow<TOL["pickup_mm"]-MM_ALLOWANCE: faults.append("insufficient rod travel")
        self.record(end,faults)
        return {"ok":not self.faults,"press_t":self.press_t,"release_t":self.release_t,"held_s":held_s,
                "start":witnesses(self.start),"end":witnesses(end),"drive_mm":drive,
                "reverse_follow_mm":follow,"failed_checks":self.faults}


def verify(ep_dir):
    ep=Path(ep_dir)
    stage=[None]*4
    opened=inserted=False
    lifted_in_band=False
    band_readings={}
    open_car=None
    forward_start=None
    forward_motion_t=None
    entry=None
    approaches=[]
    approach=None
    current_entry=False
    lost_entries=[]
    reversed_after_trip=False
    unload_start=None
    unload_strokes=[]
    pickup=None
    attempts=[]
    trips=[]
    trip=None
    free_since=None
    last_unsettled=None
    ear_peak=nut_peak=guide_peak=tab_peak=wall_peak=gauge_peak=0.
    rocker_peak=0.
    previous=None
    for line in (ep/"trace.jsonl").open():
        r=json.loads(line)
        t=r["t"]
        ear_peak=max(ear_peak,*r["ear_load_N"])
        nut_peak=max(nut_peak,r["crest_load_N"])
        guide_peak=max(guide_peak,r["guide_load_N"])
        tab_peak=max(tab_peak,r["tab_load_N"])
        if wall_peak is not None:
            wall_peak=max(wall_peak,r["wall_load_N"]) if "wall_load_N" in r else None
        if gauge_peak is not None:
            gauge_peak=max(gauge_peak,r["gauge_load_N"]) if "gauge_load_N" in r else None
        if rocker_peak is not None:
            rocker_peak=max(rocker_peak,r["rocker_stop_N"]) if "rocker_stop_N" in r else None
        if stage[0] is None and clamped(r):
            stage[0]=t
        if stage[0] is not None and stage[1] is None and clamped(r):
            lo,hi=TOL["approach_mm"]
            in_band=lo-MM_ALLOWANCE<=r["car_mm"]<=hi+MM_ALLOWANCE
            if in_band:
                key="closest_flush" if lifted_in_band else "highest_lift"
                old=band_readings.get(key)
                if (old is None or (abs(r["proud_mm"])<abs(old["proud_mm"]) if lifted_in_band
                                    else r["proud_mm"]>old["proud_mm"])):
                    band_readings[key]={k:r[k] for k in ("t","car_mm","proud_mm","plate_gap_mm")}
            if (in_band and r["proud_mm"]>=TOL["release_lift_mm"]-MM_ALLOWANCE
                    and r["plate_gap_mm"]>=TOL["start_gap_mm"]-MM_ALLOWANCE):
                lifted_in_band=True
            if lifted_in_band and in_band and flush(r):
                stage[1]=t
        # Close the old stroke before a new command contributes any motion.
        pressed=previous is not None and r["jog"]!=0 and r["jog"]!=previous["jog"]
        if pickup and pressed:
            attempts.append(pickup.finish(previous))
            pickup=None
            if attempts[-1]["ok"]: stage[2]=previous["t"]
        if pressed and r["jog"]==-1 and stage[2] is None:
            pickup=ReverseTap(previous,t,current_entry)
        if pickup and pickup.observe(r,previous):
            attempts.append(pickup.finish(r))
            pickup=None
            if attempts[-1]["ok"]: stage[2]=t
        if pressed:
            approach=None
            if r["jog"]==1 and stage[2] is None and not current_entry:
                approach={"press_t":t,"start":witnesses(previous),"open_start_car_mm":open_car,
                          "meshed_in_band":stage[1] is not None,"entered":False}
                faults=drive_faults(previous)
                if stage[1] is None: faults.append("no prior mesh in band")
                if open_car is None: faults.append("no open start behind plate")
                if not all(previous["detents_open"]): faults.append("catches not both open")
                approach["failed_checks"]=faults
                approaches.append(approach)
        if approach is not None and not approach["entered"] and "interrupted" not in approach:
            faults=drive_faults(r)
            if not all(r["detents_open"]): faults.append("catches not both open")
            if faults:
                approach["interrupted"]={"failed_checks":faults,"readings":witnesses(r)}
        had_entry=current_entry
        if stage[1] is not None and clamped(r) and flush(r):
            both_open=all(r["detents_open"])
            behind=r["plate_gap_mm"]>=TOL["start_gap_mm"]-MM_ALLOWANCE
            if not both_open or r["jog"]<0:
                open_car=None
            if behind:
                current_entry=False
                if both_open:
                    opened=True
                    if open_car is None and r["jog"]>=0:
                        open_car=r["car_mm"]
            if not both_open or r["jog"]<0 or not clear(r,True):
                forward_start=None
                forward_motion_t=None
            elif (open_car is not None and r["jog"]==1 and previous
                  and previous["jog"]!=1 and all(previous["detents_open"])
                  and clamped(previous) and flush(previous) and clear(previous,True)):
                if forward_start is None: forward_start=previous
                forward_motion_t=t
            if forward_motion_t is not None:
                # A tap queues a stroke. Both the motor target and the physical
                # pusher can still be moving after the rocker springs to neutral.
                if r["jog"]==1 or any(abs(r[k]-previous[k])>.005 for k in ("target_mm","rack_mm","car_mm")):
                    forward_motion_t=t
                elif t-forward_motion_t>.1:
                    forward_motion_t=None
                    approach=None
            if forward_motion_t is not None:
                advance=r["car_mm"]-forward_start["car_mm"]
                driven=r["target_mm"]-forward_start["target_mm"]
                if approach is not None and abs(r["plate_gap_mm"])<=abs(approach.get("gap_mm",float("inf"))):
                    approach.update(t=t,gap_mm=r["plate_gap_mm"],drive_mm=round(driven,3),
                                    advance_mm=round(advance,3),from_open_mm=round(r["car_mm"]-open_car,3))
                if (min(advance,driven,r["car_mm"]-open_car)>=TOL["entry_advance_mm"]-MM_ALLOWANCE
                        and abs(r["plate_gap_mm"])<=TOL["entry_gap_mm"]+MM_ALLOWANCE):
                    if not current_entry:
                        entry={"t":t,"pusher_gap_mm":r["plate_gap_mm"],"advance_mm":round(advance,3),
                               "rocker_released":r["jog"]==0}
                    inserted=current_entry=True
                    if approach is not None: approach["entered"]=True
        else:
            open_car=None
            forward_start=None
            forward_motion_t=None
            current_entry=False
        if had_entry and not current_entry:
            lost_entries.append(witnesses(r))
        if previous and r["tripped"] and not previous["tripped"]:
            faults=drive_faults(r)+catch_faults(r)
            if stage[2] is None: faults.append("no prior reverse pickup")
            if not faults and not alarm_reading_ok(trip):
                trip=r["scale_N"]
                reversed_after_trip=False
                unload_start=None
            if not alarm_reading_ok(r["scale_N"]): faults.append("trip scale out of range")
            trips.append({"t":t,"axial_N":r["axial_N"],"readings":witnesses(r),"failed_checks":faults})
        if trip is not None and pressed and r["jog"]==-1:
            unload_start={"press_t":t,"start_rack_mm":previous["rack_mm"],"retreat_mm":0.}
            unload_strokes.append(unload_start)
        if unload_start is not None:
            faults=drive_faults(r)
            if faults:
                unload_start["interrupted"]={"failed_checks":faults,"readings":witnesses(r)}
                unload_start=None
            elif r["jog"]==1:
                unload_start=None
            elif r["rack_mm"]<unload_start["start_rack_mm"]:
                retreat=round(unload_start["start_rack_mm"]-r["rack_mm"],3)
                unload_start["retreat_mm"]=max(retreat,unload_start["retreat_mm"])
                reversed_after_trip=True
        if (clamped(r) and flush(r) and not catch_faults(r) and r["scale_N"]<=TOL["unload_N"]+SCALE_ALLOWANCE_N
                and r["jog"]==0 and free(r)):
            if free_since is None: free_since=t
        else:
            free_since=None
            last_unsettled=r
        previous=r
    last=previous or {}
    if pickup:
        attempts.append(pickup.finish(last))
        if attempts[-1]["ok"]: stage[2]=last["t"]
    # The onset of the rest interval can fall between adjacent trace rows.
    end_ok=free_since is not None and last["t"]-free_since>=TOL["free_hold_s"]-1/30-.00001
    audit=json.loads((ep/"audit.json").read_text()) if (ep/"audit.json").exists() else {}
    parts=audit.get("parts",{})
    bad_parts={n:p for n,p in parts.items() if p["kinematic"] or p["gravity_disabled"] or not p.get("rigid_body_enabled",True)}
    bad_joints=[j for j in audit.get("joints_referencing_parts",[]) if not j["declared"] or (j.get("kind")=="suction" and j["enabled"])]
    for a in approaches:
        if not a["entered"] and "gap_mm" in a:
            if abs(a["gap_mm"])>TOL["entry_gap_mm"]+MM_ALLOWANCE: a["failed_checks"].append("entry gap")
            if min(a[k] for k in ("advance_mm","drive_mm","from_open_mm"))<TOL["entry_advance_mm"]-MM_ALLOWANCE:
                a["failed_checks"].append("insufficient forward travel")
    travel=next((a["reverse_follow_mm"] for a in attempts if a["ok"]),None)
    pred={"barrel_clamped":{"ok":stage[0] is not None,"final_ear_mm":last.get("ear_mm"),
                            "final_groove":last.get("groove"),"final_clamp_mm":last.get("clamp_mm")},
          "release_and_mesh":{"ok":stage[1] is not None,"lifted_in_band":lifted_in_band,"band_readings":band_readings,
                              "final_face_mm":last.get("car_mm"),"final_proud_mm":last.get("proud_mm")},
          "capture_and_pickup":{"ok":stage[2] is not None,"open_detents":opened,"plate_entered_open":inserted,
                                "entry":entry,"lost_entries":lost_entries,"forward_approaches":approaches,"reverse_taps":attempts,
                                "reverse_follow_mm":travel,"final_overlap_mm":last.get("overlap_mm")},
          "independent_scale_at_trip":{"ok":alarm_reading_ok(trip),"scale_N":trip,"trips":trips},
          "unloaded_and_released":{"ok":end_ok and reversed_after_trip,"final_scale_N":last.get("scale_N"),
                                   "reverse_retreat":reversed_after_trip,
                                   "reverse_strokes":unload_strokes,
                                   "final_rest_s":round(last["t"]-free_since,5) if free_since is not None else 0.},
          "rocker_switch_intact":{"ok":rocker_peak is not None and rocker_peak<=TOL["rocker_stop_limit_N"]
                                       and last.get("switch_broken") is False,"max_median_N":rocker_peak},
          "barrel_wall_intact":{"ok":wall_peak is not None and wall_peak<=TOL["wall_limit_N"] and last.get("crazed") is False,
                                "max_median_N":wall_peak},
          "gauge_stem_intact":{"ok":gauge_peak is not None and gauge_peak<=TOL["gauge_stop_limit_N"] and last.get("gauge_bent") is False,
                               "max_median_N":gauge_peak},
          "flanges_intact":{"ok":ear_peak<=TOL["ear_limit_N"] and not last.get("cracked",True),"max_median_N":ear_peak},
          "nut_intact":{"ok":nut_peak<=TOL["nut_limit_N"] and not last.get("rolled",True),"max_median_N":nut_peak},
          "guide_tongue_intact":{"ok":guide_peak<=TOL["guide_limit_N"] and not last.get("folded",True),
                                  "max_median_N":guide_peak},
          "catch_links_intact":{"ok":tab_peak<=TOL["tab_pair_limit_N"] and not last.get("tab_broken",True),
                                "max_median_N":tab_peak},
          "physics_integrity":{"ok":bool(parts) and not (bad_parts or bad_joints),"part_count":len(parts),
                               "invalid_parts":bad_parts,"invalid_joints":bad_joints}}
    if not end_ok and last_unsettled:
        r=last_unsettled
        pred["unloaded_and_released"]["last_interruption"]={
            **witnesses(r),"interfering_contacts_N":interfering_contacts(r),
            "moving_parts":{n:{"mps":math.hypot(*s["linvel"]),"radps":math.hypot(*s["angvel"])}
                            for n,s in r["parts"].items() if math.hypot(*s["linvel"])>=TOL["still_mps"]
                            or math.hypot(*s["angvel"])>=TOL["still_radps"]}}
    success=all(v["ok"] for v in pred.values())
    if success: stage[-1]=last["t"]
    return {"success":success,"predicates":pred,"stages":[{"name":n,"ok":t is not None,"t":t}
            for n,t in zip(STAGES,stage)],"tolerances":TOL,"final_time_s":last.get("t")}


if __name__=="__main__":
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
