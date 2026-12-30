"""Grade the recorded service procedure, including complete free releases after calibration."""
import json
import sys
from pathlib import Path
from collections import deque

STAGES = ["transport pin withdrawn under support", "horizontal release passed", "inclined release passed", "done"]
TOL = {"release_s":3., "mark_deg":.5, "drift_deg":1.5, "rest_deg_s":1.,
       "pin_home_mm":1., "open_mm":13., "final_s":1., "contact_N":.005,
       "adjustment_deg":3., "pin_axial_N":13., "bush_side_N":8., "nut_torque_Nm":.32,
       "proof_s":.1, "eye_pull_N":6., "guide_push_N":4.5, "guide_clearance_deg":.6, "thrust_ring_N":6., "sleeve_torque_Nm":.006}
PARTS = {"rotor","saddle","head","screw_A","screw_B","pin","brake"}
MARKS = (0,60)
# Allow for the dial and scale readings, and for a release between trace frames.
ANGLE_MARGIN = .05
SCALE_MARGIN_MM = .1
FRAME_S = 1/30 + 1e-5
LEVEL = TOL["mark_deg"] + ANGLE_MARGIN
HOME = TOL["pin_home_mm"] + SCALE_MARGIN_MM
OPEN = TOL["open_mm"] - SCALE_MARGIN_MM
SUPPORT_GAP_S = .12 + 1e-5


def touching(r):
    for pair,force in r["contacts"].items():
        names=pair.split("|")
        if (PARTS|{"stand"}).intersection(names) and any(n.startswith(("robot:","tool:")) for n in names):
            if force["N"]>TOL["contact_N"]:
                return True
    return False


def verify(ep_dir):
    ep=Path(ep_dir)
    audit=json.loads((ep/"audit.json").read_text()) if (ep/"audit.json").exists() else {}
    prev=None
    last_support=-10.
    observations={}
    first_turn={}
    unobserved_turn=None
    crossed_bush=False
    armed_at_home=False
    first_open=None
    last_adjustment=-1.
    last_cmd={ax:None for ax in "AB"}
    unsupported=None
    candidate=None
    releases=[]
    final_start=None
    # Four consecutive readings include both endpoints of a 0.1 s interval.
    load_window = deque(maxlen=4)
    peak_thrust={ax:0. for ax in "AB"}
    peak_sleeve={ax:0. for ax in "AB"}
    torn=False
    ring_set=False
    peak_torque=0.
    peak_pull=0.
    peak_guide=0.
    peak_bush_ratio=0.
    eye_yielded=False
    guide_bent=False
    capture=None
    pilot_clear=False
    guide_angle=json.loads((ep/"scene_spec.json").read_text())["guide_index_deg"]
    bush_trip=None
    stripped=False
    seen_tilt=None
    rest_end=0.
    with (ep/"trace.jsonl").open() as trace:
        for line in trace:
            r=json.loads(line)
            t=r["t"]
            angle=r["tilt_deg"]
            contact=touching(r)
            if r["support_N"]>TOL["contact_N"]:
                last_support=t
            open_pin=r["pin_mm"]>=OPEN
            brakes_off=r["brake_mm"]>=OPEN
            supported=t-last_support<=SUPPORT_GAP_S
            if r["pin_mm"]<=HOME:
                armed_at_home=True
                crossed_bush=False
            if armed_at_home and prev and prev["pin"]<7.5<=r["pin_mm"]:
                crossed_bush=supported and abs(angle)<=LEVEL
                armed_at_home=False
            if first_open is None and crossed_bush and open_pin and supported and abs(angle)<=LEVEL:
                first_open=t
            # The tip must actually cross the guide, then reach the home bore.
            if r.get("guide_sprung", r["pin_mm"]>=TOL["open_mm"]):
                pilot_clear=True
                capture=None
            elif pilot_clear:
                # Use the physical guide transition. For older records, use the
                # scene's alignment and travel conditions together, on every frame.
                entered = (not r["guide_sprung"] if "guide_sprung" in r else
                           r["pin_mm"]<11.0 and abs(angle-guide_angle)<=TOL["guide_clearance_deg"]+ANGLE_MARGIN+1e-5)
                if entered:
                    capture={"t":t,"angle_deg":angle}
                    pilot_clear=False
            if prev and t - prev["t"] > FRAME_S:
                load_window.clear()
            load_window.append(r)
            full_window = len(load_window) == 4 and t - load_window[0]["t"] >= TOL["proof_s"] - 1e-5
            for ax in "AB":
                if full_window:
                    thrust = min(row["thrust_"+ax+"_N"] for row in load_window)
                    sleeve = min(row["sleeve_"+ax+"_Nm"] for row in load_window)
                    peak_thrust[ax] = max(peak_thrust[ax], thrust)
                    peak_sleeve[ax] = max(peak_sleeve[ax], sleeve)
                yaw=r["yaw_"+ax]
                if last_cmd[ax] is None: last_cmd[ax]=yaw
                mark=0 if ax=="A" else 60
                # Count a deliberate, supported turn at the nominal dial reading.
                # Require a clear excess before attributing an improper adjustment.
                margin = -ANGLE_MARGIN if supported and mark in observations else ANGLE_MARGIN
                if abs((yaw-last_cmd[ax]+180)%360-180)>=TOL["adjustment_deg"]+margin:
                    last_cmd[ax]=yaw
                    if ax not in first_turn:
                        first_turn[ax]=t
                        if mark not in observations and unobserved_turn is None:
                            unobserved_turn={"axis":ax,"t":t}
                    last_adjustment=t
                    if not supported and unsupported is None:
                        unsupported={"axis":ax,"t":t}
            if full_window:
                pull = min(row["pin_axial_N"] for row in load_window)
                side = min(row["bush_side_N"] for row in load_window)
                press = min(row["guide_face_push_N"] for row in load_window)
                peak_pull = max(peak_pull, pull)
                peak_guide = max(peak_guide, press)
                ratio = min(pull/TOL["pin_axial_N"], side/TOL["bush_side_N"])
                peak_bush_ratio = max(peak_bush_ratio, ratio)
            if bush_trip is None and (r.get("bush_scored", False) or (full_window and ratio > 1)):
                bush_trip = {"t":t, "pull_N":r["pin_axial_N"], "side_N":r["bush_side_N"]}
            torn |= r["sleeve_torn"]
            ring_set |= r["thrust_ring_set"]
            eye_yielded |= r["eye_yielded"]
            guide_bent |= r["guide_bent"]
            peak_torque=max(peak_torque,r["stop_torque_Nm"])
            stripped |= r["nut_stripped"]
            free=not contact and open_pin and brakes_off and -16.<angle<76.
            if not free:
                candidate=None
            elif prev and prev["contact"] and first_open is not None:
                for mark in MARKS:
                    # Either reading can locate lift-off. If the first clear
                    # reading has drifted off the mark, measure from the last touch.
                    release_angle=angle if abs(angle-mark)<=LEVEL else prev["angle"]
                    if abs(release_angle-mark)<=LEVEL:
                        if mark==0 or any(item["mark"]==0 for item in releases):
                            observations.setdefault(mark,t)
                        if rest_end>=prev["t"]-SUPPORT_GAP_S:
                            candidate={"mark":mark,"start":t,"angle":release_angle,"drift":0.}
            if candidate:
                candidate["drift"]=max(candidate["drift"],abs(angle-candidate["angle"]))
                if candidate["drift"]>TOL["drift_deg"]+ANGLE_MARGIN:
                    candidate=None
                elif t-candidate["start"]>=TOL["release_s"]-FRAME_S:
                    releases.append(dict(candidate,end=t))
                    candidate=None
            if prev and contact and abs(angle-prev["angle"]) <= (TOL["rest_deg_s"]+.05)*(t-prev["t"])+.00001:
                rest_end=t
            if (not contact and r["pin_mm"]<=HOME and abs(angle)<=LEVEL
                    and brakes_off):
                if final_start is None: final_start=t
            else:
                final_start=None
            prev={"pin":r["pin_mm"],"angle":angle,"t":t,"contact":contact}
            seen_tilt=angle
    last_t=prev["t"] if prev else 0.
    first_h=next((item for item in releases if item["mark"]==0),None)
    first_i=next((item for item in releases if item["mark"]==60 and first_h and item["start"]>first_h["end"]),None)
    # The two acceptance releases may be performed in either order after the last turn.
    final_releases={mark:next((item for item in reversed(releases) if item["start"]>last_adjustment and item["mark"]==mark),None) for mark in MARKS}
    span=last_t-final_start if final_start is not None else 0.
    parts=audit.get("parts",{})
    joints=audit.get("joints_referencing_parts",[])
    integrity=(audit.get("pose_writes_to_parts_after_reset")==0 and PARTS<=set(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled",True) for v in parts.values())
               and all(j.get("declared") and (j.get("kind")!="suction" or not j.get("enabled")) for j in joints))
    predicates={"pin_withdrawn_under_support":{"ok":first_open is not None,"t":first_open},
                "supported_adjustments":{"ok":unsupported is None,"first_unsupported_turn":unsupported},
                "observe_then_adjust":{"ok":len(first_turn)==2 and unobserved_turn is None,
                                       "first_free_observation_s":observations,"first_turn_s":first_turn,
                                       "first_out_of_order_turn":unobserved_turn},
                "test_order":{"ok":first_i is not None},
                "horizontal_after_last_turn":{"ok":bool(final_releases[0]),"release":final_releases[0]},
                "inclined_after_last_turn":{"ok":bool(final_releases[60]),"release":final_releases[60]},
                "draw_eye_intact":{"ok":not eye_yielded and peak_pull<=TOL["eye_pull_N"],
                                   "peak_pull_N":peak_pull},
                "pilot_guide_intact":{"ok":not guide_bent and peak_guide<=TOL["guide_push_N"],
                                      "peak_face_push_N":peak_guide},
                "pilot_entered_at_index":{"ok":capture is not None,"capture":capture},
                "bush_intact":{"ok":bush_trip is None,"first_trip":bush_trip,"peak_simultaneous_fraction":round(peak_bush_ratio,5)},
                "locating_sleeves_intact":{"ok":not torn and max(peak_sleeve.values())<=TOL["sleeve_torque_Nm"],
                                          "peak_torque_Nm":peak_sleeve},
                "shaft_thrust_rings_intact":{"ok":not ring_set and max(peak_thrust.values())<=TOL["thrust_ring_N"],
                                            "peak_inward_N":peak_thrust},
                "feed_nuts_intact":{"ok":not stripped and peak_torque<=TOL["nut_torque_Nm"],"peak_end_torque_Nm":peak_torque},
                "secured_and_clear":{"ok":span>=TOL["final_s"]-FRAME_S,"seconds":round(span,3),"tilt_deg":seen_tilt},
                "physics_integrity":{"ok":bool(integrity)}}
    success=all(v["ok"] for v in predicates.values())
    times=[first_open,first_h["end"] if first_h else None,first_i["end"] if first_i else None,last_t if success else None]
    return {"success":success,"predicates":predicates,"stages":[{"name":n,"ok":t is not None,"t":t} for n,t in zip(STAGES,times)],
            "tolerances":TOL,"final_time_s":last_t,"last_adjustment_s":last_adjustment}


if __name__=="__main__":
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
