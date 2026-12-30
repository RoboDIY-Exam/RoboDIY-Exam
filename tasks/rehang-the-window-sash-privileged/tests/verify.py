"""Grade the ordered installation from the physical witness marks in the episode record."""
from collections import deque
import json
import math
import sys
from itertools import product
from pathlib import Path
import numpy as np

SIDES=("left","right")
STAGES=("shoes level","both bars seated","both latches engaged","travel tested","done")
TOL={"shoe_level_mm":1., "upright_slot_deg":5., "shoulder_mm":1., "service_tilt_deg":65.,
     "service_tilt_tolerance_deg":3., "latch_mm":3., "upright_deg":4., "lift_mm":25.,
     "following_mm":1., "lip_Nm":.18, "nose_N":18., "median_s":.1, "hold_s":1.,
     "keeper_centre_mm":5., "keeper_overlap_mm":3., "bolt_N":12., "sill_N":18., "sash_face_N":32., "floor_N":.5,
     "sill_mm":1., "still_mm":1., "along_cam_mm":6., "across_slot_mm":1.5}

MARK_GRACE_MM = .15
ANGLE_GRACE_DEG = .1
ROW_SECONDS = 1 / 30
CONTACT_NOISE_N = .005
SASH_CORNERS = np.array(list(product((-.140,.140), (-.008,.008), (-.012,.218))))

def within_mm(error, rule):
    return abs(error) <= TOL[rule] + MARK_GRACE_MM

def seat_height(side):
    if "seat_z" in side:
        return side["seat_z"]
    # Earlier records contain the axle and its rotation about the horizontal hinge.
    return side["height"] - .0055 * math.cos(math.radians(side["cam_deg"]))

def keeper_distance(side):
    if "tip_to_keeper_mm" in side:
        return side["tip_to_keeper_mm"]
    return side["tip_room_mm"] - 18.  # keeper mid-plane in earlier records

def centred(side):
    along, across, _ = side["err_mm"]
    return within_mm(along,"along_cam_mm") and within_mm(across,"across_slot_mm")

def engaged(row):
    return (abs(row["sash_deg"])<=TOL["upright_deg"]+ANGLE_GRACE_DEG and
            all(row[k]["latch_mm"]>=TOL["latch_mm"]-MARK_GRACE_MM and not row[k]["braked"] for k in SIDES))

def following(row):
    return all(centred(row[k]) and within_mm(1000*(row[k]["bar_z"]-row[k]["height"]),"following_mm")
               for k in SIDES)

def unattended(row):
    return not (row.get("vacuum") or row.get("attached") or any(
        ("robot:" in key or "tool:" in key) and
        any(part in row["parts"] or part=="shoe" for part in key.split("|")) and v["N"]>CONTACT_NOISE_N
        for key,v in row["contacts"].items()))

def corners(sash):
    w, x, y, z = sash["quat_wxyz"]
    vector = np.array([x,y,z])
    twice_cross = 2*np.cross(vector,SASH_CORNERS)
    return sash["pos"] + SASH_CORNERS + w*twice_cross + np.cross(vector,twice_cross)

def still_hold(rows, released_at):
    if released_at is None:
        return 0.
    end = rows[-1]
    final_corners = corners(end["parts"]["sash"])
    start = end["t"]
    for row in reversed(rows):
        if row["t"] < released_at:
            break
        offsets = corners(row["parts"]["sash"]) - final_corners
        if not within_mm(1000*np.linalg.norm(offsets,axis=1).max(), "still_mm"):
            break
        start = row["t"]
    return end["t"] - start

def verify(ep_dir):
    ep=Path(ep_dir)
    spec=json.loads((ep/"scene_spec.json").read_text())
    audit=json.loads((ep/"audit.json").read_text())
    with (ep/"trace.jsonl").open() as f:
        rows=[json.loads(line) for line in f if line.strip()]
    times=[None]*5
    left0=spec["sill_z"]+spec["seat_m"]["left"]
    left_held=True
    baselines=[]
    lift=0.
    best_level=None
    best_seat=None
    peak_lip=peak_nose=0.
    release_start=None
    final_closed=False
    gate_errors = {k: None for k in SIDES}
    previous = None
    trim = {name: 0. for name in ("left_latch", "right_latch", "sill")}
    floor_windows = {part: deque(maxlen=3) for part in audit.get("parts", {})}
    floor_peak = 0.
    face_window = deque(maxlen=3)
    face_peak = 0.
    complete_face_record = True
    for row in rows:
        if "left" not in row: continue
        l,r=(row[k] for k in SIDES)
        if "sash_face_N" in row:
            face_window.append(row["sash_face_N"])
            if len(face_window)==3:
                face_peak = max(face_peak,sorted(face_window)[1])
        else:
            complete_face_record = False
        peak_lip=max(peak_lip,l["lip_Nm"],r["lip_Nm"])
        peak_nose=max(peak_nose,l["nose_N"],r["nose_N"])
        for name,peak in row["trim_peak_N"].items():
            trim[name] = max(trim[name],peak)
        for part,window in floor_windows.items():
            contact=row["contacts"].get("|".join(sorted(("floor",part))))
            window.append(contact["N"] if contact else 0.)
            if len(window)==3:
                floor_peak=max(floor_peak,sorted(window)[1])
        t=row["t"]
        if times[1] is None:
            left_held &= l["braked"] and within_mm(1000*(seat_height(l)-left0),"shoe_level_mm")
            level_error=1000*abs(seat_height(l)-seat_height(r))
            level=(left_held and within_mm(level_error,"shoe_level_mm") and r["braked"]
                   and max(abs(l["cam_deg"]),abs(r["cam_deg"]))<=TOL["upright_slot_deg"]+ANGLE_GRACE_DEG)
            shoe_contact = any("sash" in pair.split("|") and ("_cam" in pair or "shoe" in pair)
                               for pair,contact in row["contacts"].items() if contact["N"]>CONTACT_NOISE_N)
            if level and times[0] is None and not shoe_contact and not any(row[k]["seated"] for k in SIDES):
                times[0]=t
                best_level=round(level_error,4)
            at_service_tilt = abs(row["sash_deg"]+TOL["service_tilt_deg"]) <= TOL["service_tilt_tolerance_deg"]+ANGLE_GRACE_DEG
            if times[0] is not None and level and at_service_tilt and all(row[k]["seated"] for k in SIDES):
                times[1]=t
                best_seat=[row[k]["err_mm"] for k in SIDES]
        if times[1] is not None and previous and previous["t"] >= times[1] and times[2] is None:
            for k in SIDES:
                before,now=previous[k],row[k]
                a,b=keeper_distance(before),keeper_distance(now)
                if b>0:
                    gate_errors[k]=None
                elif a>0>=b:
                    # Interpolate the tip's height and lateral overlap at the keeper mid-plane.
                    u=a/(a-b)
                    def crossing(field):
                        return before[field]+u*(now[field]-before[field])
                    err=crossing("tip_above_gate_mm")
                    if within_mm(err,"keeper_centre_mm") and crossing("tip_overlap_mm")>=TOL["keeper_overlap_mm"]-MARK_GRACE_MM:
                        gate_errors[k]=round(err,3)
        previous=row
        if (times[1] is not None and times[2] is None and all(e is not None for e in gate_errors.values())
                and engaged(row) and following(row)):
            times[2]=t
        if times[2] is not None:
            if engaged(row) and following(row):
                z=tuple(row[k]["bar_z"] for k in SIDES)
                # Either side can settle first. Keep actual simultaneous low points.
                if not any(l<=z[0] and r<=z[1] for l,r in baselines):
                    baselines=[(l,r) for l,r in baselines if l<z[0] or r<z[1]]
                    baselines.append(z)
                lift=max(lift,1000*max(min(z[0]-l,z[1]-r) for l,r in baselines))
                if lift>=TOL["lift_mm"]-MARK_GRACE_MM and times[3] is None: times[3]=t
            else:
                baselines.clear()
        final_closed=(engaged(row) and following(row) and within_mm(1000*(row["bottom_z"]-spec["sill_z"]),"sill_mm")
                      and "sash|sill" in row["contacts"])
        if times[3] is not None and final_closed and unattended(row):
            if release_start is None: release_start=t
        else: release_start=None
    last=rows[-1] if rows else {"t":0}
    hold=still_hold(rows,release_start)
    parts=audit.get("parts",{})
    integrity=(set(parts)=={"sash","left_cam","right_cam","left_latch","right_latch"} and
               all(not p["kinematic"] and not p["gravity_disabled"] and p.get("rigid_body_enabled",True) for p in parts.values())
               and not audit.get("pose_writes_to_parts_after_reset") and
               all(j["declared"] and j["kind"]=="task_mechanism" for j in audit["joints_referencing_parts"]))
    predicates={"1_shoes_level":{"ok":times[0] is not None,"difference_mm":best_level},
                "2_both_shoulders_seated":{"ok":times[1] is not None,"xyz_in_slot_mm":best_seat},
                "3_upright_latches":{"ok":times[2] is not None,
                                     "keeper_crossing_error_mm":gate_errors,
                                     "final_tips_mm":[last.get(k,{}).get("latch_mm") for k in SIDES]},
                "4_test_travel":{"ok":times[3] is not None,"continuous_lift_mm":round(lift,3)},
                "4_closed_and_released":{"ok":final_closed and hold>=TOL["hold_s"]-ROW_SECONDS-1.e-5,"final_still_s":round(hold,3)},
                "cam_lips_intact":{"ok":peak_lip<=.18,"peak_median_Nm":peak_lip},
                "bar_roots_intact":{"ok":peak_nose<=18.,"peak_median_N":peak_nose},
                "tilt_bolts_intact":{"ok":max(trim[k+"_latch"] for k in SIDES)<=12.,
                                     "peak_median_N":[trim[k+"_latch"] for k in SIDES]},
                "sill_clip_intact":{"ok":trim["sill"]<=18.,"peak_median_N":trim["sill"]},
                "nothing_dropped":{"ok":floor_peak<=.5,"peak_median_N":floor_peak},
                "physics_integrity":{"ok":bool(integrity)}}
    # Earlier installations have one shared keeper and no instrumented glazing faces.
    if isinstance(spec.get("keeper_z"),dict):
        predicates["glazing_bead_intact"]={"ok":complete_face_record and len(face_window)==3
                                           and face_peak<=TOL["sash_face_N"],"peak_median_N":face_peak}
    success=all(v["ok"] for v in predicates.values()) and not any(last.get(k,{}).get("broken",False) for k in SIDES)
    if success: times[-1]=last["t"]
    return {"success":success,"predicates":predicates,"stages":[{"name":n,"ok":t is not None,"t":t} for n,t in zip(STAGES,times)],
            "tolerances":TOL,"final_time_s":last["t"]}

if __name__=="__main__":
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
