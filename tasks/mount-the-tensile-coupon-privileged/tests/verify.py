"""Score one continuous tensile qualification from the 30 Hz physical record."""
import json
import math
import sys
from pathlib import Path
from statistics import median

import numpy as np

STAGES = ["tabs clamped", "balanced preload", "gauge fitted", "done"]
TOL = dict(band_mm=2., preload_N=[8.,12.], preload_Nm=.025, line_mm=.8, zero_mm=.3,
           proof_N=[38.,42.], proof_Nm=.040, slip_mm=.5, proof_mm=[.4,.9], hold_s=1.,
           leaf_Nm=.022, windup_deg=5., lag_mm=.070, witness_Nm=.018, crack_Nm=.075, knife_N=16., ear_N=18., window_s=.1, reset_N=5.,
           entry_y_mm=5., entry_z_mm=4., tray_top_mm=1., open_face_mm=13., line_inboard_mm=15.,
           face_mm=.2, bearing_z_mm=4., hook_mm=.2, blade_low_mm=1., upright_deg=8.,
           tray_clear_mm=12., still_m_s=.01, still_rad_s=.1,
           contact_N=.005)
# Nominal shop tolerances above. Allow a fraction of a camera tick or one
# record interval at a boundary. These allowances never accumulate over time.
POSE_MM = .10
MARK_MM = .05
DIAL_MM = .01
LOAD_N = .05
HOLD_S = TOL["hold_s"] - 1/30 - .00001
UPRIGHT = math.cos(math.radians(TOL["upright_deg"] + .25))
# Result, measured channel, nominal limit, rounding allowance and peak units.
DAMAGE = (
    ("leaf", "leaf", "leaf_Nm", .00001, "peak_Nm"),
    ("coupling", "windup", "windup_deg", .01, "peak_deg"),
    ("hairspring", "lag", "lag_mm", .0001, "peak_mm"),
    ("witness", "bend", "witness_Nm", .00001, "peak_Nm"),
    ("matrix", "bend", "crack_Nm", .00001, "peak_Nm"),
    ("edges", "knife", "knife_N", .005, "peak_N"),
    ("ears", "ear", "ear_N", .005, "peak_N"),
)
ENDS = [(-1,"fixed"),(1,"travel")]
SIDES = [(-1,"near"),(1,"far")]


def axes(p):
    q = np.asarray(p["quat_wxyz"])
    w,x,y,z = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)],
                     [2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)],
                     [2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)]])


def geometry(row):
    """Read each dot in its own shoe frame. Check actual knife and return hook locations in the local laminate frame."""
    parts = row["parts"]
    p = {k:np.asarray(v["pos"])*1000 for k,v in parts.items()}
    dots, lines = [], []
    on_tray = bearing = captured = between = True
    for s,end in ENDS:
        basis = axes(parts[end])
        # The tan tab spans 36 to 97 mm from the split on this half.
        centre = p[end] + s*66.5*basis[0] - p["tray"]
        on_tray &= (abs(centre[1]) <= TOL["entry_y_mm"] + POSE_MM and
                    abs(centre[2]) <= TOL["entry_z_mm"] + POSE_MM)
        for j,side in SIDES:
            key = end+"_"+side
            shoe = "shoe_"+key
            clip = "clip_"+key
            jaw = axes(parts[shoe])
            tab = p[end]+s*78*basis[0]
            dot = tab+j*10*basis[1]+4.1*basis[2]
            dots.append(float(jaw[0] @ (dot-p[shoe])))
            across = basis @ (p[shoe]-p[end])
            bearing &= (abs(j*across[1]-12)<=TOL["face_mm"]+POSE_MM and
                        abs(across[2])<=TOL["bearing_z_mm"]+POSE_MM and basis[2,2]>=UPRIGHT)
            between &= s*(jaw[0] @ (p[shoe]-p[end]-s*20*basis[0]))>=TOL["line_inboard_mm"]-MARK_MM
            blade = basis @ (p[clip]-p[end])
            lines.append(float(blade[0]-s*20))
            # The 2.4 mm undercut clears the back only when the clip has passed the bevel.
            clip_axes = axes(parts[clip])
            hook = basis @ (p[clip]-p[end]-2.4*j*clip_axes[1]-4.6*clip_axes[2])
            captured &= (abs(j*blade[1]-7)<=TOL["face_mm"]+POSE_MM and
                         blade[2]>=-TOL["blade_low_mm"]-POSE_MM and
                         j*hook[1]<=7+MARK_MM and hook[2]<=-4+TOL["hook_mm"]+POSE_MM and
                         clip_axes[2,2]>=UPRIGHT)
    return dots,lines,bool(bearing and between),bool(captured),bool(on_tray)


def contacts(row):
    loads = {}
    touching = set()
    for pair,c in row["contacts"].items():
        n = c["N"]
        names = pair.split("|")
        keys = [k for k in names if k.startswith("clip_")]
        robot = "tool:" in pair or "robot:" in pair
        if keys and (robot or "fixed" in names or "travel" in names):
            slot = ("ear_" if robot else "knife_")+keys[0]
            loads[slot] = loads.get(slot,0.) + n
        if robot and n>TOL["contact_N"]:
            touching.update(k for k in names if not k.startswith(("tool:","robot:")))
    return touching,loads


def inside(v,limits,margin):
    return limits[0]-margin<=v<=limits[1]+margin


def verify(ep_dir):
    path = Path(ep_dir)
    audit = json.loads((path/"audit.json").read_text())
    parts = audit.get("parts",{})
    joints = audit.get("joints_referencing_parts",[])
    intact = (bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled",True)
                                  for v in parts.values()) and all(j["declared"] and j["kind"]!="suction" for j in joints)
              and not audit.get("pose_writes_to_parts_after_reset"))
    peak = dict(leaf=0.,windup=0.,knife=0.,ear=0.,bend=0.,lag=0.)
    first_damage = {}
    starts = [None]*3
    window = []
    entered = seated = balanced = armed = retry = return_started = False
    baseline = high_start = passed = end_start = None
    last_failure = None
    slip = max_line = max_bend = 0.
    floor = set()
    t = 0.
    r = {}
    for line in (path/"trace.jsonl").open():
        row = json.loads(line)
        t,r = row["t"],row["rig"]
        for pair, contact in row["contacts"].items():
            names = pair.split("|")
            if "floor" in names and any(k in parts for k in names) and contact["N"]>TOL["contact_N"]:
                floor.add(pair)
        touch,loads = contacts(row)
        loads.update(leaf=abs(r["leaf"]),windup=abs(r["windup"]),lag=abs(r["lag"]),force=r["force"],bend=abs(r["bend"]))
        window = (window+[loads])[-3:]
        if len(window)<3:
            continue
        def filtered(k):
            return median(w.get(k,0.) for w in window)
        for k in set().union(*window)-{"force"}:
            key = k.split("_")[0]
            peak[key] = max(peak[key],filtered(k))
        for name, channel, limit, margin, _ in DAMAGE:
            if name not in first_damage and peak[channel] > TOL[limit] + margin:
                first_damage[name] = t
        force,bend = filtered("force"),filtered("bend")
        dots,lines,bearing,captured,on_tray = geometry(row)
        bands = max(map(abs,dots))<=TOL["band_mm"]+MARK_MM
        low = inside(force,TOL["preload_N"],LOAD_N)
        near_zero = abs(r["pointer"])<=TOL["zero_mm"]+DIAL_MM
        aligned = max(map(abs,lines))<=TOL["line_mm"]+MARK_MM
        if r["tray"]>=-TOL["tray_top_mm"]-POSE_MM and min(r["shoes"])>=TOL["open_face_mm"]-POSE_MM:
            entered = bands and on_tray
        seated = entered and bearing and bands and r["tray"]<=-TOL["tray_clear_mm"]+POSE_MM
        if seated and starts[0] is None:
            starts[0]=t
        if not seated or (not low and not captured and not armed):
            balanced=False
        # A fully seated instrument cannot stand in for a pre-fit balance reading.
        if seated and low and bend<=TOL["preload_Nm"]+.00001 and not captured and not (touch-{"feed"}) and not any(
                k.startswith("knife_") and v>TOL["contact_N"] for k,v in loads.items()):
            balanced=True
            if starts[1] is None:
                starts[1]=t
        fitted = seated and balanced and aligned and captured and not (touch-{"feed"})
        if force<=TOL["reset_N"]+LOAD_N:
            retry=armed=return_started=False
            baseline=passed=high_start=end_start=None
        if retry:
            continue
        # Arm only at an unloaded (relative to proof), released zero. Freeze the dot
        # readings at the last such row before the upward crossing of 12 N.
        if baseline is None and fitted and low and near_zero and bend<=TOL["preload_Nm"]+.00001:
            armed=True
            if starts[2] is None:
                starts[2]=t
            previous=dots
        elif baseline is None and armed:
            if force>TOL["preload_N"][1]+LOAD_N:
                baseline=previous
                slip=max_line=max_bend=0.
            else:
                armed=False
        if baseline is None:
            continue
        slip=max(slip,max(abs(a-b) for a,b in zip(dots,baseline)))
        max_line=max(max_line,max(map(abs,lines)))
        max_bend=max(max_bend,bend)
        if (not fitted or bend>TOL["proof_Nm"]+.00001 or slip>TOL["slip_mm"]+DIAL_MM or
                not inside(force,(TOL["preload_N"][0],TOL["proof_N"][1]),LOAD_N) or
                (low and passed is None) or (return_started and not low)):
            last_failure=dict(t=t,force=force,bend=bend,slip=slip,lines=lines,captured=captured,
                              seated=seated,touch=sorted(touch))
            retry=True
            baseline=passed=high_start=end_start=None
            continue
        if inside(force,TOL["proof_N"],LOAD_N) and inside(r["pointer"],TOL["proof_mm"],DIAL_MM):
            if high_start is None:
                high_start=t
            if passed is None and t-high_start>=HOLD_S:
                passed=dict(t=t,force=force,pointer=r["pointer"])
        else:
            high_start=None
        still=all(math.hypot(*p["linvel"])<=1.01*TOL["still_m_s"] and math.hypot(*p["angvel"])<=1.01*TOL["still_rad_s"]
                  for p in row["parts"].values())
        if passed and low and near_zero and not touch and still:
            return_started=True
            if end_start is None:
                end_start=t
        else:
            end_start=None
    preds = {k:dict(ok=v is not None,t=v) for k,v in zip(("clamped","preload","clipped_zero"),starts)}
    preds.update(proof=dict(ok=passed is not None,hold=passed,peak_slip_mm=slip,peak_line_error_mm=max_line,
                            peak_bending_Nm=max_bend,last_failure=last_failure),
                 returned=dict(ok=end_start is not None and t-end_start>=HOLD_S,
                               still_since=end_start,force=r.get("force"),pointer=r.get("pointer")),
                 nothing_dropped=dict(ok=not floor,contacts=sorted(floor)),
                 physics_integrity=dict(ok=intact))
    for name, channel, _, _, unit in DAMAGE:
        preds[name] = {"ok": name not in first_damage, unit: peak[channel],
                       "first_damage_s": first_damage.get(name)}
    ok=all(v["ok"] for v in preds.values())
    stages=[dict(name=n,ok=v is not None,t=v) for n,v in zip(STAGES,starts+[t if ok else None])]
    return dict(success=ok,predicates=preds,stages=stages,tolerances=TOL,final_time_s=t)


if __name__=="__main__":
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=1))
    sys.exit(0 if result["success"] else 1)
