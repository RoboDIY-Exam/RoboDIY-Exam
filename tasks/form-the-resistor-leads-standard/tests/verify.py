"""Judge the measured workpieces, including the fit after the gauge is removed."""
import json
import math
import sys
from pathlib import Path

import numpy as np

STAGES = ["first blank in the nest", "first pair formed", "both pairs gauged", "done"]
TOL = dict(seal_Nm=.018, land_N=12., window_s=.1, root_mm=2., level_deg=3.,
           slot_depth_mm=4., gauge_N=2., free_mm=.7, projection_mm=3., seat_mm=.6,
           hold_s=1., speed_mps=.01, turn_rps=.1, contact_N=.005,
           straight_deg=3., nest_mm=2., formed_deg=60., slot_y_mm=3.9,
           repeat_deg=.1, hole_mm=.7, pad_x_mm=1.5, pad_y_mm=4.5)
# TOL gives nominal work tolerances. Allow for the recorded poses, small
# residual oscillations and the time between successive measurements.
POSITION_MM = .05
ANGLE_DEG = .1
SET_DEG = .02
SIDES = {"W":-1,"E":1}


def frame(part):
    w,x,y,z = part["quat_wxyz"]
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def tips(row,r):
    out = []
    for side,sg in SIDES.items():
        link = row["parts"][r+side+"3"]
        out.append(np.array(link["pos"])*1000+sg*14*frame(link)[:,0])
    return np.array(out)


def contact(row,r,kind):
    for pair,v in row["contacts"].items():
        # Opposing finger contacts can cancel in the net force on a
        # held part. The release test excludes even this balanced grasp.
        if v["F" if kind=="robot" else "N"] <= TOL["contact_N"]:
            continue
        for a,b in (pair.split("|"),pair.split("|")[::-1]):
            if a.startswith(r) and (kind=="robot" and b.startswith(("tool:","robot:"))
                                     or kind=="wire" and len(a)>2 or b==kind):
                return True
    return False


def level(row,r):
    return frame(row["parts"][r])[2,2] >= math.cos(math.radians(TOL["level_deg"]+ANGLE_DEG))


def offsets(f):
    a = f["pitch"]*500
    return np.array([[-a,0],[a,0]])


def free_fit(row,r,f):
    c = row["parts"][r]
    local = (tips(row,r)-1000*np.array(c["pos"]))@frame(c)
    return bool(np.max(abs(local[:,:2]-offsets(f))) <= TOL["free_mm"]+POSITION_MM
                and not contact(row,r,"wire"))


def gauge(row,r,f):
    xyz = tips(row,r)-1000*np.array(f["gauge"])
    errors = np.abs(xyz[:,:2]-offsets(f))
    return (max(xyz[:,2]) <= -1.-TOL["slot_depth_mm"]+POSITION_MM and max(errors[:,0]) <= TOL["free_mm"]+POSITION_MM
            and max(errors[:,1]) <= TOL["slot_y_mm"]+POSITION_MM and level(row,r))


def seated(row,r,f):
    part = row["parts"][r]
    R = frame(part)
    o = np.array(f["board"])*1000
    p = np.array(part["pos"])*1000-o
    h = f["length"]*500-1.5
    pads = p + np.array([[-h,0,-5],[h,0,-5]])@R.T
    err = max(abs(pads[:,2]-3.))
    proj = min(o[2]-.6-tips(row,r)[:,2])
    lateral = max(np.abs((tips(row,r)[:,:2]-o[:2])-offsets(f)).flat)
    ok = (err<=TOL["seat_mm"]+POSITION_MM and proj>=TOL["projection_mm"]-POSITION_MM
          and lateral<=TOL["hole_mm"]+POSITION_MM and
          all(abs(abs(x)-h)<=TOL["pad_x_mm"]+POSITION_MM and abs(y)<=TOL["pad_y_mm"]+POSITION_MM for x,y,z in pads))
    return dict(ok=bool(ok),stand_error_mm=round(float(err),4),
                projection_mm=round(float(proj),4),tip_error_mm=round(float(lateral),4))


def same_set(a,b,r):
    return all(abs(math.remainder(a[k]-b[k],360))<=TOL["repeat_deg"]+SET_DEG for k in a if k.startswith(r))


def points_down(row,r,side,sign):
    # Measure the end direction, which can wrap around if several links turn.
    angle = sign*sum(row["angles"][r+side+str(i)] for i in range(4))
    return math.sin(math.radians(angle)) >= math.sin(math.radians(TOL["formed_deg"]-ANGLE_DEG))


def peak(values):
    # Three adjacent 30 Hz samples cover 0.1 s.
    return max((sorted(w)[1] for w in zip(values,values[1:],values[2:])),default=0.)


def settled(row,r):
    part = row["parts"][r]
    return (np.linalg.norm(part["linvel"]) <= 1.05*TOL["speed_mps"]
            and np.linalg.norm(part["angvel"]) <= 1.05*TOL["turn_rps"])


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep/"scene_spec.json").read_text())
    rows = [json.loads(l) for l in (ep/"trace.jsonl").open() if l.strip()]
    audit = json.loads((ep/"audit.json").read_text()) if (ep/"audit.json").exists() else {}
    if len(rows)<31:
        return {"success":False,"stages":[dict(name=n,ok=False,t=None) for n in STAGES],
                "predicates":{"trace":{"ok":False}},"tolerances":TOL}
    preds, times = {}, []
    last, tf = rows[-1], rows[-1]["t"]
    # Include the nearest tick at the start, allowing for timestamp rounding.
    win = [row for row in rows if row["t"]>=tf-TOL["hold_s"]-.001]
    after = 0.
    for r in ("R1","R2"):
        f = spec["sites"][r]
        nest = form = test = free = None
        depth = load = None
        start = np.array(f["nest"])*1000
        backed = set()
        entry = stroke = measured = None
        gauge_center = 1000*np.array(f["gauge"])
        for i,row in enumerate(rows):
            t = row["t"]
            if after is None or t<after:
                continue
            b = row["parts"][r]
            p = np.array(b["pos"])*1000
            if nest is None:
                if contact(row,r,"nest"+r) and all(abs(row["angles"][r+s+"1"])<=TOL["straight_deg"]+ANGLE_DEG for s in SIDES):
                    nest = t
                continue
            if np.linalg.norm(p-start)<=TOL["nest_mm"]+.15:
                # A reaction on the inboard piece during plastic bending.
                for side in SIDES:
                    k = r+side
                    changing = row["set_deg"][k+"1"] != rows[i-1]["set_deg"][k+"1"]
                    if changing and any(k+"0" in pair.split("|") and v["N"]>TOL["contact_N"]
                                        for pair,v in row["contacts"].items()):
                        backed.add(side)
                if (form is None and not contact(row,r,"wire") and
                    all(points_down(row,r,s,sg) for s,sg in SIDES.items())):
                    form = t
            if form is None:
                continue
            # Track the tip crossings of the gauge face, independently of body position.
            z = tips(row,r)[:,2]-gauge_center[2]
            force = sum(max(0,row["loads"].get("g"+r+s,0.)) for s in SIDES)
            if min(z)>=-POSITION_MM and not force:
                if stroke and free_fit(row,r,f) and same_set(stroke[3],row["set_deg"],r):
                    if free is None:
                        free = t
                    test,depth,load,measured = stroke
                    if same_set(measured,last["set_deg"],r):
                        break
                entry, recent = 0., []
                continue
            if entry is None:
                continue  # no approach from above
            if not recent:
                # Start a fresh offer. Keep any completed fit for an unchanged part.
                stroke = None
                recent = [0.,0.]
            recent = recent[-2:]+[force]
            entry = max(entry, sorted(recent)[1])
            if entry<=TOL["gauge_N"]+.01 and gauge(row,r,f):
                # Report the deepest simultaneous fit below the chamfers.
                reached = float(-max(z)-1.)
                if stroke is None or reached>stroke[1]:
                    stroke = (t,reached,entry,row["set_deg"])
                    if free is None:
                        test,depth,load = stroke[:3]
        preds[r+"_nest"] = dict(ok=nest is not None,t=nest)
        preds[r+"_backed"] = dict(ok=backed==set(SIDES),supported=sorted(backed))
        preds[r+"_formed_unloaded"] = dict(ok=form is not None,t=form)
        preds[r+"_gauged"] = dict(ok=test is not None,t=test,depth_mm=depth,force_N=load)
        preds[r+"_free_again"] = dict(ok=free is not None,t=free)
        preds[r+"_same_set"] = dict(ok=measured is not None and same_set(measured,last["set_deg"],r))
        times.extend([nest,form] if r=="R1" else [free])
        after = free
        for s in SIDES:
            k = r+s
            m = peak([x["loads"].get(k,0.) for x in rows])
            n = peak([max(0,x["loads"].get("b"+k,0.)) for x in rows])
            root = min(np.linalg.norm(np.subtract(x["parts"][k+"1"]["pos"],x["parts"][k+"0"]["pos"]))*1000 for x in win)
            preds[k+"_seal"] = dict(ok=m<=TOL["seal_Nm"],peak_Nm=m)
            preds[k+"_land"] = dict(ok=n<=TOL["land_N"],peak_N=n)
            preds[k+"_straight"] = dict(ok=bool(root>=TOL["root_mm"]-POSITION_MM),length_mm=round(float(root),3))
        preds[r+"_seat"] = seated(last,r,f)
        preds[r+"_hold"] = dict(ok=bool(tf-win[0]["t"]>=TOL["hold_s"]-.001 and all(
            not contact(x,r,"robot") and seated(x,r,f)["ok"] and
            settled(x,r) for x in win)))
    preds["on_bench"] = dict(ok=not any("floor" in k and v["N"]>TOL["contact_N"] for x in rows for k,v in x["contacts"].items() if "R1" in k or "R2" in k))
    parts = audit.get("parts",{})
    joints = audit.get("joints_referencing_parts",[])
    preds["physics_integrity"] = dict(ok=set(parts)==set(last["parts"]) and all(
        not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled",True)
        for v in parts.values()) and all(j.get("declared") and (j.get("kind")!="suction" or not j["enabled"]) for j in joints))
    success = all(v["ok"] for v in preds.values())
    times.append(tf if success else None)
    return {"success":success,"predicates":preds,"stages":[dict(name=n,ok=t is not None,t=t)
            for n,t in zip(STAGES,times)],"tolerances":TOL,"final_time_s":tf}


if __name__=="__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result,indent=1))
    sys.exit(0 if result["success"] else 1)
