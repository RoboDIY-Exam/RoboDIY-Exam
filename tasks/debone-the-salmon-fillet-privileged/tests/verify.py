"""Grade the recorded contacts, extraction history and final resting geometry."""
import itertools
import json
import math
from pathlib import Path
import sys

import numpy as np

STAGES = ["silver band exposed", "three whole bones in the bowl", "done"]
TOL = dict(silver_mm=2., snap_N=3.6, tear_mm=2.4, bruise_N=13., flank_N=12., median_s=.1,
           hold_s=1., still_mm=1., rest_mm=2., bowl_floor_mm=.5, contact_N=.005, floor_N=.5)
# Small allowances for sensor rounding and settling at a boundary.
READING_MARGIN = .05  # N or mm, matches the live injury flags
POSE_MARGIN = .0001  # metres
ANGLES = np.arange(32)*math.pi/16
WALL_NORMALS = np.array([np.cos(ANGLES),np.sin(ANGLES)])
PARTS = ["fillet"] + [f"{p}{i}" for p in ("ring","bone") for i in range(3)]
SKIN = np.array(list(itertools.product([-.038,.038],[-.063,.063],[0.])))


def rotation(q):
    w,x,y,z = q
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])


def world(body, pts):
    return pts @ rotation(body["quat_wxyz"]).T + body["pos"]


def outline(a):
    """All extreme points of the grip and shaft collision shapes."""
    verts = list(itertools.product([-.0018,.0018],[-.0016,.0016],[0.,a["tip"]]))
    for d in [0.,.002,a["stroke"]]:
        radius = .00135-.025*d
        offset = min(d,.002)*np.array(a["axis"])+max(0.,d-.002)*np.array(a["root_axis"])
        for k in range(12):
            angle = math.pi*k/6
            verts.append(np.array([radius*math.cos(angle),radius*math.sin(angle),0.])-offset)
    return np.array(verts)


def sustained_contacts(rows, target, limit):
    """A pair must exceed the limit in a full rolling window. Missing means zero."""
    history = []
    found = set()
    for row in rows:
        high = set()
        for key,c in row["contacts"].items():
            a,b = key.split("|")
            if c["N"]>limit and ((a in PARTS and b.startswith(target)) or
                                (b in PARTS and a.startswith(target))):
                high.add(key)
        history.append(high)
        if len(history)==3:
            a,b,c = history
            found.update((a & b) | (a & c) | (b & c))
            history.pop(0)
    return found


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep/"scene_spec.json").read_text())
    audit = json.loads((ep/"audit.json").read_text())
    shapes = {f"bone{i}":outline(a) for i,a in enumerate(spec["sites"])}
    shapes["fillet"] = SKIN
    for i in range(3):
        shapes[f"ring{i}"] = np.array(list(itertools.product([-.023,.023],[-.0155,.0155],[.0055])))
    def in_bowl(row):
        if row["phase_pin"] != [2,2,2]: return False
        for i in range(3):
            k = f"bone{i}"
            points = world(row["parts"][k],shapes[k])
            # Each facet is tangent to the nominal radius. A pin can rest
            # against two facets slightly farther out than the inscribed circle.
            if (np.max((points[:,:2]-spec["bowl"]) @ WALL_NORMALS) > .058+POSE_MARGIN or
                    points[:,2].max() > .842+POSE_MARGIN or
                    points[:,2].min() < .804-.001*TOL["bowl_floor_mm"]-POSE_MARGIN):
                return False
        return True

    def plated(row, margin=POSE_MARGIN):
        fish = row["parts"]["fillet"]
        skin = world(fish,SKIN)
        return bool(rotation(fish["quat_wxyz"])[2,2]>0 and
                    np.all(abs(skin[:,:2]-spec["platter"]) <= np.array([.060,.084])+margin) and
                    np.max(abs(skin[:,2]-.824)) <= .001*TOL["rest_mm"]+margin)

    with (ep/"trace.jsonl").open() as f:
        rows = [json.loads(line) for line in f if line.strip()]
    if len(rows)<3 or "phase_pin" not in rows[-1]:
        return dict(success=False, predicates={"record":{"ok":False}}, tolerances=TOL,
                    stages=[dict(name=n,ok=False,t=None) for n in STAGES])

    floor = sustained_contacts(rows,"floor",TOL["floor_N"])
    end = rows[-1]["t"]
    data = np.array([r["roots"] for r in rows])[:,:,:5]
    med = np.median(np.stack((data[:-2],data[1:-1],data[2:])),axis=0)
    peaks = med.max(axis=(0,1))
    flank = np.array([r["flank_N"] for r in rows])
    flank_peak = float(np.median(np.lib.stride_tricks.sliding_window_view(flank,3),axis=1).max())
    first = next((rows[i+2]["t"] for i,x in enumerate(med) if x[:,0].max()>=TOL["silver_mm"]-READING_MARGIN),None)
    in_at = next((r["t"] for r in rows if first is not None and r["t"]>=first and
                  not r["damage"] and in_bowl(r)),None)
    # Count only unambiguous plating before the bowl stage. At a boundary
    # give the benefit of the pose uncertainty to the operator either way.
    plate_at = next((r["t"] for r in rows if
                     plated(r, POSE_MARGIN if in_at is not None and r["t"]>=in_at else -POSE_MARGIN)),None)
    win = [r for r in rows if r["t"]>=end-TOL["hold_s"]-1e-5]
    span = win[-1]["t"]-win[0]["t"]
    touch = sustained_contacts(win,("tool:","robot:"),TOL["contact_N"])
    moved = max(float(np.max(np.linalg.norm(world(r["parts"][k],v)-world(win[0]["parts"][k],v),axis=1)))
                for k,v in shapes.items() for r in win)*1000
    parts = audit["parts"]
    joints = audit["joints_referencing_parts"]
    damage = {name for name,i in rows[-1]["damage"]}
    pred = {
        "silver_band":dict(ok=first is not None,t=first),
        "intact":dict(ok=bool(peaks[2]<=round(TOL["snap_N"]+READING_MARGIN, 4) and "snap" not in damage),transverse_N=float(peaks[2])),
        "no_tears":dict(ok=bool(peaks[1]<=round(TOL["tear_mm"]+READING_MARGIN, 4) and "tear" not in damage),lift_mm=float(peaks[1])),
        "no_bruises":dict(ok=bool(max(peaks[3:])<=round(TOL["bruise_N"]+READING_MARGIN, 4) and "bruise" not in damage),down_N=float(max(peaks[3:]))),
        "no_flank_bruise":dict(ok=flank_peak<=round(TOL["flank_N"]+READING_MARGIN,4) and "flank bruise" not in damage,flank_N=flank_peak),
        "empty_sites":dict(ok=all(r["phase_pin"]==[2,2,2] for r in win),states=rows[-1]["phase_pin"]),
        "bones_in_bowl":dict(ok=all(in_bowl(r) for r in win),first_intact_s=in_at),
        "skin_down_inside":dict(ok=all(plated(r) for r in win),first_s=plate_at),
        "bowl_before_plating":dict(ok=in_at is not None and plate_at is not None and in_at<=plate_at),
        "both_clear":dict(ok=not touch and not any(r.get("attached") or r.get("other_attached") or r["other_arm"].get("attached") for r in win),contacts=sorted(touch)),
        "still":dict(ok=span>=TOL["hold_s"]-1e-5 and moved<=TOL["still_mm"]+1000*POSE_MARGIN,span_s=round(span,4),motion_mm=round(moved,4)),
        "off_floor":dict(ok=not floor,contacts=sorted(floor)),
        "physics_integrity":dict(ok=all(k in parts and not parts[k]["kinematic"] and not parts[k]["gravity_disabled"]
                                       and parts[k].get("rigid_body_enabled",True) for k in PARTS)
                                  and all(j.get("declared") and (j.get("kind")!="suction" or not j.get("enabled")) for j in joints))}
    ok = all(p["ok"] for p in pred.values())
    return dict(success=ok,predicates=pred,tolerances=TOL,final_time_s=end,
                stages=[dict(name=n,ok=t is not None,t=t) for n,t in zip(STAGES,[first,in_at,end if ok else None])])


if __name__=="__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
