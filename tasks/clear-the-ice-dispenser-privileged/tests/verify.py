#!/usr/bin/env python3
"""Judge only world states and contacts in the service record."""
import json
import math
from pathlib import Path
import sys

STAGES = ["stripper unloaded", "crescent recovered", "pocket loaded and slide closed",
          "reserve dispensed", "done"]
TOL = dict(stripe_mm=.5, blue_deg=4., slide_end_mm=1., travel_mm=24.,
           outward_N=16., lip_N=9., closing_N=12., fork_N=1., stop_N=6.,
           median_s=.1, hold_s=1.,
           touch_N=.005, floor_N=.5, still_mps=.01, still_radps=.1)
ICE = ("jam", "reserve")
PARTS = (*ICE,"paddle","hub","slide","stripper")
# Allow for contact offsets and the precision of a reading of the marks.
GEOMETRY_M = .0005
STRIPE_MARGIN_MM = .05
SLIDE_MARGIN_MM = .2
ANGLE_MARGIN_DEG = .2
FRAME_S = 1 / 30


def pos(row,name):
    return row["parts"][name]["pos"]


def bearing(row):
    return row["paddle_deg"]


def blue(row,sp):
    error = math.remainder(bearing(row) - sp["blue_deg"], 360.)
    return abs(error) <= TOL["blue_deg"] + ANGLE_MARGIN_DEG


def unloaded(row):
    return abs(row["stripe_mm"]) <= TOL["stripe_mm"] + STRIPE_MARGIN_MM


def closed(row):
    # Within this band the spring is already in its shut seat.
    return abs(row["slide_mm"]) <= TOL["slide_end_mm"] + SLIDE_MARGIN_MM


def in_box(row,sp,name):
    # Centre inside the four walls, below the rim, on the vessel.
    dish = name=="jam"
    key = "dish" if dish else "cup"
    cx,cy = sp[key]
    w,h = (.063,.032) if dish else (.050,.073)
    floor = sp["worktop_z"]+(.005 if dish else .009)
    x,y,z = pos(row,name)
    return (abs(x-cx)<=w+GEOMETRY_M and abs(y-cy)<=w+GEOMETRY_M
            and floor-GEOMETRY_M<=z<=floor+h+GEOMETRY_M
            and row["contacts"].get(key+"|"+name,{}).get("N",0.)>TOL["touch_N"])


def pocket(row,sp):
    # The whole molded piece has to be below the slide. Include its end facets,
    # since a centre below the edge can also be a piece standing on end.
    x,y,z = pos(row,"reserve")
    a = math.radians(bearing(row))
    dx,dy = x-sp["axis"][0],y-sp["axis"][1]
    r = math.cos(a)*dx+math.sin(a)*dy
    t = math.cos(a)*dy-math.sin(a)*dx
    w,i,j,k = row["parts"]["reserve"]["quat_wxyz"]
    rx,ry,rz = 2*(i*k-j*w),2*(j*k+i*w),1-2*(i*i+j*j)
    # Cross sections of the waist and both wings in add_ice(), in mm.
    sections = ((11,-5.5,5.5,9,9), (11,-8,8,-3,-1), (11,-4.8,4.8,-5,-5),
                (11,-4.5,4.5,-9,-9), (10,-7,7,-6,8),
                (15.6,-9,4,-8,7), (18.6,-8,2,-5,5))
    top = max(rx*u+abs(ry)*v+rz*h for v,lo,hi,b,c in sections
              for u in (lo,hi) for h in (b,c))
    return (.031-GEOMETRY_M<=r<=.059+GEOMETRY_M and abs(t)<=.0237+GEOMETRY_M
            and z>=sp["deck"]-GEOMETRY_M and z+.001*top<=sp["deck"]+.023+GEOMETRY_M)


def clear(row):
    if row["vacuum"] or row["attached"]:
        return False
    for pair,f in row["contacts"].items():
        if ("robot:" in pair or "tool:" in pair) and f["N"]>TOL["touch_N"]:
            return False
    return True


def at_rest(part):
    return (math.hypot(*part["linvel"]) <= TOL["still_mps"] * 1.1 and
            math.hypot(*part["angvel"]) <= TOL["still_radps"] * 1.1)


def still(row):
    return all(at_rest(p) for p in row["parts"].values())


def in_chute(row, sp):
    rx, ry, rz = pos(row, "reserve")
    x, y = sp["axis"]
    depth = sp["deck"] - rz
    # Below the runway the clear chute flares toward the cup.
    fraction = min(1., max(0., (depth - .006) / .031))
    edge = sp["edge_mm"] * .001
    near = -.061 - fraction * .009
    far = edge + fraction * (.021 - edge)
    return (-GEOMETRY_M <= depth <= .037 + GEOMETRY_M
            and -.097-GEOMETRY_M <= rx-x <= -.025+GEOMETRY_M
            and near-GEOMETRY_M <= ry-y <= far+GEOMETRY_M
            and row["parts"]["reserve"]["linvel"][2] < 0)


def sequence(trace,sp):
    """Record first passages. Loading must begin with ice still on the shut slide."""
    at = {}
    def mark(k):
        at.setdefault(k,row["t"])
    x,y = sp["axis"]
    z = sp["deck"]
    prev = bearing(trace[0])
    turn = 0.
    kept = True
    for row in trace:
        a = bearing(row)
        step = (a-prev+180.)%360.-180.
        turn += step
        prev = a
        jx,jy,jz = pos(row,"jam")
        rx,ry,rz = pos(row,"reserve")
        if "indexed" not in at:
            kept &= (closed(row) and rz>=z+.026-GEOMETRY_M
                     and abs(rx-x-sp["feed_x"])<=.0208+GEOMETRY_M
                     and .034-GEOMETRY_M<=ry-y<=.056+GEOMETRY_M)
        if unloaded(row) and jz<=z+.020+GEOMETRY_M and jx>=x-GEOMETRY_M and kept:
            mark("relieved")
        if ("relieved" in at and unloaded(row) and .026-GEOMETRY_M<=jx-x<=.062+GEOMETRY_M
                and abs(jy-y)<=.042+GEOMETRY_M and jz>=z+.029-GEOMETRY_M):
            mark("well")
        if ("well" in at and "recovered" not in at and kept
                and in_box(row,sp,"jam") and at_rest(row["parts"]["jam"])):
            start = turn
            mark("recovered")
        if "recovered" in at and kept and blue(row,sp) and turn>start:
            mark("indexed")
        if "indexed" not in at:
            continue
        fully_open = abs(row["slide_mm"]-TOL["travel_mm"])<=TOL["slide_end_mm"]+SLIDE_MARGIN_MM
        if fully_open and blue(row,sp):
            mark("opened")
        if "opened" in at and fully_open and pocket(row,sp):
            mark("seated")
        if "seated" in at and closed(row) and pocket(row,sp) and blue(row,sp):
            if "loaded" not in at:
                origin = turn
            mark("loaded")
        if "loaded" not in at:
            continue
        # A reopened gate needs a fresh loaded pocket at blue before dispensing.
        if "outlet" not in at and not closed(row):
            at.pop("loaded")
            at.pop("swept",None)
            continue
        if step>0 and turn>origin and row["contacts"].get("paddle|reserve",{}).get("N",0)>TOL["touch_N"]:
            mark("swept")
        if "swept" in at and turn>origin and closed(row) and in_chute(row,sp):
            mark("outlet")
        if "outlet" in at and in_box(row,sp,"reserve"):
            mark("dispensed")
    return at


def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep/"scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep/"trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep/"audit.json").read_text()) if (ep/"audit.json").exists() else {}
    limits = dict(TOL, grip_N=sp["waist_limit_N"], web_N=sp["web_limit_N"])
    if len(trace)<3:
        return dict(success=False,predicates={"record":{"ok":False}},
                    stages=[dict(name=n,ok=False,t=None) for n in STAGES],tolerances=limits)
    at = sequence(trace,sp)
    end = trace[-1]
    tf = end["t"]
    preds = {}
    for name in ("relieved","well","recovered","indexed","opened","seated","loaded","swept","outlet","dispensed"):
        preds[name] = dict(ok=name in at,t=at.get(name))
    for load,key in (("outward_N","stripper_intact"),("lip_N","crescent_whole"),("closing_N","edge_intact"),
                     ("grip_N","waist_intact"),("web_N","handle_intact"),("fork_N","fork_intact"),
                     ("stop_N","tab_intact")):
        readings = [(sorted((a[load],b[load],c[load]))[1],b["t"],c["t"])
                    for a,b,c in zip(trace,trace[1:],trace[2:])]
        peak,t,_ = max(readings)
        # extra_state rounds loads to four decimals.
        first = next((end_t for value,_,end_t in readings if value>limits[load]+.00005),None)
        preds[key] = dict(ok=first is None,peak_median_N=peak,t=t,first_over_s=first)
    # A row right on the starting boundary may still describe motion from
    # before the hold. Allow one sample of uncertainty and measure the span.
    win = [r for r in trace if tf-r["t"]<=TOL["hold_s"]+.00002]
    checks = {"jam_in_dish":lambda r:in_box(r,sp,"jam"),"reserve_in_cup":lambda r:in_box(r,sp,"reserve"),
              "blue":lambda r:blue(r,sp),"stripe":unloaded,"slide_closed":closed,"released":clear,"still":still}
    if tf-win[0]["t"]>=TOL["hold_s"]-.00002 and not all(test(win[0]) for test in checks.values()):
        win = win[1:]
    for name,test in checks.items():
        bad = next((r["t"] for r in win if not test(r)),None)
        preds[name] = dict(ok=bad is None,first_violation=bad)
    settled = tf
    for row in reversed(win):
        if settled-row["t"]>FRAME_S+.00002 or not all(test(row) for test in checks.values()):
            break
        settled = row["t"]
    span = tf-settled
    preds["hold_1s_final"] = dict(ok=span>=TOL["hold_s"]-FRAME_S-.00002,span_s=round(span,4))
    floor = sorted({pair for r in trace for pair,f in r["contacts"].items()
                    if "floor" in pair.split("|") and any(n in pair.split("|") for n in ICE) and f["N"]>TOL["floor_N"]})
    preds["nothing_dropped"] = dict(ok=not floor,floor_pairs=floor)
    parts = audit.get("parts",{})
    joints = audit.get("joints_referencing_parts",[])
    ok = (set(parts)==set(PARTS) and not audit.get("pose_writes_to_parts_after_reset",0)
          and all(not p["kinematic"] and not p["gravity_disabled"] and p.get("rigid_body_enabled",True)
                  for p in parts.values())
          and all(j["declared"] and (j["kind"]!="suction" or not j["enabled"]) for j in joints))
    preds["physics_integrity"] = dict(ok=ok,parts=parts,joints=joints)
    success = all(p["ok"] for p in preds.values())
    stages = [dict(name=n,ok=k in at,t=at.get(k)) for n,k in
              zip(STAGES,("relieved","recovered","loaded","dispensed"))]
    stages.append(dict(name="done",ok=success,t=tf if success else None))
    return dict(success=success,predicates=preds,stages=stages,tolerances=limits,final_time_s=tf)


if __name__=="__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result,indent=1))
    sys.exit(0 if result["success"] else 1)
