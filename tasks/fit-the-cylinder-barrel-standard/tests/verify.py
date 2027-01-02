"""Replay the order of entry, the irreversible loads and the proof stroke."""
import json
import math
import sys
from pathlib import Path
from statistics import median

import numpy as np

TOL = dict(fin_N=7., grip_N=18., probe_N=6., trip_N=1.2, pin_N=15., edge_N=18., window_s=.1, register_deg=4., check_mm=.75,
           compressed_mm=.9, retained_mm=1.5, seat_mm=.5, axis_mm=1.5, stud_mm=2.9,
           entry_mm=3.35, edge_overlap_mm=.75, port_lo_mm=46.8, port_hi_mm=49.,
           stroke_mm=10., lower_mm=.5, hold_N=.25, release_N=.005, final_s=1.,
           speed_m_s=.01, spin_rad_s=.1, tilt_deg=8., drop_mm=2.)
# Keep nominal workshop limits in the report. Allow for the difference between
# the piston land and its witness line, and for rounded poses and force readings.
MM = .04
DEG = .15
NEWTON = .001
SPLIT_MM = .001
SECOND = .0001
ALLOWANCES = dict(fit_and_travel_mm=MM, angle_deg=DEG, load_N=NEWTON,
                  other_split_mm=SPLIT_MM, final_s=SECOND)
STAGES = ["both gaps registered", "both rings compressed", "both rings transferred and flange seated", "done"]
G = ("top", "bottom")
Z = .895


def matrix(q):
    w,x,y,z = q
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])


def rolling(values):
    return [median(values[max(0,i-2):i+1]) if i>=2 else 0. for i in range(len(values))]


def geometry(row,sp):
    b = row["parts"]["barrel"]
    d = (np.asarray(b["pos"])-[*sp["center_xy"],Z])*1000
    R = matrix(b["quat_wxyz"])
    corners = [float(d[2]+R[2]@[x,y,18]-18) for x in (-19,19) for y in (-69,69)]
    axis = float(np.linalg.norm(d[:2]))
    stud = max(min(float(np.linalg.norm(d[:2]+R[:2]@[0,u,18]-[0,v])) for u in (-59,59)) for v in (-59,59))
    on = (R[2,2] >= math.cos(math.radians(TOL["tilt_deg"]+DEG))
          and axis <= TOL["axis_mm"]+MM and stud <= TOL["stud_mm"]+MM)
    seat = on and max(map(abs,corners))<=TOL["seat_mm"]+MM
    stroke = 1000*(row["parts"]["piston"]["pos"][2]-Z)
    reg, depth, slide = {}, {}, {}
    for g in G:
        f = row["rings"][g]
        error = (f["gap_deg"]-sp["grooves"][g]["pin"]+180)%360-180
        reg[g] = abs(error)<=TOL["register_deg"]+DEG
        depth[g] = (row["parts"][g]["pos"][2]-b["pos"][2])*1000
        slide[g] = max(f["extension_mm"])
    return bool(on),bool(seat),corners,axis,stroke,reg,depth,slide


def verify(ep_dir):
    ep = Path(ep_dir)
    read = lambda f: json.loads((ep/f).read_text())
    sp,audit = read("scene_spec.json"),read("audit.json")
    trace = [json.loads(s) for s in (ep/"trace.jsonl").read_text().splitlines() if s.strip()]
    if len(trace)<31 or any(g not in trace[-1]["rings"] for g in G):
        return {"success":False,"predicates":{"complete_record":{"ok":False}},
                "stages":[dict(name=n,ok=False,t=None) for n in STAGES],"tolerances":TOL,
                "allowances":ALLOWANCES}
    limits = {}
    def damage(name, load, seq):
        peak = max(seq)
        first = next((trace[i]["t"] for i,f in enumerate(seq) if f > TOL[load]+NEWTON), None)
        limits[name] = dict(ok=first is None, peak=peak, t=trace[seq.index(peak)]["t"], first_over_s=first)

    for load in ("pin_N","edge_N"):
        for g in G:
            seq = rolling([r["rings"][g][load] for r in trace])
            damage(g+"_"+load, load, seq)
    # The comparator is independent of the moving grip. Only contact with
    # the steel lever proves the stroke. A direct overload also ruins it.
    trip = rolling([r["contacts"].get("piston|probe",{}).get("N",0.) for r in trace])
    probe = rolling([sum(v["N"] for k,v in r["contacts"].items() if "probe" in k.split("|"))
                     for r in trace])
    for load,seq in (("probe_N",probe), ("fin_N",rolling([r["fin_N"] for r in trace])),
                     ("grip_N",rolling([r["grip_N"] for r in trace]))):
        damage(load, load, seq)
    press = rolling([sum(r["hold_down_N"].values()) for r in trace])
    checks, times = {}, [None]*4
    active = upper = entered = False
    start = interruption = previous_depth = None
    proof_start = high = up = back = None
    lever = False
    final_t = trace[-1]["t"]
    hold_from = None
    dropped = False
    for i,r in enumerate(trace):
        t = r["t"]
        on,seat,corners,axis,stroke,reg,depth,slide = geometry(r,sp)
        for g in G:
            other = G[1-G.index(g)]
            exposed = not on or depth[g] <= -TOL["edge_overlap_mm"]+MM
            checked = r["rings"][g]["extension_mm"][0] <= TOL["check_mm"]+MM
            independent = r["rings"][other]["extension_mm"][0] > TOL["compressed_mm"]-SPLIT_MM
            if exposed and reg[g] and checked and independent:
                checks.setdefault(g,t)
        aligned = all(reg.values()) and len(checks)==2
        if aligned:
            times[0] = times[0] or t
        clear = depth["top"] <= -TOL["edge_overlap_mm"]+MM
        compressed = aligned and max(slide.values()) <= TOL["compressed_mm"]+MM
        if compressed and (not on or clear):
            times[1] = times[1] or t
        # Compression away from the stand earns stage two, but only a
        # compressed approach over both studs can begin a transfer.
        if compressed and on and clear and not active:
            active, start = True, t
        if active:
            reason = None
            extension_failure = {}
            if not on:
                reason = "barrel or stud alignment"
            elif not aligned:
                reason = "gap alignment"
            else:
                for g in G:
                    overlap = depth[g] >= -TOL["edge_overlap_mm"]-MM
                    limit = TOL["retained_mm" if overlap else "compressed_mm"]
                    if slide[g] > limit+MM:
                        reason = g+" ring extension"
                        extension_failure = dict(ring=g, overlapping=overlap, depth_mm=depth[g],
                                                 nominal_limit_mm=limit, allowed_mm=limit+MM)
                        break
            if reason:
                interruption = dict(t=t, reason=reason, axis_mm=axis, extensions_mm=slide,
                                    **extension_failure)
                active = upper = entered = False
            elif clear:
                upper = entered = False
            elif depth["top"] >= TOL["entry_mm"]-MM:
                # A fast descent may cross both landmarks in one interval.
                # Interpolate the lower ring depth as the upper clears the lead.
                if depth["bottom"] <= MM:
                    upper = True
                elif previous_depth and previous_depth["top"] < TOL["entry_mm"]-MM:
                    f = (TOL["entry_mm"]-MM-previous_depth["top"])/(depth["top"]-previous_depth["top"])
                    if previous_depth["bottom"] + f*(depth["bottom"]-previous_depth["bottom"]) <= MM:
                        upper = True
            if upper and depth["bottom"] >= TOL["entry_mm"]-MM:
                entered = True
        previous_depth = depth if active else None
        assembled = entered and seat and aligned
        if assembled:
            times[2] = times[2] or t
        if not assembled:
            proof_start = high = up = back = None
        elif back is None:
            if press[i]<TOL["hold_N"]-NEWTON:
                proof_start = high = up = None
            elif proof_start is None and abs(stroke)<=TOL["lower_mm"]+MM:
                proof_start,high = stroke,stroke
                lever = bool(r.get("lever_touch", False))
            elif proof_start is not None:
                high = max(high,stroke)
                lever |= bool(r.get("lever_touch", False))
                above = depth["bottom"] - TOL["edge_overlap_mm"] >= TOL["port_hi_mm"]-MM
                below = depth["top"] + TOL["edge_overlap_mm"] <= TOL["port_lo_mm"]+MM
                if lever and above and trip[i]>=TOL["trip_N"]-NEWTON and stroke-proof_start >= TOL["stroke_mm"]-MM:
                    up = up or t
                if below and up is not None and high-stroke>=TOL["stroke_mm"]-MM and abs(stroke)<=TOL["lower_mm"]+MM:
                    back = t
        parts = r["parts"]
        released = not any(("tool:" in k or "robot:" in k) and set(k.split("|")).intersection(parts)
                           and v["N"]>TOL["release_N"] for k,v in r["contacts"].items())
        dropped |= parts["barrel"]["pos"][2]<sp["worktop_z"]-(TOL["drop_mm"]+MM)/1000 or "barrel|floor" in r["contacts"]
        still = all(math.hypot(*p["linvel"])<=TOL["speed_m_s"] and math.hypot(*p["angvel"])<=TOL["spin_rad_s"]
                    for p in parts.values())
        if assembled and back is not None and abs(stroke)<=TOL["lower_mm"]+MM and released and still:
            if hold_from is None: hold_from = t
        else:
            hold_from = None
    parts = audit.get("parts",{})
    intact = (set(parts)==set(trace[-1]["parts"]) and bool(parts)
              and all(not p["kinematic"] and not p["gravity_disabled"] and p["rigid_body_enabled"] for p in parts.values())
              and all(j["declared"] and (j["kind"]!="suction" or not j["enabled"]) for j in audit["joints_referencing_parts"])
              and not audit.get("pose_writes_to_parts_after_reset",0))
    duration = final_t-hold_from if hold_from is not None else 0.
    preds = {
        "1_registered":dict(ok=times[0] is not None,checks=checks),
        "2_compressed":dict(ok=times[1] is not None,t=times[1]),
        "3_transfer":dict(ok=bool(entered),extensions_mm=slide,started_s=start,last_interruption=interruption),
        "3_seat":dict(ok=seat,corner_mm=corners,axis_mm=axis),
        "4_stroke":dict(ok=back is not None,up=up,back=back,high_mm=high,peak_trip_N=max(trip)),
        "4_lower":dict(ok=abs(stroke)<=TOL["lower_mm"]+MM,height_mm=stroke),
        "4_released_and_still":dict(ok=duration>=TOL["final_s"]-SECOND,duration_s=duration),
        **limits,"never_dropped":dict(ok=not dropped),"physics_integrity":dict(ok=bool(intact))}
    success = all(v["ok"] for v in preds.values())
    times[3] = final_t if success else None
    return {"success":success,"predicates":preds,"tolerances":TOL,"allowances":ALLOWANCES,"final_time_s":final_t,
            "stages":[dict(name=n,ok=t is not None,t=t) for n,t in zip(STAGES,times)]}


if __name__=="__main__":
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=1))
    sys.exit(0 if result["success"] else 1)
