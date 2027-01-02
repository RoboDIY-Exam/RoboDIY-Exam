"""Offline scoring from the robot service's live 30 Hz record."""
import json
import math
import sys
from pathlib import Path

TOL = {"start_deg": 1.5, "coverage_deg": 360., "rolling_deg": .2, "window_s": .1,
       "shoe_N": 36., "hub_N": 8., "keeper_deg": 4., "guide_mm": .90, "tension_N": 8., "clear_mm": 9.,
       "tilt_deg": 10., "tray_rest_mm": 2., "stop_deg": .5, "chuck_mm": 1.,
       "hold_s": 1., "lin_mps": .01, "ang_rps": .1, "touch_N": .005, "floor_N": .5}
STAGES = ["punctured at the mark", "rim fully cut", "lid lifted clear", "done"]
PARTS = {"lid", "tin", "head", "rocker", "shoe", "cutter", "wheel", "keeper", "guide", "pan"}
POSE_MM = .25
POSE_DEG = .05
RECORD_DT = 1/30


def placement(r, spec, supported=None):
    tray = spec["tray"]
    p = r["parts"]["lid"]["pos"]
    w, x, y, z = r["parts"]["lid"]["quat_wxyz"]
    lx, ly, lz = 2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)
    tilt = math.degrees(math.atan2(math.hypot(lx, ly), lz))
    t = math.radians(tray["yaw_deg"])
    dx, dy = p[0]-tray["center_xy"][0], p[1]-tray["center_xy"][1]
    u, v = dx*math.cos(t)+dy*math.sin(t), dy*math.cos(t)-dx*math.sin(t)
    # Project the bottom circle and the top of the raised bead onto each tray axis.
    gaps = []
    for centre, size, normal in ((u, tray["size"][0], lx*math.cos(t)+ly*math.sin(t)),
                                 (v, tray["size"][1], ly*math.cos(t)-lx*math.sin(t))):
        radius = .060 * math.sqrt(max(0., 1.-normal*normal))
        outer_edge = max(abs(centre), abs(centre+.0046*normal)) + radius
        gaps.append(size/2 - .004 - outer_edge)
    gap = min(gaps)
    pan = r["parts"]["pan"]
    w, x, y, z = pan["quat_wxyz"]
    nx, ny, nz = 2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)
    dz = 1000.*sum(n*(l-c) for n, l, c in zip((nx, ny, nz), p, pan["pos"])) / nz
    if supported is None:
        supported = pan_contact(r)
    ok = (supported and 1000*gap >= -POSE_MM and tilt <= TOL["tilt_deg"]+POSE_DEG
          and abs(dz) <= TOL["tray_rest_mm"]+POSE_MM)
    return {"ok": ok, "supported": supported, "edge_clearance_mm": round(gap*1000, 3), "tilt_deg": round(tilt, 3), "off_floor_mm": round(dz, 3)}


def pan_contact(r):
    return r["contacts"].get("lid|pan", {}).get("N", 0.) > TOL["touch_N"]


def parked(r):
    return abs(r["head_deg"]+10.) <= TOL["stop_deg"]+POSE_DEG


def clear(r):
    return not r.get("attached") and not r.get("vacuum") and not r.get("other_vacuum") and not any(
        ("tool:" in k or "robot:" in k) and v["N"] > TOL["touch_N"] and
        (PARTS | {"tray", "guard", "bench"}).intersection(k.split("|")) for k, v in r["contacts"].items())


def still(r):
    return all(math.hypot(*s["linvel"]) < TOL["lin_mps"] and math.hypot(*s["angvel"]) < TOL["ang_rps"]
               for s in r["parts"].values())


def loads(r):
    contacts = r["contacts"]
    # A pair's N already sums its contact vectors, including opposite pocket flanks.
    # Separate fingers / hands do not cancel one another.
    jaws = r.get("jaw_N", {})
    hub = sum(max(c["N"], jaws.get(k.split("|")[0], 0.)) for k, c in contacts.items()
              if "wheel" in k.split("|") and ("tool:" in k or "robot:" in k))
    return (contacts.get("shoe|tin", {}).get("N", 0.),
            contacts.get("cutter|tin", {}).get("N", 0.),
            r["bridge_N"], round(hub, 3), r["keeper_deg"], r.get("guide_mm", 0.))


def peaks(rows, *, report_hub=False):
    samples = [loads(r) for r in rows]
    values = [0.] * 6
    first_hub = None
    for i in range(2, len(rows)):
        travel = sum(abs(math.remainder(rows[j]["turn_deg"]-rows[j-1]["turn_deg"], 360.))
                     for j in range(max(1, i-2), i+1))
        for n, readings in enumerate(zip(*samples[i-2:i+1])):
            if n != 1 or travel >= TOL["rolling_deg"]:
                median = sorted(readings)[1]
                values[n] = max(values[n], median)
                if report_hub and n == 3 and first_hub is None and median > TOL["hub_N"]:
                    first_hub = {"t": rows[i]["t"], "median_N": median}
    return (values, first_hub) if report_hub else values


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    # Earlier records used a level bed and common material limits.
    tolerances = dict(TOL, rolling_N=spec.get("edge_yield_N", 17.5), pan_deg=spec.get("pan_yield_deg", 1.25))
    rows = [json.loads(line) for line in (ep / "trace.jsonl").open() if line.strip()]
    audit = json.loads((ep / "audit.json").read_text())
    if len(rows) < 30 or any("pan" not in r.get("parts", {}) for r in rows):
        return {"success": False, "predicates": {"trace": {"ok": False}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": tolerances}
    end = rows[-1]
    tf = end["t"]
    # Each row represents the interval ending at its timestamp.
    window = [r for r in rows if tf-r["t"] < TOL["hold_s"]-1.e-5]
    p = {}
    first_lift = None
    for r in rows:
        rise = 1000*(r["parts"]["lid"]["pos"][2]-r["parts"]["tin"]["pos"][2])
        if rise >= TOL["clear_mm"]-POSE_MM and r["free"] and parked(r):
            first_lift = r["t"]
            break
        if rise > TOL["clear_mm"]+POSE_MM:
            break  # A definite premature lift cannot be repaired by lowering the lid.
    stages = []
    tests = [lambda r: r["first_deg"] is not None and abs(math.remainder(r["first_deg"], 360.)) <= TOL["start_deg"]+POSE_DEG,
             lambda r: r["free"] and r["cut_deg"] >= TOL["coverage_deg"]-POSE_DEG,
             lambda r: r["t"] == first_lift]
    t = 0.
    for name, key, test in zip(STAGES, ("start", "full_cut", "lifted_clear"), tests):
        if t is not None:
            t = next((r["t"] for r in rows if r["t"] >= t and test(r)), None)
        p[key] = {"ok": t is not None, "t": t}
        stages.append({"name": name, **p[key]})
    p["start"]["offset_deg"] = end["first_deg"]
    p["full_cut"].update(cut_deg=end["cut_deg"], punctures=end["pierces"])
    damage = [("seam_intact", "shoe_N"), ("edge_uncurled", "rolling_N"), ("no_burr", "tension_N"),
              ("hub_intact", "hub_N"), ("keeper_elastic", "keeper_deg"), ("guide_elastic", "guide_mm")]
    maxima, first_hub = peaks(rows, report_hub=True)
    for (name, limit), peak in zip(damage, maxima):
        unit = limit.split("_")[-1]
        p[name] = {"ok": peak <= tolerances[limit], "peak_median_"+unit: peak}
    p["hub_intact"]["first_overload"] = first_hub
    if any("guide_mm" not in r for r in rows):
        p["guide_elastic"] = {"ok": False, "reason": "guide travel missing from record"}
    # Independent normal-to-normal angle, including the clocking of the inclined foot.
    rake = math.radians(spec.get("bed_angle_deg", 0.))
    clock = math.radians(spec.get("bed_axis_deg", 0.)+spec["tray"]["yaw_deg"])
    neutral = (math.sin(rake)*math.sin(clock), -math.sin(rake)*math.cos(clock), math.cos(rake))
    bends = []
    for r in rows:
        w, x, y, z = r["parts"]["pan"]["quat_wxyz"]
        n = (2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y))
        cross = (n[1]*neutral[2]-n[2]*neutral[1], n[2]*neutral[0]-n[0]*neutral[2], n[0]*neutral[1]-n[1]*neutral[0])
        bends.append(round(math.degrees(math.atan2(math.hypot(*cross), sum(a*b for a,b in zip(n, neutral)))), 4))
    peak = max(sorted(bends[i-2:i+1])[1] for i in range(2, len(bends)))
    p["pan_elastic"] = {"ok": peak <= round(tolerances["pan_deg"], 4), "peak_median_deg": peak}
    drift = max(math.dist(r["parts"]["tin"]["pos"], [*spec["axis"], .950])*1000 for r in rows)
    p["tin_in_chuck"] = {"ok": drift <= TOL["chuck_mm"]+POSE_MM, "max_drift_mm": round(drift, 4)}
    # A resting rigid contact can disappear from one report while the poses settle.
    previous = rows[-len(window)-1] if len(rows) > len(window) else None
    supported = []
    for r in window:
        supported.append(pan_contact(r) or (previous is not None and pan_contact(previous)))
        previous = r
    p["in_tray"] = placement(end, spec, supported[-1])
    p["head_parked"] = {"ok": parked(end), "pitch": end["head_deg"]}
    p["hands_clear"] = {"ok": clear(end)}
    p["still"] = {"ok": still(end)}
    span = tf-window[0]["t"] + RECORD_DT
    held = len(window) >= 30 and span >= TOL["hold_s"]-1.e-4 and all(clear(r) and still(r) and parked(r) and placement(r, spec, on_pan)["ok"]
                                              for r, on_pan in zip(window, supported))
    p["hold_1s_final"] = {"ok": held, "span_s": round(span, 4)}
    p["off_floor"] = {"ok": not any("floor" in pair.split("|") and PARTS.intersection(pair.split("|")) and v["N"] > TOL["floor_N"]
                                      for r in rows for pair, v in r["contacts"].items())}
    parts = audit["parts"]
    joints = audit["joints_referencing_parts"]
    valid = PARTS == set(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v["rigid_body_enabled"] for v in parts.values())
    valid &= all(j["declared"] and (j["kind"] != "suction" or not j["enabled"]) for j in joints)
    required = {"Brake", "Spindle", "TimingBelt", "Pivot", "Equalizer", "cutterSlide", "shoeSlide", "Bridge", "LeafSpring", "GuideFlexure", "PanFlexure"}
    mechanism = {j["path"].split("/")[-1]:j["enabled"] for j in joints if j["kind"] == "task_mechanism"}
    valid &= required == set(mechanism) and all(mechanism[k] for k in required-{"Bridge"})
    valid &= mechanism.get("Bridge") == (not end["free"])
    valid &= not audit.get("pose_writes_to_parts_after_reset")
    p["physics_integrity"] = {"ok": valid, "joints": joints}
    success = all(v["ok"] for v in p.values())
    stages.append({"name": "done", "ok": success, "t": tf if success else None})
    return {"success": success, "predicates": p, "stages": stages, "tolerances": tolerances, "final_time_s": tf}


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=1))
    sys.exit(0 if result["success"] else 1)
