"""Scene module of the RoboDIY Exam task flange-onto-the-studs.

Put the cast-aluminium cover flange on the pump housing over its four studs, flat on the housing's face.

A maintenance bay in a warehouse (the bay and the fitter's bench of the gear task). On the bench stands a pump housing
(static: a drum 200 mm across, its face 60 mm above the bench) with four studs (10 mm across, 30 mm proud, their tips
chamfered) on a circle 140 mm across, turned some way. Beside it, flat on a rubber mat, lies the blind cover flange: a
cast-aluminium disc 170 mm across and 16 mm thick with four holes (13 mm, slotted in its colliders) on the same 140 mm
circle. It is wider than the stock fingers open and lies flat: there is nothing to pinch. How heavy it is (0.55-0.70
kg) is not reported.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the
flange can touch is a real PhysX collider (the bench, the mat, the housing, its studs: static; the flange: a middle
disc and 28 convex pieces round it and its four holes, a rigid body); the bay is visual only. No declared joints.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "flange-onto-the-studs"
TITLE = "Flange onto the studs"
GOAL = "Put the cast-aluminium cover flange on the pump housing over its four studs, flat on the housing's face."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 104000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the flange's mass is not reported"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how heavy the flange is."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.25, -0.85, 1.40), (0.45, -0.04, 0.86), 30.0)
PIP_OFF = (0.10, -0.14, 0.10)
PIP_FOCAL = 45.0
PARTS = {"flange": ROOT + "/Flange"}
SEALABLE = {"flange": True}
DECLARED_JOINTS = []                          # no declared mechanism
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

HOUSING_R, HOUSING_H = 0.100, 0.060           # the pump housing: radius, its face above the bench
STUD_R, STUD_L, STUD_TIP = 0.005, 0.030, 0.002
PCD_R = 0.070                                 # the studs' and the holes' circle (radius)
FL_RO, FL_RI, FL_T = 0.085, 0.0, 0.016        # the flange: outer radius, (no middle hole), thick
HOLE_R = 0.0065                               # its holes
FL_MU = 0.40
MASS = (0.55, 0.70)                           # hidden
MAT = (0.22, 0.22, 0.006)                     # the rubber mat
ON_TOL = {"up_mm": 1.0, "tilt_deg": 1.0, "hole_mm": 2.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    hx, hy = 0.52 + j(0.010), 0.10 + j(0.010); syaw = float(rng.uniform(0.0, 90.0))   # the housing, its studs' turn
    mx, my = 0.40 + j(0.010), -0.20 + j(0.010)                                         # the mat
    fyaw = float(rng.uniform(0.0, 90.0)); fjx, fjy = j(0.008), j(0.008)               # the flange on the mat
    mass = float(rng.uniform(*MASS))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    face = BT + HOUSING_H
    studs = [r5([hx + _rot(syaw + 90.0 * k, PCD_R, 0.0)[0], hy + _rot(syaw + 90.0 * k, PCD_R, 0.0)[1]]) for k in range(4)]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(face + STUD_L + 0.06, 5),
        "housing": {"center_xy": r5([hx, hy]), "r": HOUSING_R, "face_z": round(face, 5), "studs_xy": studs,
                    "stud_top_z": round(face + STUD_L, 5), "studs_yaw_deg": round(syaw, 3)},
        "mat": {"center_xy": r5([mx, my]), "top_z": round(BT + MAT[2], 5)},
        "flange": {"pos": r5([mx + fjx, my + fjy, BT + MAT[2] + FL_T / 2]), "yaw_deg": round(fyaw, 3), "mass_kg": round(mass, 4)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["flange.mass_kg (how heavy the flange is)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    info["task"] = add_task(A, spec)
    return info
# ------------------------------------------------------------------------------------------------------------ the bay
def add_backdrop(A, spec):
    """Visual-only maintenance bay in a warehouse: concrete floor with yellow aisle markings, a painted block wall, steel
    shelving with totes and drums, a rack of spare gearboxes, high-bay lamp panels. No task collision."""
    P = "/World/Bay"; info = {"props": []}
    conc = S.TEX + "/concrete_floor_worn_001/concrete_floor_worn_001"
    floor = S.textured(A, "BayConcrete", conc + "_Diffuse_2k.jpg", conc + "_Rough_2k.jpg", conc + "_nor_gl_2k.jpg", uv=(6, 6), tint=(.92, .92, .9))
    A.box(P + "/Floor", (0.3, 0.0, -0.006), (8.0, 8.0, 0.012), floor, .001, 1.0)
    yellow = A.mat("AisleYellow", (.85, .62, .05), .6)
    for y in (-1.25, 1.45):
        A.box(P + f"/Aisle{y:+.2f}".replace(".", "p").replace("+", "P").replace("-", "M"), (0.6, y, 0.0005), (5.0, 0.08, 0.001), yellow, .0003)
    wall = S.textured(A, "BayWall", S.GENERATED + "/wall_paint.png", rough=0.85, tint=(.92, .95, .98))
    A.box(P + "/BackWall", (-1.86, 0.0, 2.0), (0.12, 8.0, 4.0), wall, .002, 3.0)
    A.box(P + "/SideWall", (0.3, 3.2, 2.0), (8.0, 0.12, 4.0), wall, .002, 3.0)
    A.box(P + "/WallBand", (-1.795, 0.0, 1.10), (0.012, 8.0, 0.10), A.mat("WallBand", (.10, .32, .55), .5), .001)
    for name, asset, xy, yaw in [("ShelvingA", "industrialsteelshelving_a08", (-1.45, -1.30), 90.0),
                                 ("ShelvingB", "industrialsteelshelving_a08", (-1.45, 0.35), 90.0),
                                 ("ShelvingC", "industrialsteelshelving_a08", (-0.20, 2.75), 0.0),
                                 ("ToteA", "tote_b02", (1.20, -1.70), 10.0), ("ToteB", "tote_b02", (1.20, -1.70 + 0.45), -5.0),
                                 ("DrumA", "steeldrum_a03", (1.55, 1.25), 0.0), ("DrumB", "steeldrum_a03", (1.95, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    # rack of spare gearbox housings (visual)
    rack = A.mat("RackOrange", (.80, .36, .06), .45, .3); grey = A.mat("RackDeck", (.50, .52, .53), .5, .4)
    cast = A.mat("CastIronGreen", (.20, .28, .25), .55, .3)
    rx, ry = 1.30, 0.95
    for sy in (-1, 1):
        A.box(P + f"/Rack/Post{'N' if sy < 0 else 'P'}", (rx, ry + sy * 0.54, 0.75), (0.06, 0.06, 1.50), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Deck{k}", (rx, ry, 0.30 + 0.50 * k), (0.50, 1.10, 0.03), grey, .002)
        for m in range(2):
            A.box(P + f"/Rack/Gearbox{k}_{m}", (rx - 0.02, ry - 0.25 + 0.50 * m, 0.30 + 0.50 * k + 0.075), (0.26, 0.30, 0.12), cast, .008)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Steel fitter's bench (x -0.34..0.80, y -0.50..0.72; the tool station stands beyond its -y end): a 40 mm steel-
    plated top on welded square legs, a lower shelf, a bench vice at its far corner (visual), the robot on a riser plate."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.36, .38, .40), .38, .85)
    frame = A.mat("BenchFrameGrey", (.20, .30, .38), .5, .4)
    dark = A.mat("BenchDark", (.06, .06, .07), .6)
    x0, x1, y0, y1 = -0.34, 0.80, -0.50, 0.72
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), top, .003, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("bench_steel", .5, .45))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .04, x1 - .04]:
        for y in [y0 + .04, y1 - .04]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.04) / 2), (0.05, 0.05, BT - 0.04), frame, .003)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), frame, .002)
    A.box(P + "/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    # bench vice at the far +y corner (visual only)
    V = P + "/Vice"; vx, vy = 0.62, 0.58
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- the task parts
def _hull(A, path, pts, look=None, pm=None, offset=0.0004):
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _sector(r0, r1, a0, a1, z0, z1, n=3):
    """An annular sector r0..r1 between angles a0 and a1 (deg), z0..z1 (points for a convex hull)."""
    pts = []
    for a in np.linspace(math.radians(a0), math.radians(a1), n):
        for r in (r0 / math.cos(math.radians((a1 - a0) / 2 / (n - 1))), r1):
            for z in (z0, z1):
                pts.append([r * math.cos(a), r * math.sin(a), z])
    return pts


def flange_pieces():
    """The flange's convex pieces in its own frame (its middle): a middle disc 112 mm across (one piece: the suction cup's
    seat), and round it 24 sectors of 15 deg out to the rim; the four centred on the holes (at 0, 90, 180, 270 deg)
    split into an inner and an outer piece round a radial slot 13 mm wide."""
    h = FL_T / 2; r0 = 0.056; out = []
    disc = [[r0 * math.cos(a), r0 * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, 48, endpoint=False) for z in (-h, h)]
    out.append(("Disc", disc))
    for k in range(24):
        a0, a1 = 15.0 * k - 7.5, 15.0 * k + 7.5
        if k % 6 == 0:
            out.append((f"S{k:02d}i", _sector(r0 - 0.0005, PCD_R - HOLE_R, a0, a1, -h, h)))
            out.append((f"S{k:02d}o", _sector(PCD_R + HOLE_R, FL_RO, a0, a1, -h, h)))
        else:
            out.append((f"S{k:02d}", _sector(r0 - 0.0005, FL_RO, a0, a1, -h, h)))
    return out


def add_task(A, spec):
    """The pump housing and its studs, the rubber mat (static), the flange (a rigid body)."""
    hs = spec["housing"]; hx, hy = hs["center_xy"]; face = hs["face_z"]
    P = ROOT + "/Housing"; pm = A.pmat("housing_iron", .45, .4)
    paint = A.mat("PumpBlue", (.10, .26, .50), .45, .3); iron = A.mat("FaceIron", (.46, .47, .49), .35, .9)
    steel = A.mat("StudSteel", (.72, .73, .75), .25, .95); dark = A.mat("BoreDark", (.06, .06, .07), .7)
    body = [[hx + HOUSING_R * math.cos(a), hy + HOUSING_R * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, 40, endpoint=False) for z in (BT, face)]
    _hull(A, P + "/BodyCol", body, pm=pm)
    A.prism(P + "/Body", (hx, hy, BT + (HOUSING_H - 0.004) / 2), HOUSING_R, HOUSING_H - 0.004, paint, 64)
    A.prism(P + "/Face", (hx, hy, face - 0.002), HOUSING_R - 0.002, 0.004, iron, 64)
    A.prism(P + "/Bore", (hx, hy, face + 0.0002), 0.040, 0.0004, dark, 48)
    A.prism(P + "/Outlet", (hx + HOUSING_R + 0.03, hy, BT + 0.03), 0.022, 0.06, paint, 24, axis="X")
    for k, (sx, sy) in enumerate(hs["studs_xy"]):
        shank = [[sx + STUD_R * math.cos(a), sy + STUD_R * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, 16, endpoint=False) for z in (face, face + STUD_L - STUD_TIP)]
        tip = [[sx + r * math.cos(a), sy + r * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, 16, endpoint=False) for r, z in ((STUD_R, face + STUD_L - STUD_TIP), (STUD_R - STUD_TIP, face + STUD_L))]
        _hull(A, P + f"/Stud{k}Col", shank, pm=pm); _hull(A, P + f"/Stud{k}TipCol", tip, pm=pm)
        _hull(A, P + f"/Stud{k}", shank, steel); _hull(A, P + f"/Stud{k}Tip", tip, steel)
    m = spec["mat"]; mx, my = m["center_xy"]
    A.box(ROOT + "/Mat/Top", (mx, my, BT + MAT[2] / 2), MAT, A.mat("RubberMat", (.08, .08, .09), .9), .003)
    A.collider_box(ROOT + "/Mat/TopCol", (mx, my, BT + MAT[2] / 2), MAT, A.pmat("rubber_mat", .8, .7))
    # the flange
    f = spec["flange"]; F = PARTS["flange"]
    S._rigid(A, F, tuple(float(v) for v in f["pos"]), float(f["yaw_deg"]), float(f["mass_kg"]))
    pmf = A.pmat("flange_alu", FL_MU, FL_MU - 0.05); cast = A.mat("CastAluminium", (.66, .68, .70), .45, .8)
    for name, pts in flange_pieces():
        _hull(A, F + "/Col" + name, pts, pm=pmf)
    h = FL_T / 2
    for k in range(48):                                     # its look: a ring of 48 sectors with the four holes drawn round
        a0, a1 = 7.5 * k - 3.75, 7.5 * k + 3.75
        near = min(abs(((7.5 * k) - 90.0 * q + 180.0) % 360.0 - 180.0) for q in range(4))
        if near < 6.0:
            _hull(A, F + f"/V{k:02d}i", _sector(FL_RI, PCD_R - HOLE_R, a0, a1, -h, h), cast)
            _hull(A, F + f"/V{k:02d}o", _sector(PCD_R + HOLE_R, FL_RO, a0, a1, -h, h), cast)
        else:
            _hull(A, F + f"/V{k:02d}", _sector(FL_RI, FL_RO, a0, a1, -h, h), cast)
    for q in range(4):
        hx2, hy2 = _rot(90.0 * q, PCD_R, 0.0)
        A.prism(F + f"/HoleRim{q}", (hx2, hy2, h + 0.0002), HOLE_R + 0.002, 0.0004, A.mat("HoleRim", (.20, .20, .21), .6, .6), 24)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(F)).CreateAngularDampingAttr(0.5)
    return {"housing": P, "flange": F}


def post_build(H, spec):
    return {}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))




# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Housing/" in p: return "housing"
    if "/Mat/" in p: return "mat"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def fl_geom(spec, st):
    """The flange: its holes' middles (world, on its underside), each hole's offset from the stud nearest it (m), its
    underside's middle above the housing's face and above the mat (m), its tilt (deg), its lowest point (z)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    holes = [c + R @ np.array([PCD_R * math.cos(math.radians(90.0 * q)), PCD_R * math.sin(math.radians(90.0 * q)), -FL_T / 2]) for q in range(4)]
    studs = [np.asarray(s, float) for s in spec["housing"]["studs_xy"]]
    off = [min(float(np.linalg.norm(hh[:2] - s)) for s in studs) for hh in holes]
    under = c - R[:, 2] * FL_T / 2
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    low = float(under[2] - FL_RO * math.sin(math.radians(min(tilt, 90.0))))
    return {"holes": holes, "off": off, "above_face": float(under[2] - spec["housing"]["face_z"]),
            "above_mat": float(under[2] - spec["mat"]["top_z"]), "tilt": tilt, "low": low, "c": c,
            "yaw": math.degrees(math.atan2(R[1, 0], R[0, 0]))}


def extra_state(env):
    """30 Hz: fl_lifted (latched: its underside rose 10 mm off the mat), fl_above_face_mm, fl_tilt_deg, fl_hole_off_mm
    (the largest of its holes' offsets from the studs), fl_low_z. Events: flange_lifted, flange_on_studs."""
    st = getattr(env, "_fl", None)
    if st is None:
        st = env._fl = {"lifted": False, "on": False}
    g = fl_geom(env.spec, env.part_state("flange"))
    if not st["lifted"] and g["above_mat"] > 0.010:
        st["lifted"] = True
        env.event("flange_lifted", label="the flange is off the mat")
    on = g["above_face"] * 1000 <= ON_TOL["up_mm"] and g["tilt"] <= ON_TOL["tilt_deg"] and max(g["off"]) * 1000 <= ON_TOL["hole_mm"]
    if not st["on"] and on:
        st["on"] = True
        env.event("flange_on_studs", label="the flange sits on the housing over its studs")
    return {"fl_lifted": bool(st["lifted"]), "fl_above_face_mm": round(1000 * g["above_face"], 3), "fl_tilt_deg": round(g["tilt"], 3),
            "fl_hole_off_mm": round(1000 * max(g["off"]), 3), "fl_low_z": round(g["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [], "note": "no declared joints: the housing, its studs and the mat are static colliders, the flange "
                                                  "a free rigid body. No pose writes to parts."}


def hud(env):
    try:
        g = fl_geom(env.spec, env.part_state("flange"))
        return (f"Measured: flange {1000 * g['above_face']:+.0f} mm above the housing's face · holes {1000 * max(g['off']):.1f} mm off "
                f"the studs · tilt {g['tilt']:.1f}°")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("flange"); g = fl_geom(sp, st)
    objs = {"flange": {"pos": np.round(g["c"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                       "yaw_deg": round(g["yaw"], 3), "holes_xyz": [np.round(hh, 5).tolist() for hh in g["holes"]],
                       "outer_r_m": FL_RO, "thick_m": FL_T, "top_center_xyz": np.round(g["c"] + _R(st["quat_wxyz"])[:, 2] * FL_T / 2, 5).tolist(), "hole_r_m": HOLE_R, "holes_circle_r_m": PCD_R,
                       "friction": FL_MU, "tilt_deg": round(g["tilt"], 3), "underside_above_face_m": round(g["above_face"], 5),
                       "underside_above_mat_m": round(g["above_mat"], 5),
                       "note": "pos = its middle; holes_xyz = the middles of its four holes on its underside; how heavy it is is "
                               "not reported"}}
    hs = sp["housing"]
    fx = {"housing": {"center_xy": hs["center_xy"], "r_m": HOUSING_R, "face_z": hs["face_z"], "studs_xy": hs["studs_xy"],
                      "stud_r_m": STUD_R, "stud_top_z": hs["stud_top_z"], "stud_tip_chamfer_m": STUD_TIP},
          "mat": {"center_xy": sp["mat"]["center_xy"], "top_z": sp["mat"]["top_z"], "size_m": list(MAT)},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 26, "fingertip_thickness": 9, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]




def pip_focus(env):
    if env.focus is not None:
        return env.focus
    hs = env.spec["housing"]
    return np.array([hs["center_xy"][0], hs["center_xy"][1], hs["face_z"]])


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    face = BT + HOUSING_H
    return {
        "overview": MAIN_CAM,
        "housing": ((0.30, -0.05, face + 0.30), (0.52, 0.10, face), 32.0),          # from in front and above, onto the studs
        "mat": ((0.40, -0.50, BT + 0.30), (0.40, -0.20, BT + 0.01), 36.0),          # the flange on its mat
    }
