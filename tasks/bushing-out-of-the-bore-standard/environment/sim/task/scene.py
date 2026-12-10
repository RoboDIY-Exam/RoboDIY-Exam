"""Scene module of the RoboDIY Exam task bushing-out-of-the-bore.

Pull the bronze bushing out of its bore in the gearbox housing and stand it upright in the parts tray.

A maintenance bay in a warehouse (concrete floor, block wall, steel shelving). On a steel fitter's bench stands a cast-iron
gearbox housing (180 x 140 x 90 mm, bolted down). In its top face is a blind bore 22.6 mm across; a bronze bushing
(22 mm outside, 12 mm inside, 16-22 mm long) is pressed into it, its top flush with the face. Nothing sticks out to
grip from outside, and the 12 mm hole is narrower than the closed stock fingertips (2 x 9 mm thick, 26 mm wide). How
hard the press fit holds the bushing is hidden. A blue parts tray stands on the bench.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a part can touch is
a real PhysX collider (bench, housing: a ring of convex sectors around the bore and the bore floor, tray, bushing: a ring
of convex sectors); the bay around is visual only. The housing and the tray are static; the bushing is a free rigid
body.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Retention/): the press fit is a breakable D6 joint between the world
(the housing is static) and the bushing at its pressed-in pose that resists only lifting out (transZ limits -0.001 .. 0;
the bore holds it sideways); PhysX breaks it when the pull exceeds the hidden force (20-35 N).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "bushing-out-of-the-bore"
TITLE = "Pull the bushing out of the bore"
GOAL = "Pull the bronze bushing out of its bore in the gearbox housing and stand it upright in the parts tray."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 27000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · press fit = declared breakable joint (pull-out force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the press fit holds the bushing."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.45), (0.42, 0.0, 0.86), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 50.0
PARTS = {"bushing": ROOT + "/Bushing"}
SEALABLE = {"bushing": False}
DECLARED_JOINTS = [ROOT + "/Retention/"]
FIT_J = ROOT + "/Retention/press_fit"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

HOUSING = (0.180, 0.140, 0.090)               # gearbox housing block: x, y, height
BORE_R = 0.0113                               # the bore (22.6 mm across)
BUSH_RO, BUSH_RI = 0.0110, 0.0060             # bushing: 22 mm outside, 12 mm inside
BRONZE = 8800.0                               # kg/m3
TRAY = (0.140, 0.100, 0.025)                  # parts tray outside: x, y, height
TRAY_WALL, TRAY_FLOOR = 0.004, 0.003


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    hx, hy, hyaw = 0.48 + j(0.020), 0.08 + j(0.030), j(15.0)
    bore_off = j(0.020)                       # the bore's place along the housing
    length = float(rng.uniform(0.016, 0.022))
    tx, ty, tyaw = 0.40 + j(0.020), -0.24 + j(0.030), j(10.0)
    pull_N = float(rng.uniform(20.0, 35.0))   # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + HOUSING[2]
    ox, oy = _rot(hyaw, bore_off, 0.0)
    mass = BRONZE * math.pi * (BUSH_RO ** 2 - BUSH_RI ** 2) * length
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": top + 0.05,
        "housing": {"center_xy": r5([hx, hy]), "yaw_deg": round(hyaw, 3), "size": list(HOUSING), "top_z": round(top, 5)},
        "bore": {"center_xy": r5([hx + ox, hy + oy]), "radius": BORE_R, "floor_z": round(top - length, 5)},
        "bushing": {"r_out": BUSH_RO, "r_in": BUSH_RI, "length": round(length, 5), "mass": round(mass, 5), "mu": 0.5,
                    "center_xy": r5([hx + ox, hy + oy]), "bottom_z": round(top - length, 5), "pull_out_force_N": round(pull_N, 4)},
        "tray": {"center_xy": r5([tx, ty]), "yaw_deg": round(tyaw, 3), "size": list(TRAY), "floor_z": round(BT + TRAY_FLOOR, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["bushing.pull_out_force_N (how hard the press fit holds the bushing)"],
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
def _tube(A, path, ro, ri, z0, z1, mat, n=48, outer=True, inner=True, ends=True):
    """Visual tube (or bore wall) mesh about the local z axis: outer and inner walls and the two annular ends."""
    pts, faces = [], []
    for r in (ro, ri):
        for z in (z0, z1):
            for k in range(n):
                a = 2 * math.pi * k / n
                pts.append([r * math.cos(a), r * math.sin(a), z])
    o0, o1, i0, i1 = 0, n, 2 * n, 3 * n
    for k in range(n):
        q = (k + 1) % n
        if outer: faces.append([o0 + k, o0 + q, o1 + q, o1 + k])
        if inner: faces.append([i0 + q, i0 + k, i1 + k, i1 + q])
        if ends:
            faces.append([o1 + k, o1 + q, i1 + q, i1 + k])
            faces.append([o0 + q, o0 + k, i0 + k, i0 + q])
    return A.mesh(path, pts, faces, mat)


def _plate_with_hole(A, path, cx, half, r, z, mat, n=64):
    """Visual top face: the square |x - cx|, |y| <= half at height z with a round hole of radius r at (cx, 0)."""
    pts, faces = [], []
    for k in range(n):
        a = 2 * math.pi * k / n; c, s = math.cos(a), math.sin(a)
        m = half / max(abs(c), abs(s))
        pts.append([cx + r * c, r * s, z]); pts.append([cx + m * c, m * s, z])
    for k in range(n):
        q = (k + 1) % n
        faces.append([2 * k, 2 * k + 1, 2 * q + 1, 2 * q])
    return A.mesh(path, pts, faces, mat)


def add_task(A, spec):
    h = spec["housing"]; hx, hy = h["center_xy"]; yaw = h["yaw_deg"]; HX, HY, HZ = HOUSING
    b = spec["bushing"]; L = b["length"]
    cast = A.mat("CastIronGreen", (.20, .28, .25), .55, .3)
    machined = A.mat("MachinedIron", (.52, .54, .55), .28, .9)
    bolt = A.mat("BoltBlack", (.05, .05, .055), .4, .7)
    pm_c = A.pmat("cast_iron", .35, .3)
    PH = ROOT + "/Housing"
    A.xform(PH, (hx, hy, BT), yaw)
    bx = _rot(-yaw, b["center_xy"][0] - hx, b["center_xy"][1] - hy)[0]      # the bore along the housing's x
    zf = b["bottom_z"] - BT                                                 # the bore floor, above the bench
    # visual body: the block below the top face, its flanges and bolts, the machined top with the bore
    A.box(PH + "/Body", (0, 0, zf / 2), (HX, HY, zf), cast, .0008)
    sq = 0.020
    for nm_, c, sz in [("MidL", ((-HX / 2 + bx - sq) / 2, 0), (bx - sq + HX / 2, HY)), ("MidR", ((HX / 2 + bx + sq) / 2, 0), (HX / 2 - bx - sq, HY)),
                       ("MidF", (bx, (-HY / 2 - sq) / 2), (2 * sq, HY / 2 - sq)), ("MidB", (bx, (HY / 2 + sq) / 2), (2 * sq, HY / 2 - sq))]:
        A.box(PH + "/" + nm_, (c[0], c[1], (zf + HZ - 0.003) / 2), (sz[0], sz[1], HZ - 0.003 - zf), cast, .0005)
    for nm_, c, sz in [("TopL", ((-HX / 2 + bx - sq) / 2, 0), (bx - sq + HX / 2, HY)), ("TopR", ((HX / 2 + bx + sq) / 2, 0), (HX / 2 - bx - sq, HY)),
                       ("TopF", (bx, (-HY / 2 - sq) / 2), (2 * sq, HY / 2 - sq)), ("TopB", (bx, (HY / 2 + sq) / 2), (2 * sq, HY / 2 - sq))]:
        A.box(PH + "/" + nm_, (c[0], c[1], HZ - 0.0015), (sz[0], sz[1], 0.003), machined, .0005)
    _plate_with_hole(A, PH + "/TopRing", bx, sq, BORE_R, HZ, machined)
    _tube(A, PH + "/BoreWall", BORE_R + 0.002, BORE_R, zf, HZ - 0.0002, machined, outer=False, ends=False)
    for sxy in [(-1, -1), (-1, 1), (1, -1), (1, 1)]:
        fx, fy = sxy[0] * (HX / 2 + 0.012), sxy[1] * (HY / 2 - 0.022)
        A.box(PH + f"/Flange{sxy[0] + 1}{sxy[1] + 1}", (fx, fy, 0.006), (0.030, 0.036, 0.012), cast, .003)
        A.prism(PH + f"/Bolt{sxy[0] + 1}{sxy[1] + 1}", (fx, fy, 0.016), 0.0065, 0.008, bolt, 6)
    A.prism(PH + "/OilPlug", (HX / 2 + 0.003, 0.02, HZ * 0.35), 0.009, 0.006, bolt, 6, axis="X")
    # colliders: the block below the bore floor, the frame around the bore's square, and a ring of sectors for the bore wall
    A.collider_box(PH + "/Col/Base", (0, 0, zf / 2), (HX, HY, zf), pm_c)
    hz = HZ - zf
    for nm_, c, sz in [("L", ((-HX / 2 + bx - sq) / 2, 0), (bx - sq + HX / 2, HY)), ("R", ((HX / 2 + bx + sq) / 2, 0), (HX / 2 - bx - sq, HY)),
                       ("F", (bx, (-HY / 2 - sq) / 2), (2 * sq, HY / 2 - sq)), ("B", (bx, (HY / 2 + sq) / 2), (2 * sq, HY / 2 - sq))]:
        A.collider_box(PH + f"/Col/Frame{nm_}", (c[0], c[1], zf + hz / 2), (sz[0], sz[1], hz), pm_c)
    S.ring_colliders(A, PH + "/Col/Bore", (bx, 0.0), BORE_R, 0.0305, zf, HZ, pm_c, n=24)
    # the bushing: a free bronze tube in the bore, pressed in (post_build), its top flush with the housing's top face
    cx, cy = b["center_xy"]
    I = 1.0e-5                                                              # raised for solver stability
    prim = S.rigid(A, PARTS["bushing"], (cx, cy, b["bottom_z"]), 0.0, b["mass"])
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(I, I, I))
    bronze = A.mat("Bronze", (.72, .50, .25), .3, .95)
    _tube(A, PARTS["bushing"] + "/Tube", BUSH_RO, BUSH_RI, 0.0, L, bronze)
    _tube(A, PARTS["bushing"] + "/Chamfer", BUSH_RI + 0.0006, BUSH_RI, L - 0.0001, L + 0.00005, A.mat("BronzeBright", (.86, .66, .38), .2, .95),
          outer=False, inner=False)
    S.ring_colliders(A, PARTS["bushing"] + "/Col", (0.0, 0.0), BUSH_RI, BUSH_RO, 0.0, L, A.pmat("bronze", b["mu"], b["mu"] - .1), n=24)
    # the parts tray (static)
    t = spec["tray"]; tx, ty = t["center_xy"]; TX, TY, TZ = TRAY; w = TRAY_WALL
    blue = A.mat("TrayBlue", (.08, .30, .62), .55)
    pm_t = A.pmat("tray_pp", .5, .45)
    PT = ROOT + "/Tray"
    A.xform(PT, (tx, ty, BT), t["yaw_deg"])
    parts = [("Floor", (0, 0, TRAY_FLOOR / 2), (TX, TY, TRAY_FLOOR)),
             ("WallN", (0, -TY / 2 + w / 2, TZ / 2), (TX, w, TZ)), ("WallP", (0, TY / 2 - w / 2, TZ / 2), (TX, w, TZ)),
             ("WallL", (-TX / 2 + w / 2, 0, TZ / 2), (w, TY - 2 * w, TZ)), ("WallR", (TX / 2 - w / 2, 0, TZ / 2), (w, TY - 2 * w, TZ))]
    for nm_, c, sz in parts:
        A.box(PT + "/" + nm_, c, sz, blue, .0015)
        A.collider_box(PT + "/Col" + nm_, c, sz, pm_t)
    return {"housing": PH, "bushing": PARTS["bushing"], "tray": PT}


def post_build(H, spec):
    """Declared mechanism: the press fit = a breakable D6 joint between the world (the housing is static) and the bushing
    at its pressed-in pose: it resists only lifting out (transZ -0.001 .. 0); the bore holds the bushing sideways;
    PhysX breaks it when its constraint force exceeds the hidden pull-out force."""
    stage = H["stage"]; b = spec["bushing"]; cx, cy = b["center_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Retention")
    j = UsdPhysics.Joint.Define(stage, FIT_J)
    j.GetBody1Rel().SetTargets([Sdf.Path(PARTS["bushing"])])
    prim = j.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(prim, "transZ"); la.CreateLowAttr(-0.001); la.CreateHighAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    j.CreateLocalPos0Attr(Gf.Vec3f(float(cx), float(cy), float(b["bottom_z"]))); j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateBreakForceAttr(float(b["pull_out_force_N"])); j.CreateBreakTorqueAttr(1.0e4)
    j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
    return {"press_fit": FIT_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Housing" in p: return "housing"
    if "/Tray" in p: return "tray"
    if "/Bench/" in p: return "bench"
    return None


def _out_mm(env):
    """How far the bushing's underside is above its pressed-in place (mm)."""
    return 1000.0 * (float(env.part_state("bushing")["pos"][2]) - env.spec["bushing"]["bottom_z"])


def extra_state(env):
    """30 Hz: how far the bushing has come up out of its seat (bushing_up_mm); the first rise > 0.5 mm means the declared
    press fit let go (event press_fit_released)."""
    st = getattr(env, "_bs", None)
    if st is None:
        st = env._bs = {"freed": False}
    up = _out_mm(env)
    if not st["freed"] and up > 0.5:
        st["freed"] = True
        env.event("press_fit_released", up_mm=round(up, 2), label="declared: the press fit let go of the bushing")
    return {"bushing_up_mm": round(up, 2), "bushing_freed": bool(st["freed"])}


def hud(env):
    try:
        L = env.spec["bushing"]["length"]
        return f"Measured: bushing {_out_mm(env):+.1f} mm from its seat ({L * 1000:.0f} mm long: out of the bore at +{L * 1000:.0f} mm)"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; b = sp["bushing"]; h = sp["housing"]; t = sp["tray"]
    st = env.part_state("bushing")
    objs = {"bushing": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                        "outer_diameter_m": 2 * BUSH_RO, "inner_diameter_m": 2 * BUSH_RI, "length_m": b["length"], "mass_kg": b["mass"],
                        "note": "pos = the centre of the bushing's underside (its axis vertical); a bronze tube, pressed into the bore "
                                "with its top flush with the housing's top face"}}
    fx = {"housing": {"center_xy": h["center_xy"], "yaw_deg": h["yaw_deg"], "size_m": list(HOUSING), "top_z": h["top_z"],
                      "note": "cast iron, bolted to the bench (it does not move)"},
          "bore": {"center_xy": sp["bore"]["center_xy"], "diameter_m": 2 * BORE_R,
                   "note": "a blind bore: the bushing sits on its floor"},
          "press_fit": {"note": "the bushing is pressed into the bore: pulled straight out it lets go above a force that is not "
                                "reported; the bore holds it sideways"},
          "tray": {"center_xy": t["center_xy"], "yaw_deg": t["yaw_deg"], "outer_size_m": list(TRAY), "wall_m": TRAY_WALL,
                   "floor_top_z": t["floor_z"]},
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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The bay's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance cell would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    t = BT + HOUSING[2]
    return {
        "overview": MAIN_CAM,
        "housing": ((0.62, -0.16, t + 0.30), (0.48, 0.08, t), 26.0),        # from above, onto the housing's top face
        "tray": ((0.58, -0.40, BT + 0.40), (0.40, -0.24, BT), 26.0),         # the parts tray
    }
