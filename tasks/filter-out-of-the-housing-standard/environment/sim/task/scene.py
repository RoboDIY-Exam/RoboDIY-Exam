"""Scene module of the RoboDIY Exam task filter-out-of-the-housing.

Lift the used filter cartridge out of its housing by its bail and stand it in the drip tray.

A maintenance bay in a warehouse (the bay and the fitter's bench of the gear task). On the bench stands an open filter
housing (static: a steel canister 100 mm across, its bore 80 mm across and 200 mm deep, its lid off). In it, on its
floor, stands the used cartridge (68 mm across, 100 mm tall, 500 g wet) with a wire bail standing up on its end cap:
a loop 24 mm across (20 mm inside) of 4 mm wire, turned some way; the bail's top is 70 mm below the housing's rim. The
cartridge's O-ring holds it in its seat (hidden: 2-4 N). The hand (63 x 200 mm) does not go into the bore and the
stock fingers reach only 47 mm below it. A drip tray stands on the bench beside the housing.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the
cartridge can touch is a real PhysX collider (the bench; the housing: its floor and a ring of wall sectors; the drip
tray: its floor and walls, static; the cartridge: its body and twelve pieces of its bail, a rigid body); the bay is
visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the O-ring, a fixed joint world -> cartridge at its pose,
breakForce = the hidden hold, breakTorque = the hold x 30 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "filter-out-of-the-housing"
TITLE = "Filter out of the housing"
GOAL = "Lift the used filter cartridge out of its housing by its bail and stand it in the drip tray."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 113000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · O-ring = declared joint (its hold hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the cartridge's O-ring holds it."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.25, -0.85, 1.45), (0.46, -0.02, 0.92), 30.0)
PIP_OFF = (0.10, -0.14, 0.10)
PIP_FOCAL = 45.0
PARTS = {"cartridge": ROOT + "/Cartridge"}
SEALABLE = {"cartridge": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
ORING_J = ROOT + "/Mech/ORing"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

HOUSING_R, BORE_R, BORE_D, H_FLOOR = 0.050, 0.040, 0.200, 0.015   # the housing: outer radius, bore radius, bore depth, its floor's thickness
CART_R, CART_H, CART_MASS, CART_MU = 0.034, 0.100, 0.50, 0.40
LOOP_R, LOOP_W, LOOP_GAP = 0.012, 0.004, 0.003   # the bail: its wire's middle radius, the wire's thickness, its bottom above the end cap
HOLD = (2.0, 4.0)                             # the O-ring's hold (N; hidden)
TRAY = (0.200, 0.160, 0.020, 0.003)           # the drip tray: x, y, tall, wall
ON_TOL = {"tilt_deg": 15.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    hx, hy = 0.52 + j(0.012), 0.08 + j(0.015)                   # the housing
    cx, cy = j(0.003), j(0.003)                                 # the cartridge off the bore's axis
    yaw = float(rng.uniform(0.0, 180.0))                        # the bail's turn (its loop's axis, world)
    tx, ty = 0.42 + j(0.012), -0.22 + j(0.012)                  # the drip tray
    hold = float(rng.uniform(*HOLD))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    floor = BT + H_FLOOR
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(floor + BORE_D + 0.08, 5),
        "housing": {"center_xy": r5([hx, hy]), "floor_z": round(floor, 5), "rim_z": round(floor + BORE_D, 5), "bore_r": BORE_R},
        "cartridge": {"pos": r5([hx + cx, hy + cy, floor]), "yaw_deg": round(yaw, 3), "hold_N": round(hold, 3)},
        "tray": {"center_xy": r5([tx, ty]), "floor_z": round(BT + 0.003, 5), "rim_z": round(BT + TRAY[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cartridge.hold_N (how hard the O-ring holds the cartridge in its seat)"],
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
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _shell(A, path, prof, n, pm=None, look=None, offset=0.0003, cx=0.0, cy=0.0):
    """A ring of sectors of a shell of revolution about (cx, cy): prof = [(r_in, r_out, z), ...] from bottom to top; one
    convex piece per sector and profile step. Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            pts = []
            for (ri, ro, z) in (prof[m], prof[m + 1]):
                for a in (a0, a1):
                    for r in ((ri * c if pm is not None else ri), ro):
                        pts.append([cx + r * math.cos(a), cy + r * math.sin(a), z])
            _hull(A, path + f"{k:02d}_{m}", pts, look=look, pm=pm, offset=offset)


def loop_pieces(n=12):
    """The bail's pieces in the cartridge's frame (origin at its bottom's middle, z up): n straight pieces of wire (4 x 4
    mm) round a circle of radius 12 mm in the x = 0 plane (so the loop's opening faces along x), its bottom 3 mm above
    the end cap."""
    zc = CART_H + LOOP_GAP + LOOP_R; h = LOOP_W / 2; out = []
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        pts = []
        for a in (a0, a1):
            for dr in (-h, h):
                y, z = (LOOP_R + dr) * math.cos(a), zc + (LOOP_R + dr) * math.sin(a)
                for x in (-h, h):
                    pts.append([x, y, z])
        out.append(pts)
    return out


def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def add_task(A, spec):
    """The housing (static), the drip tray (static), the cartridge (a rigid body)."""
    h = spec["housing"]; hx, hy = h["center_xy"]; PH = ROOT + "/Housing"
    A.xform(PH, (hx, hy, BT), 0.0)
    blue = A.mat("HousingBlue", (.12, .28, .52), .4, .5); steel = A.mat("HousingSteel", (.62, .64, .66), .3, .9)
    dark = A.mat("HousingInside", (.10, .10, .11), .6, .4)
    pm = A.pmat("housing_steel", .4, .35)
    _hull(A, PH + "/FloorCol", _prism(_poly(HOUSING_R, 32), 0.0, H_FLOOR), pm=pm)
    _shell(A, PH + "/WallCol", [(BORE_R, HOUSING_R, H_FLOOR), (BORE_R, HOUSING_R, H_FLOOR + BORE_D)], 32, pm=pm)
    _hull(A, PH + "/Floor", _prism(_poly(HOUSING_R, 64), 0.0, H_FLOOR), dark)
    _shell(A, PH + "/Wall", [(BORE_R, HOUSING_R, H_FLOOR), (BORE_R, HOUSING_R, H_FLOOR + BORE_D - 0.012)], 64, look=blue)
    _shell(A, PH + "/Thread", [(BORE_R, HOUSING_R + 0.002, H_FLOOR + BORE_D - 0.012), (BORE_R, HOUSING_R + 0.002, H_FLOOR + BORE_D)], 64, look=steel)
    _shell(A, PH + "/Lining", [(BORE_R - 0.0005, BORE_R, H_FLOOR), (BORE_R - 0.0005, BORE_R, H_FLOOR + BORE_D - 0.002)], 48, look=dark)
    for sx, sy in ((1, 0), (-1, 0), (0, 1), (0, -1)):         # feet / mounting lugs (visual)
        A.box(PH + f"/Lug{sx}{sy}".replace("-", "m"), (sx * (HOUSING_R + 0.012), sy * (HOUSING_R + 0.012), 0.006), (0.030 if sx else 0.020, 0.020 if sx else 0.030, 0.012), steel, .003)
    A.prism(PH + "/Pipe", (0.0, HOUSING_R + 0.035, 0.060), 0.012, 0.030, steel, 20)
    # the housing's bowl (lid), set aside on the bench (visual)
    A.prism(PH + "/LidAside", (-0.13, 0.08, 0.025), 0.055, 0.050, blue, 48)
    # the drip tray: static
    t = spec["tray"]; tx, ty = t["center_xy"]; T = ROOT + "/DripTray"
    X, Y, H, W = TRAY; grey = A.mat("TrayGrey", (.35, .37, .38), .5, .5)
    for name, lo, hi in (("Floor", (tx - X / 2, ty - Y / 2, BT), (tx + X / 2, ty + Y / 2, BT + 0.003)),
                         ("WallXN", (tx - X / 2, ty - Y / 2, BT), (tx - X / 2 + W, ty + Y / 2, BT + H)),
                         ("WallXP", (tx + X / 2 - W, ty - Y / 2, BT), (tx + X / 2, ty + Y / 2, BT + H)),
                         ("WallYN", (tx - X / 2, ty - Y / 2, BT), (tx + X / 2, ty - Y / 2 + W, BT + H)),
                         ("WallYP", (tx - X / 2, ty + Y / 2 - W, BT), (tx + X / 2, ty + Y / 2, BT + H))):
        _hull(A, T + f"/{name}Col", _box(lo, hi), pm=A.pmat("tray", .5, .45)); _hull(A, T + f"/{name}", _box(lo, hi), grey)
    # the cartridge: a rigid body, its frame at its bottom's middle, turned so that its bail's opening faces its x
    c = spec["cartridge"]; PC = PARTS["cartridge"]
    cp = S._rigid(A, PC, tuple(float(v) for v in c["pos"]), float(c["yaw_deg"]), CART_MASS)
    UsdPhysics.MassAPI(cp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, CART_H / 2))
    Ixx = CART_MASS * (3 * CART_R ** 2 + CART_H ** 2) / 12; Izz = CART_MASS * CART_R ** 2 / 2
    UsdPhysics.MassAPI(cp).CreateDiagonalInertiaAttr(Gf.Vec3f(Ixx, Ixx, Izz))
    paper = A.mat("FilterPleats", (.80, .72, .50), .9); cap = A.mat("EndCap", (.20, .20, .22), .45, .4); wire = A.mat("BailWire", (.75, .76, .78), .25, .95)
    pm_c = A.pmat("cartridge", CART_MU, CART_MU - 0.05)
    _hull(A, PC + "/BodyCol", _prism(_poly(CART_R, 24), 0.0, CART_H), pm=pm_c)
    A.prism(PC + "/Body", (0.0, 0.0, CART_H / 2), CART_R - 0.0008, CART_H - 0.012, paper, 48)
    for k in range(24):                                     # pleats (visual)
        a = 2 * math.pi * k / 24
        A.box(PC + f"/Pleat{k:02d}", ((CART_R - 0.0012) * math.cos(a), (CART_R - 0.0012) * math.sin(a), CART_H / 2), (0.002, 0.002, CART_H - 0.014),
              A.mat("PleatShade", (.66, .58, .38), .9), .0005)
    A.prism(PC + "/CapBottom", (0.0, 0.0, 0.003), CART_R, 0.006, cap, 48)
    A.prism(PC + "/CapTop", (0.0, 0.0, CART_H - 0.003), CART_R, 0.006, cap, 48)
    A.prism(PC + "/Stud", (0.0, 0.0, CART_H + LOOP_GAP / 2), 0.004, LOOP_GAP + 0.001, wire, 12)
    _hull(A, PC + "/StudCol", _prism(_poly(0.004, 8), CART_H - 0.0005, CART_H + LOOP_GAP + 0.0005), pm=pm_c)
    for k, pts in enumerate(loop_pieces()):
        _hull(A, PC + f"/BailCol{k:02d}", pts, pm=pm_c, offset=0.001)
        _hull(A, PC + f"/Bail{k:02d}", pts, wire)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PC)).CreateAngularDampingAttr(0.8)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PC)).CreateLinearDampingAttr(0.3)
    return {"housing": PH, "tray": T, "cartridge": PC}


def _quat_z(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))


def post_build(H, spec):
    """Declared mechanism: the O-ring, a fixed joint world -> cartridge at its pose (breakForce = the hidden hold,
    breakTorque = the hold x 30 mm)."""
    stage = H["stage"]; c = spec["cartridge"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, ORING_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["cartridge"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in c["pos"]])); k.CreateLocalRot0Attr().Set(_quat_z(c["yaw_deg"]))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(c["hold_N"])); k.CreateBreakTorqueAttr(float(c["hold_N"]) * 0.030)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"o_ring": ORING_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Housing" in p: return "housing"
    if "/DripTray" in p: return "drip tray"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def cart_geom(spec, st):
    """The cartridge: its bottom's middle (pos), its tilt (deg), its bail's middle and the bail's axis (the way its
    opening faces, world), its bottom above the housing's rim (m), in the housing or not, in the drip tray or not
    (its middle inside the tray's walls, its bottom on the tray's floor), its lowest point (z)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    loop = c + R @ np.array([0.0, 0.0, CART_H + LOOP_GAP + LOOP_R])
    mid = c + R @ np.array([0.0, 0.0, CART_H / 2])
    rim = [c + R @ np.array([CART_R * math.cos(a), CART_R * math.sin(a), z]) for a in np.linspace(0, 2 * math.pi, 12, endpoint=False) for z in (0.0, CART_H)]
    low = float(min(p[2] for p in rim))
    h = spec["housing"]; t = spec["tray"]; X, Y, H, W = TRAY
    inside = bool(math.hypot(mid[0] - h["center_xy"][0], mid[1] - h["center_xy"][1]) < HOUSING_R and mid[2] < h["rim_z"])
    in_tray = bool(abs(mid[0] - t["center_xy"][0]) < X / 2 - W and abs(mid[1] - t["center_xy"][1]) < Y / 2 - W and low < t["floor_z"] + 0.006)
    return {"pos": c, "tilt": tilt, "loop": loop, "axis": R[:, 0], "above_rim": float(low - h["rim_z"]), "inside": inside,
            "in_tray": in_tray, "low": low}


def extra_state(env):
    """30 Hz: cart_free (latched: it rose 3 mm off its seat), cart_out (latched: its lowest point rose above the rim),
    cart_inside, cart_in_tray, cart_tilt_deg, cart_low_z. Events: cartridge_free, cartridge_out, cartridge_in_tray."""
    st = getattr(env, "_cf", None)
    if st is None:
        st = env._cf = {"free": False, "out": False, "tray": False}
    g = cart_geom(env.spec, env.part_state("cartridge"))
    if not st["free"] and g["pos"][2] > env.spec["housing"]["floor_z"] + 0.003:
        st["free"] = True
        env.event("cartridge_free", label="the O-ring lets the cartridge go")
    if not st["out"] and g["above_rim"] > 0.0:
        st["out"] = True
        env.event("cartridge_out", label="the cartridge is out of the housing")
    if not st["tray"] and g["in_tray"] and g["tilt"] <= ON_TOL["tilt_deg"]:
        st["tray"] = True
        env.event("cartridge_in_tray", label="the cartridge stands in the drip tray")
    return {"cart_free": bool(st["free"]), "cart_out": bool(st["out"]), "cart_inside": g["inside"], "cart_in_tray": g["in_tray"],
            "cart_tilt_deg": round(g["tilt"], 2), "cart_low_z": round(g["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the O-ring is a fixed joint world -> cartridge, breakForce = the hidden hold, breakTorque = the hold x 30 "
                    "mm; nothing changes it at run time. The housing and the drip tray are static. No pose writes to parts."}


def hud(env):
    try:
        g = cart_geom(env.spec, env.part_state("cartridge"))
        where = "in the housing" if g["inside"] else ("in the drip tray" if g["in_tray"] else "out")
        return f"Measured: cartridge {where} · {1000 * g['above_rim']:+.0f} mm above the rim · tilt {g['tilt']:.0f}°"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("cartridge"); g = cart_geom(sp, st)
    objs = {"cartridge": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                          "bail_center_xyz": np.round(g["loop"], 5).tolist(), "bail_axis_xyz": np.round(g["axis"], 4).tolist(),
                          "bail_wire_mid_r_m": LOOP_R, "bail_wire_m": LOOP_W, "radius_m": CART_R, "height_m": CART_H, "mass_kg": CART_MASS,
                          "tilt_deg": round(g["tilt"], 2), "bottom_above_rim_m": round(g["above_rim"], 5), "in_housing": g["inside"],
                          "in_tray": g["in_tray"], "lowest_z": round(g["low"], 5),
                          "note": "pos = its bottom's middle; its bail stands upright on its end cap (its middle 115 mm above the "
                                  "bottom), its opening facing along bail_axis_xyz (20 mm across inside); held in its seat by the O-ring "
                                  "until pulled harder than it holds (not reported)"}}
    h = sp["housing"]; t = sp["tray"]
    fx = {"housing": {"center_xy": h["center_xy"], "floor_z": h["floor_z"], "rim_z": h["rim_z"], "bore_r_m": BORE_R, "outer_r_m": HOUSING_R},
          "drip_tray": {"center_xy": t["center_xy"], "size_m": list(TRAY[:3]), "floor_z": t["floor_z"], "rim_z": t["rim_z"]},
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
    return env.tcp()


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "housing_top": ((0.54, 0.02, BT + 0.60), (0.52, 0.08, BT + 0.10), 22.0),    # down the bore
        "tray": ((0.55, -0.48, BT + 0.30), (0.42, -0.22, BT + 0.02), 30.0),
    }
