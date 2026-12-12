"""Scene module of the RoboDIY Exam task infuser-out-of-the-teapot.

Lift the tea infuser out of the teapot by its small loop and set it down on the saucer.

A kitchen (the kitchen of the carafe task). On the counter in front of the robot stands a porcelain teapot, its lid off
(static: a body 150 mm across, a shoulder narrowing to an opening 70 mm across, its rim 145 mm up). Inside, on its
bottom, stands a steel mesh tea infuser: a basket 44 mm across and 35 mm tall (50 g) with a small loop on top, 18 mm
across (14 mm inside) of 2 mm wire, standing upright, turned some way; the loop's top is 86 mm below the rim. The wet
leaves stick the basket to the pot's bottom (hidden: 1.5-3.5 N). The hand (63 x 200 mm) does not go into the opening
and the stock fingers reach only 47 mm below it. A saucer stands on the counter beside the teapot.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything the infuser and the
tools can touch is a real PhysX collider (the counter top; the teapot: its bottom, a ring of wall sectors, a ring of
shoulder sectors and its neck, static; the infuser: its basket and twelve pieces of its loop, a rigid body; the saucer:
its floor and a ring of rim sectors, static); the kitchen around, the teapot's spout and handle and the tea are visual.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the leaves, a fixed joint world -> infuser at its pose,
breakForce = the hidden stick, breakTorque = the stick x 30 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "infuser-out-of-the-teapot"
TITLE = "Infuser out of the teapot"
GOAL = "Lift the tea infuser out of the teapot by its small loop and set it down on the saucer."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 108000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · wet leaves = declared joint (their stick hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the wet leaves stick the infuser down."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.95, -0.85, 1.40), (0.46, -0.04, 0.92), 28.0)
PIP_OFF = (0.12, -0.14, 0.08)
PIP_FOCAL = 40.0
PARTS = {"infuser": ROOT + "/Infuser"}
SEALABLE = {"infuser": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
STICK_J = ROOT + "/Mech/Leaves"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
POT_T = 0.004                                 # the teapot's porcelain
POT_R, POT_WALL_H, POT_FLOOR = 0.075, 0.100, 0.006   # its body: outer radius, the straight wall up to, its bottom
NECK_R, NECK_Z0, RIM_Z = 0.035, 0.132, 0.145  # its neck: inner radius, from (the shoulder's end) up to the rim
BASKET_R, BASKET_H = 0.022, 0.035             # the infuser's basket
LOOP_R, LOOP_W = 0.008, 0.002                 # its loop: the wire's middle radius, the wire's thickness
LOOP_GAP = 0.002                              # the loop's bottom above the basket's top
INF_MASS, INF_MU = 0.050, 0.35
STICK = (1.5, 3.5)                            # the wet leaves' stick (N; hidden)
SAUCER_R, SAUCER_RIM, SAUCER_T = 0.075, 0.012, 0.004
ON_TOL = {"r_mm": 55.0, "up_mm": 6.0, "tilt_deg": 15.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    cx, cy = 0.50 + j(0.012), 0.08 + j(0.015)                   # the teapot
    ix, iy = j(0.006), j(0.006)                                 # the infuser off the pot's axis
    yaw = float(rng.uniform(0.0, 180.0))                        # the loop's turn (its plane's normal, world)
    sx, sy = 0.42 + j(0.012), -0.20 + j(0.015)                  # the saucer
    stick = float(rng.uniform(*STICK))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    floor = BT + POT_FLOOR
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(BT + RIM_Z + 0.08, 5),
        "counter": {"top_z": BT, "x": [COUNTER_X0, COUNTER_X1], "y": [COUNTER_Y0, COUNTER_Y1]},
        "teapot": {"center_xy": r5([cx, cy]), "rim_z": round(BT + RIM_Z, 5), "opening_r": NECK_R, "floor_z": round(floor, 5),
                   "inner_r": POT_R - POT_T},
        "infuser": {"pos": r5([cx + ix, cy + iy, floor]), "yaw_deg": round(yaw, 3), "stick_N": round(stick, 3)},
        "saucer": {"center_xy": r5([sx, sy]), "r": SAUCER_R, "top_z": round(BT + SAUCER_T, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["infuser.stick_N (how hard the wet leaves stick the infuser to the pot's bottom)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 1.05], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only kitchen: tiled floor, walls, a splashback behind the counter, wall cabinets, a window, a fridge, a
    kettle and a fruit bowl. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 3.0)
    XW = COUNTER_X1 + 0.06
    A.box(P + "/BackWall", (XW + 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("KitchenWall", (.90, .87, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), A.mat("KitchenWall2", (.86, .84, .78), .85), .002, 3.0)
    A.box(P + "/Splashback", (XW - 0.005, 0.15, BT + 0.30), (0.01, 1.4, 0.56), A.mat("SplashTiles", (.62, .72, .74), .3), .001, 6.0)
    cab = A.mat("KitchenCabinetSage", (.48, .56, .47), .5); handle = A.mat("CabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-0.30, 0.25, 0.80)):
        A.box(P + f"/WallCab{i}", (XW - 0.18, yy, 2.05), (0.34, 0.54, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (XW - 0.355, yy + 0.20, 1.80), (0.012, 0.012, 0.12), handle, .002)
    A.box(P + "/Window", (0.2, 1.585, 1.55), (1.2, 0.01, 0.8), A.mat("WindowSky", (.75, .85, .95), .2, 0, emissive=(1.6, 1.8, 2.1)), .002)
    A.box(P + "/Fridge", (-0.80, 1.25, 0.95), (0.70, 0.66, 1.90), A.mat("FridgeSteel", (.78, .79, .80), .25, .8), .02)
    A.prism(P + "/Kettle", (0.82, 0.62, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (0.20, 0.60, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.20 + dx, 0.60 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
    lamp = A.mat("KitchenLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.0, 8.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    return info


def add_counter(A, spec):
    """The counter: a 40 mm laminate top (collider) on sage cabinets, the robot's riser plate."""
    top = A.mat("CounterLaminate", (.82, .80, .76), .35)
    front = A.mat("CounterFronts", (.42, .50, .42), .5)
    x0, x1, y0, y1 = COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .6, .55))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), front, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"counter_top_z": BT}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["counter"] = add_counter(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    info["task"] = add_task(A, spec)
    return info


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
    """The loop's pieces in the infuser's frame (origin at the basket's bottom middle, z up): n straight pieces of wire
    (2 x 2 mm) round a circle of radius 8 mm in the x = 0 plane (so the loop's opening faces along x), its middle at
    the basket's top + 2 mm + 8 mm."""
    zc = BASKET_H + LOOP_GAP + LOOP_R; h = LOOP_W / 2; out = []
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


def add_task(A, spec):
    """The teapot (static), the saucer (static), the infuser (a rigid body)."""
    t = spec["teapot"]; cx, cy = t["center_xy"]; PT = ROOT + "/Teapot"
    A.xform(PT, (cx, cy, BT), 0.0)
    china = A.mat("TeapotChina", (.93, .92, .88), .22); blue = A.mat("TeapotBlue", (.18, .30, .58), .3)
    inside = A.mat("TeapotInside", (.86, .84, .78), .3); tea = A.mat("TeaDark", (.30, .16, .05), .1, opacity=0.55)
    pm = A.pmat("teapot_china", .45, .4)
    ri = POT_R - POT_T; ni, no = NECK_R, NECK_R + POT_T
    shoulder = []
    for k in range(5):
        u = k / 4.0
        shoulder.append((ri + (ni - ri) * u, POT_R + (no - POT_R) * u, POT_WALL_H + (NECK_Z0 - POT_WALL_H) * u))
    _hull(A, PT + "/FloorCol", _prism(_poly(POT_R, 32), 0.0, POT_FLOOR), pm=pm)
    _shell(A, PT + "/WallCol", [(ri, POT_R, POT_FLOOR), (ri, POT_R, POT_WALL_H)], 32, pm=pm)
    _shell(A, PT + "/ShoulderCol", shoulder, 32, pm=pm)
    _shell(A, PT + "/NeckCol", [(ni, no, NECK_Z0), (ni, no, RIM_Z)], 24, pm=pm)
    _hull(A, PT + "/Floor", _prism(_poly(POT_R, 64), 0.0, POT_FLOOR), inside)
    _shell(A, PT + "/Wall", [(ri, POT_R, POT_FLOOR), (ri, POT_R, POT_WALL_H)], 64, look=china)
    _shell(A, PT + "/Shoulder", shoulder, 64, look=china)
    _shell(A, PT + "/Neck", [(ni, no, NECK_Z0), (ni, no, RIM_Z - 0.003)], 48, look=china)
    _shell(A, PT + "/Rim", [(ni, no, RIM_Z - 0.003), (ni, no, RIM_Z)], 48, look=blue)
    _shell(A, PT + "/Band", [(POT_R - 0.0005, POT_R + 0.0006, 0.060), (POT_R - 0.0005, POT_R + 0.0006, 0.072)], 64, look=blue)
    A.prism(PT + "/Tea", (0.0, 0.0, POT_FLOOR + 0.006), ri - 0.001, 0.010, tea, 48)
    # spout and handle (visual), toward +x+y and -x-y, away from the robot's side
    for k in range(5):
        u = k / 4.0; r = 0.016 - 0.007 * u; d = POT_R - 0.004 + 0.070 * u; z = 0.050 + 0.070 * u
        A.prism(PT + f"/Spout{k}", (d * 0.6, d * 0.8, z), r, 0.022, china, 20)
    for k in range(7):
        a = math.pi * (0.5 + k / 6.0); d = POT_R + 0.010 + 0.030 * math.sin(math.pi * k / 6.0)
        A.prism(PT + f"/Handle{k}", (-d * 0.6, -d * 0.8, 0.075 + 0.040 * math.cos(math.pi * k / 6.0)), 0.007, 0.016, china, 16)
    # the teapot's lid, set aside on the counter (visual)
    A.prism(PT + "/LidAside", (0.0, -0.14, 0.006), 0.042, 0.012, china, 48, r_top=0.030)
    A.prism(PT + "/LidKnob", (0.0, -0.14, 0.018), 0.008, 0.012, blue, 20)
    # the saucer: static
    s = spec["saucer"]; sx, sy = s["center_xy"]; PD = ROOT + "/Saucer"
    A.xform(PD, (sx, sy, BT), 0.0)
    pm_s = A.pmat("saucer_china", .45, .4)
    _hull(A, PD + "/FloorCol", _prism(_poly(SAUCER_R, 32), 0.0, SAUCER_T), pm=pm_s)
    _hull(A, PD + "/Floor", _prism(_poly(SAUCER_R, 48), 0.0, SAUCER_T), china)
    _shell(A, PD + "/RimCol", [(SAUCER_R - 0.004, SAUCER_R, SAUCER_T), (SAUCER_R + 0.006, SAUCER_R + 0.010, SAUCER_RIM)], 32, pm=pm_s)
    _shell(A, PD + "/Rim", [(SAUCER_R - 0.004, SAUCER_R, SAUCER_T), (SAUCER_R + 0.006, SAUCER_R + 0.010, SAUCER_RIM)], 48, look=china)
    _shell(A, PD + "/RimBand", [(SAUCER_R + 0.0062, SAUCER_R + 0.0102, SAUCER_RIM - 0.0006), (SAUCER_R + 0.0062, SAUCER_R + 0.0102, SAUCER_RIM + 0.0002)], 48, look=blue)
    # the infuser: a rigid body, its frame at its basket's bottom middle, turned so that its loop's opening faces its x
    f = spec["infuser"]; PI = PARTS["infuser"]
    ip = S._rigid(A, PI, tuple(float(v) for v in f["pos"]), float(f["yaw_deg"]), INF_MASS)
    UsdPhysics.MassAPI(ip).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, 0.016))
    UsdPhysics.MassAPI(ip).CreateDiagonalInertiaAttr(Gf.Vec3f(1.4e-5, 1.4e-5, 1.2e-5))
    steel = A.mat("InfuserSteel", (.80, .81, .83), .2, .95); mesh = A.mat("InfuserMesh", (.55, .56, .58), .45, .8, opacity=0.75)
    pm_i = A.pmat("infuser_steel", INF_MU, INF_MU - 0.05)
    _hull(A, PI + "/BasketCol", _prism(_poly(BASKET_R, 24), 0.0, BASKET_H), pm=pm_i)
    _hull(A, PI + "/StemCol", _prism(_poly(0.0025, 8), BASKET_H - 0.0005, BASKET_H + LOOP_GAP + 0.0005), pm=pm_i)
    A.prism(PI + "/Basket", (0.0, 0.0, BASKET_H / 2), BASKET_R - 0.0004, BASKET_H - 0.002, mesh, 48)
    A.prism(PI + "/Base", (0.0, 0.0, 0.0008), BASKET_R, 0.0016, steel, 48)
    A.prism(PI + "/Brim", (0.0, 0.0, BASKET_H - 0.0012), BASKET_R + 0.0008, 0.0024, steel, 48)
    A.prism(PI + "/Stem", (0.0, 0.0, BASKET_H + LOOP_GAP / 2), 0.0025, LOOP_GAP + 0.001, steel, 12)
    for k, pts in enumerate(loop_pieces()):
        _hull(A, PI + f"/LoopCol{k:02d}", pts, pm=pm_i, offset=0.0003)
        _hull(A, PI + f"/Loop{k:02d}", pts, steel)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PI)).CreateAngularDampingAttr(0.8)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PI)).CreateLinearDampingAttr(0.3)
    return {"teapot": PT, "saucer": PD, "infuser": PI}


def _quat_z(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))


def post_build(H, spec):
    """Declared mechanism: the wet leaves, a fixed joint world -> infuser at its pose (breakForce = the hidden stick,
    breakTorque = the stick x 30 mm)."""
    stage = H["stage"]; f = spec["infuser"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, STICK_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["infuser"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in f["pos"]])); k.CreateLocalRot0Attr().Set(_quat_z(f["yaw_deg"]))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(f["stick_N"])); k.CreateBreakTorqueAttr(float(f["stick_N"]) * 0.030)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"leaves": STICK_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.),
             ("PotLamp", (0.55, 0.0, 1.50), (0.25, 0.25), 260., 5000.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Teapot" in p: return "teapot"
    if "/Saucer" in p: return "saucer"
    if "/Bench/" in p: return "counter"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def inf_geom(spec, st):
    """The infuser: its basket's bottom middle (pos), its tilt (deg), its loop's middle and the loop's axis (the
    direction its opening faces, world), its basket's bottom above the pot's rim and above the saucer (m), its middle's
    distance from the saucer's centre (m), whether it is inside the teapot, its lowest point (z)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    loop = c + R @ np.array([0.0, 0.0, BASKET_H + LOOP_GAP + LOOP_R])
    mid = c + R @ np.array([0.0, 0.0, BASKET_H / 2])
    t = spec["teapot"]; s = spec["saucer"]
    rim = [c + R @ np.array([BASKET_R * math.cos(a), BASKET_R * math.sin(a), 0.0]) for a in np.linspace(0, 2 * math.pi, 12, endpoint=False)]
    low = float(min(p[2] for p in rim))
    inside = bool(math.hypot(mid[0] - t["center_xy"][0], mid[1] - t["center_xy"][1]) < POT_R and mid[2] < t["rim_z"])
    return {"pos": c, "tilt": tilt, "loop": loop, "axis": R[:, 0], "above_rim": float(low - t["rim_z"]),
            "above_saucer": float(low - s["top_z"]), "saucer_r": float(math.hypot(mid[0] - s["center_xy"][0], mid[1] - s["center_xy"][1])),
            "inside": inside, "low": low}


def extra_state(env):
    """30 Hz: inf_free (latched: it rose 3 mm off the pot's bottom), inf_out (latched: its basket's bottom rose above the
    rim), inf_inside, inf_saucer_r_mm (its middle from the saucer's centre), inf_above_saucer_mm (its lowest point above
    the saucer's floor), inf_tilt_deg, inf_low_z. Events: infuser_free, infuser_out, infuser_on_saucer."""
    st = getattr(env, "_tf", None)
    if st is None:
        st = env._tf = {"free": False, "out": False, "on": False}
    g = inf_geom(env.spec, env.part_state("infuser"))
    if not st["free"] and g["low"] > env.spec["teapot"]["floor_z"] + 0.003:
        st["free"] = True
        env.event("infuser_free", label="the infuser is off the pot's bottom")
    if not st["out"] and g["above_rim"] > 0.0:
        st["out"] = True
        env.event("infuser_out", label="the infuser is out of the teapot")
    on = g["saucer_r"] * 1000 <= ON_TOL["r_mm"] and g["above_saucer"] * 1000 <= ON_TOL["up_mm"] and g["tilt"] <= ON_TOL["tilt_deg"]
    if not st["on"] and on:
        st["on"] = True
        env.event("infuser_on_saucer", label="the infuser stands on the saucer")
    return {"inf_free": bool(st["free"]), "inf_out": bool(st["out"]), "inf_inside": g["inside"],
            "inf_saucer_r_mm": round(1000 * g["saucer_r"], 2), "inf_above_saucer_mm": round(1000 * g["above_saucer"], 2),
            "inf_tilt_deg": round(g["tilt"], 2), "inf_low_z": round(g["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the wet leaves are a fixed joint world -> infuser, breakForce = the hidden stick, breakTorque = the stick x "
                    "30 mm; nothing changes it at run time. The teapot and the saucer are static; the tea is visual. No pose "
                    "writes to parts."}


def hud(env):
    try:
        g = inf_geom(env.spec, env.part_state("infuser"))
        where = "in the teapot" if g["inside"] else f"{1000 * g['saucer_r']:.0f} mm from the saucer's centre"
        return f"Measured: infuser {where} · {1000 * g['above_rim']:+.0f} mm above the rim · tilt {g['tilt']:.0f}°"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("infuser"); g = inf_geom(sp, st)
    objs = {"infuser": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                        "loop_center_xyz": np.round(g["loop"], 5).tolist(), "loop_axis_xyz": np.round(g["axis"], 4).tolist(),
                        "loop_wire_mid_r_m": LOOP_R, "loop_wire_m": LOOP_W, "basket_r_m": BASKET_R, "basket_h_m": BASKET_H,
                        "mass_kg": INF_MASS, "tilt_deg": round(g["tilt"], 2), "bottom_above_rim_m": round(g["above_rim"], 5),
                        "bottom_above_saucer_m": round(g["above_saucer"], 5), "inside_teapot": g["inside"],
                        "note": "pos = its basket's bottom middle; its loop stands upright on the basket's top (its middle 45 mm "
                                "above the bottom), its opening facing along loop_axis_xyz (14 mm across inside); stuck to the "
                                "pot's bottom by the wet leaves until pulled harder than they hold (not reported)"}}
    t = sp["teapot"]; s = sp["saucer"]
    fx = {"teapot": {"center_xy": t["center_xy"], "rim_z": t["rim_z"], "opening_r_m": NECK_R, "neck_z0": round(BT + NECK_Z0, 5),
                     "inner_r_m": POT_R - POT_T, "floor_z": t["floor_z"], "body_r_m": POT_R},
          "saucer": {"center_xy": s["center_xy"], "r_m": SAUCER_R, "top_z": s["top_z"]},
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
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "teapot_top": ((0.53, 0.02, BT + 0.55), (0.50, 0.08, BT + 0.05), 24.0),     # down through the opening
        "saucer": ((0.55, -0.45, BT + 0.35), (0.42, -0.20, BT + 0.01), 26.0),
    }
