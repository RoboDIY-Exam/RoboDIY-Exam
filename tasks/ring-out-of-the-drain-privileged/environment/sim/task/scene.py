"""Scene module of the RoboDIY Exam task ring-out-of-the-drain.

A ring fell down the washbasin's drain. Get it out and put it in the ring dish.

A bathroom. On the vanity, in front of the robot, stands a white vessel basin on a short pedestal: a bowl 380 mm
across, its flat floor 120 mm above the vanity top, its drain in the middle, open (the plug is out): a pipe 40 mm
across inside, going 95 mm down to a strainer. On the strainer lies a gold ring (21 mm across, 17 mm inside, 4 mm wide
band, 8 g), within 2 mm of the drain's axis, 90 mm below the drain's top; hair caught on it holds it there (hidden:
0.5-1.5 N). The hand (63 x 200 mm) does not go into the drain, the bowl keeps it above the basin's floor and the
stock fingers reach only 47 mm below it. A small ring dish stands on the vanity beside the basin.

Coordinates: metres, Z up; vanity top z = 0.80, robot base on a riser plate at z = 0.812. Everything the ring and the
tools can touch is a real PhysX collider (the vanity top; the basin: its floor round the drain, a ring of wall sectors;
the drain: a ring of pipe sectors and the strainer, all static; the ring: twelve sectors of its band, a rigid body;
the dish: its floor and a ring of rim sectors, static); the bathroom around, the tap and the pedestal are visual.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the hair, a fixed joint world -> ring at its pose,
breakForce = the hidden hold, breakTorque = the hold x 20 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "ring-out-of-the-drain"
TITLE = "Ring out of the drain"
GOAL = "A ring fell down the washbasin's drain. Get it out and put it in the ring dish."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 109000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the hair on the ring = declared joint (its hold hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the hair holds the ring."
BENCH_Z = 0.80                                # vanity top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.00, -0.85, 1.45), (0.48, 0.0, 0.92), 28.0)
PIP_OFF = (0.10, -0.12, 0.10)
PIP_FOCAL = 45.0
PARTS = {"ring": ROOT + "/Ring"}
SEALABLE = {"ring": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HAIR_J = ROOT + "/Mech/Hair"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.02          # vanity top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.72
FLOOR_Z = 0.120                               # the basin's floor above the vanity top
BASIN_FLAT, BASIN_R, BASIN_H, BASIN_T = 0.070, 0.190, 0.120, 0.008   # its flat floor's radius, its rim's (inner) radius, the rim above the floor, its wall
DRAIN_R, DRAIN_T, DRAIN_D = 0.020, 0.003, 0.095   # the drain: inner radius, wall, depth to the strainer's underside
STRAINER_T = 0.004
RING_RO, RING_RI, RING_H = 0.0105, 0.0085, 0.004  # the ring: outer and inner radius, its band's width (lying flat: its height)
RING_MASS, RING_MU = 0.008, 0.40
HOLD = (0.5, 1.5)                             # the hair's hold (N; hidden)
DISH_R, DISH_RIM, DISH_T = 0.045, 0.015, 0.004
ON_TOL = {"r_mm": 40.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.52 + j(0.012), 0.10 + j(0.015)                   # the basin (its drain's axis)
    rx, ry = j(0.002), j(0.002)                                 # the ring off the drain's axis
    ryaw = float(rng.uniform(0.0, 360.0))
    dx, dy = 0.42 + j(0.012), -0.24 + j(0.015)                  # the ring dish
    hold = float(rng.uniform(*HOLD))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + FLOOR_Z
    strainer = top - DRAIN_D + STRAINER_T
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(BT + FLOOR_Z + BASIN_H + 0.06, 5),
        "counter": {"top_z": BT, "x": [COUNTER_X0, COUNTER_X1], "y": [COUNTER_Y0, COUNTER_Y1]},
        "basin": {"center_xy": r5([bx, by]), "floor_z": round(top, 5), "rim_z": round(top + BASIN_H, 5), "rim_r": BASIN_R,
                  "flat_r": BASIN_FLAT},
        "drain": {"axis_xy": r5([bx, by]), "top_z": round(top, 5), "r": DRAIN_R, "strainer_z": round(strainer, 5)},
        "ring": {"pos": r5([bx + rx, by + ry, strainer]), "yaw_deg": round(ryaw, 3), "hold_N": round(hold, 3)},
        "dish": {"center_xy": r5([dx, dy]), "r": DISH_R, "top_z": round(BT + DISH_T, 5), "rim_z": round(BT + DISH_RIM, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["ring.hold_N (how hard the hair holds the ring to the strainer)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 1.00], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only bathroom: tiled floor and walls, a mirror and a towel bar over the vanity, a shower screen, a towel,
    a soap dispenser and a cup. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("BathFloorTiles", (.55, .56, .58), .45), .001, 3.0)
    XW = COUNTER_X1 + 0.06
    A.box(P + "/BackWall", (XW + 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("BathWallTiles", (.86, .89, .90), .3), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), A.mat("BathWall2", (.80, .84, .86), .4), .002, 3.0)
    for k in range(9):                                       # tile grout lines on the back wall (visual)
        A.box(P + f"/Grout{k}", (XW - 0.002, 0.0, BT + 0.10 + 0.15 * k), (0.002, 6.0, 0.003), A.mat("Grout", (.70, .72, .72), .6), .0005)
    A.box(P + "/Mirror", (XW - 0.008, 0.12, BT + 0.75), (0.01, 0.70, 0.60), A.mat("MirrorGlass", (.80, .85, .88), .02, 1.0), .002)
    A.box(P + "/MirrorFrame", (XW - 0.004, 0.12, BT + 0.75), (0.006, 0.74, 0.64), A.mat("MirrorFrame", (.20, .20, .22), .4, .5), .002)
    A.box(P + "/TowelBar", (XW - 0.05, 0.62, BT + 0.45), (0.02, 0.40, 0.02), A.mat("Chrome", (.85, .86, .88), .1, 1.0), .002)
    A.box(P + "/Towel", (XW - 0.06, 0.62, BT + 0.32), (0.03, 0.36, 0.28), A.mat("TowelBlue", (.25, .45, .70), .9), .006)
    A.box(P + "/ShowerScreen", (0.2, 1.50, 1.1), (1.2, 0.01, 2.0), A.mat("ShowerGlass", (.80, .88, .90), .05, opacity=0.25), .002)
    A.prism(P + "/Soap", (0.80, 0.50, BT + 0.08), 0.035, 0.16, A.mat("SoapGreen", (.35, .62, .45), .3), 24)
    A.prism(P + "/Cup", (0.66, 0.52, BT + 0.05), 0.035, 0.10, A.mat("CupWhite", (.93, .93, .92), .3), 24)
    lamp = A.mat("BathLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.0, 8.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.0, 0.20, 0.04), lamp, .002)
    return info


def add_counter(A, spec):
    """The vanity: a 40 mm stone top (collider) on white cabinets, the robot's riser plate."""
    top = A.mat("VanityStone", (.78, .77, .74), .3)
    front = A.mat("VanityFronts", (.92, .92, .90), .45)
    x0, x1, y0, y1 = COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("vanity", .6, .55))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), front, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"counter_top_z": BT}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BathFloorTiles", (.55, .56, .58), .45), .001, 1.0)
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


def ring_pieces(n=12):
    """The ring's pieces in its own frame (origin at its band's bottom middle, z up): n sectors of a band 21 mm across,
    17 mm inside, 4 mm wide (lying flat: 4 mm tall)."""
    c = 1.0 / math.cos(math.pi / n); out = []
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        out.append([[r * math.cos(a), r * math.sin(a), z] for a in (a0, a1) for r in (RING_RI * c, RING_RO) for z in (0.0, RING_H)])
    return out


def add_task(A, spec):
    """The basin and its drain (static), the ring dish (static), the ring (a rigid body)."""
    b = spec["basin"]; bx, by = b["center_xy"]; PB = ROOT + "/Basin"
    A.xform(PB, (bx, by, BT), 0.0)
    china = A.mat("BasinChina", (.96, .96, .95), .18); chrome = A.mat("DrainChrome", (.86, .87, .89), .1, 1.0)
    dark = A.mat("DrainDark", (.08, .08, .09), .6); pm = A.pmat("basin_china", .4, .35)
    fz = FLOOR_Z
    # the bowl: its floor round the drain (a ring of sectors) and its sloped wall (inside: 45 deg from the flat floor's edge)
    _shell(A, PB + "/FloorCol", [(DRAIN_R + DRAIN_T, BASIN_FLAT, fz - 0.010), (DRAIN_R + DRAIN_T, BASIN_FLAT, fz)], 24, pm=pm)
    wall = []
    for k in range(5):
        u = k / 4.0; ri = BASIN_FLAT + (BASIN_R - BASIN_FLAT) * u; z = fz + BASIN_H * u
        wall.append((ri, ri + BASIN_T * 1.4, z))
    _shell(A, PB + "/WallCol", [(BASIN_FLAT - 0.001, BASIN_FLAT + 0.002, fz - 0.010)] + wall, 32, pm=pm)
    _shell(A, PB + "/Floor", [(DRAIN_R + DRAIN_T, BASIN_FLAT + 0.001, fz - 0.010), (DRAIN_R + DRAIN_T, BASIN_FLAT + 0.001, fz)], 64, look=china)
    _shell(A, PB + "/Wall", [(BASIN_FLAT - 0.001, BASIN_FLAT + 0.002, fz - 0.010)] + wall, 64, look=china)
    _shell(A, PB + "/Lip", [(BASIN_R, BASIN_R + BASIN_T * 1.4, fz + BASIN_H), (BASIN_R + 0.002, BASIN_R + BASIN_T * 1.4 - 0.001, fz + BASIN_H + 0.004)], 64, look=china)
    A.prism(PB + "/Pedestal", (0.0, 0.0, (fz - 0.010) / 2), 0.085, fz - 0.010, china, 48, r_top=0.075)
    # the drain: a pipe (a ring of sectors) down to the strainer (a disc), a chrome flange round its top
    _shell(A, PB + "/DrainCol", [(DRAIN_R, DRAIN_R + DRAIN_T, fz - DRAIN_D), (DRAIN_R, DRAIN_R + DRAIN_T, fz)], 24, pm=A.pmat("drain_chrome", .35, .3))
    _shell(A, PB + "/Drain", [(DRAIN_R, DRAIN_R + DRAIN_T, fz - DRAIN_D), (DRAIN_R, DRAIN_R + DRAIN_T, fz - 0.002)], 48, look=dark)
    _shell(A, PB + "/DrainFlange", [(DRAIN_R, DRAIN_R + 0.010, fz - 0.002), (DRAIN_R, DRAIN_R + 0.008, fz + 0.0015)], 48, look=chrome)
    _hull(A, PB + "/StrainerCol", _prism(_poly(DRAIN_R + 0.001, 24), fz - DRAIN_D, fz - DRAIN_D + STRAINER_T), pm=A.pmat("drain_chrome", .35, .3))
    _hull(A, PB + "/Strainer", _prism(_poly(DRAIN_R, 48), fz - DRAIN_D, fz - DRAIN_D + STRAINER_T), chrome)
    for k in range(8):                                     # the strainer's slots (visual)
        a = math.pi * k / 4; ca, sa = math.cos(a), math.sin(a)
        sl = [[ca * x - sa * y, sa * x + ca * y] for x, y in ((0.006, -0.0012), (0.017, -0.0012), (0.017, 0.0012), (0.006, 0.0012))]
        _hull(A, PB + f"/Slot{k}", _prism(sl, fz - DRAIN_D + STRAINER_T, fz - DRAIN_D + STRAINER_T + 0.0002), dark)
    # the tap behind the basin (visual)
    A.prism(PB + "/TapBase", (0.25, 0.0, 0.03), 0.025, 0.06, chrome, 24)
    A.prism(PB + "/TapColumn", (0.25, 0.0, 0.17), 0.015, 0.22, chrome, 24)
    A.box(PB + "/TapSpout", (0.17, 0.0, 0.27), (0.16, 0.024, 0.024), chrome, .008)
    # the ring dish: static
    d = spec["dish"]; dx, dy = d["center_xy"]; PD = ROOT + "/Dish"
    A.xform(PD, (dx, dy, BT), 0.0)
    pm_d = A.pmat("dish_china", .45, .4); dish = A.mat("DishPink", (.92, .80, .80), .25)
    _hull(A, PD + "/FloorCol", _prism(_poly(DISH_R, 32), 0.0, DISH_T), pm=pm_d)
    _hull(A, PD + "/Floor", _prism(_poly(DISH_R, 48), 0.0, DISH_T), dish)
    _shell(A, PD + "/RimCol", [(DISH_R - 0.003, DISH_R, DISH_T), (DISH_R + 0.004, DISH_R + 0.007, DISH_RIM)], 32, pm=pm_d)
    _shell(A, PD + "/Rim", [(DISH_R - 0.003, DISH_R, DISH_T), (DISH_R + 0.004, DISH_R + 0.007, DISH_RIM)], 48, look=dish)
    # the ring: a rigid body, its frame at its band's bottom middle
    r = spec["ring"]; PR = PARTS["ring"]
    rp = S._rigid(A, PR, tuple(float(v) for v in r["pos"]), float(r["yaw_deg"]), RING_MASS)
    UsdPhysics.MassAPI(rp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, RING_H / 2))
    ii = RING_MASS * (RING_RO ** 2 + RING_RI ** 2) / 4
    UsdPhysics.MassAPI(rp).CreateDiagonalInertiaAttr(Gf.Vec3f(ii * 4, ii * 4, ii * 8))
    gold = A.mat("RingGold", (.95, .72, .30), .18, 1.0); pm_r = A.pmat("ring_gold", RING_MU, RING_MU - 0.05)
    for k, pts in enumerate(ring_pieces()):
        _hull(A, PR + f"/Col{k:02d}", pts, pm=pm_r, offset=0.0003)
    _shell(A, PR + "/Band", [(RING_RI, RING_RO, 0.0), (RING_RI, RING_RO, RING_H)], 48, look=gold)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PR)).CreateAngularDampingAttr(0.8)
    return {"basin": PB, "dish": PD, "ring": PR}


def _quat_z(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))


def post_build(H, spec):
    """Declared mechanism: the hair, a fixed joint world -> ring at its pose (breakForce = the hidden hold, breakTorque =
    the hold x 20 mm)."""
    stage = H["stage"]; r = spec["ring"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, HAIR_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["ring"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in r["pos"]])); k.CreateLocalRot0Attr().Set(_quat_z(r["yaw_deg"]))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(r["hold_N"])); k.CreateBreakTorqueAttr(float(r["hold_N"]) * 0.020)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"hair": HAIR_J}


def add_lights(A, spec):
    rects = [("BathA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1500., 5200.), ("BathB", (1.0, 0.3, 2.9), (1.2, 0.3), 1300., 5200.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5600.), ("MirrorLight", (0.95, 0.12, 1.75), (0.6, 0.08), 380., 4800.),
             ("DrainLamp", (0.52, 0.05, 1.50), (0.20, 0.20), 300., 5000.)]
    return S.add_rect_lights(A, rects, (0.50, 0.05, 0.95), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Basin/Drain" in p or "/Basin/Strainer" in p: return "drain"
    if "/Basin" in p: return "basin"
    if "/Dish" in p: return "dish"
    if "/Bench/" in p: return "vanity"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def ring_geom(spec, st):
    """The ring: its middle (world), its tilt (deg), its middle's distance from the drain's axis and from the dish's
    centre (m), its lowest point above the strainer and above the dish's floor (m), in the drain or in the dish."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    mid = c + R @ np.array([0.0, 0.0, RING_H / 2])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(float(R[2, 2]))))))
    pts = [c + R @ np.array([RING_RO * math.cos(a), RING_RO * math.sin(a), z]) for a in np.linspace(0, 2 * math.pi, 12, endpoint=False) for z in (0.0, RING_H)]
    low = float(min(p[2] for p in pts))
    dr = spec["drain"]; d = spec["dish"]
    off = float(math.hypot(mid[0] - dr["axis_xy"][0], mid[1] - dr["axis_xy"][1]))
    dish_r = float(math.hypot(mid[0] - d["center_xy"][0], mid[1] - d["center_xy"][1]))
    in_drain = bool(off < DRAIN_R + 0.002 and mid[2] < dr["top_z"])
    in_dish = bool(dish_r * 1000 <= ON_TOL["r_mm"] and low >= d["top_z"] - 0.001 and mid[2] < d["rim_z"] + 0.004)
    return {"mid": mid, "tilt": tilt, "off": off, "dish_r": dish_r, "above_strainer": float(low - dr["strainer_z"]),
            "above_dish": float(low - d["top_z"]), "in_drain": in_drain, "in_dish": in_dish, "low": low}


def extra_state(env):
    """30 Hz: ring_free (latched: it rose 3 mm off the strainer), ring_out (latched: its lowest point rose above the
    drain's top), ring_in_drain, ring_in_dish, ring_dish_r_mm (its middle from the dish's centre), ring_above_dish_mm,
    ring_tilt_deg, ring_low_z. Events: ring_free, ring_out, ring_in_dish."""
    st = getattr(env, "_rg", None)
    if st is None:
        st = env._rg = {"free": False, "out": False, "dish": False}
    g = ring_geom(env.spec, env.part_state("ring"))
    if not st["free"] and g["above_strainer"] > 0.003:
        st["free"] = True
        env.event("ring_free", label="the ring is off the strainer")
    if not st["out"] and g["low"] > env.spec["drain"]["top_z"]:
        st["out"] = True
        env.event("ring_out", label="the ring is out of the drain")
    if not st["dish"] and g["in_dish"]:
        st["dish"] = True
        env.event("ring_in_dish", label="the ring is in the dish")
    return {"ring_free": bool(st["free"]), "ring_out": bool(st["out"]), "ring_in_drain": g["in_drain"], "ring_in_dish": g["in_dish"],
            "ring_dish_r_mm": round(1000 * g["dish_r"], 2), "ring_above_dish_mm": round(1000 * g["above_dish"], 2),
            "ring_tilt_deg": round(g["tilt"], 2), "ring_low_z": round(g["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the hair is a fixed joint world -> ring, breakForce = the hidden hold, breakTorque = the hold x 20 mm; "
                    "nothing changes it at run time. The basin, its drain and the dish are static. No pose writes to parts."}


def hud(env):
    try:
        g = ring_geom(env.spec, env.part_state("ring"))
        where = "in the drain" if g["in_drain"] else ("in the dish" if g["in_dish"] else f"{1000 * g['dish_r']:.0f} mm from the dish")
        return f"Measured: ring {where} · {1000 * (g['low'] - env.spec['drain']['top_z']):+.0f} mm from the drain's top"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("ring"); g = ring_geom(sp, st)
    objs = {"ring": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                     "middle_xyz": np.round(g["mid"], 5).tolist(), "outer_r_m": RING_RO, "inner_r_m": RING_RI, "band_m": RING_H,
                     "mass_kg": RING_MASS, "tilt_deg": round(g["tilt"], 2), "lowest_above_strainer_m": round(g["above_strainer"], 5),
                     "lowest_above_dish_m": round(g["above_dish"], 5), "in_drain": g["in_drain"], "in_dish": g["in_dish"],
                     "note": "pos = its band's bottom middle (lying flat); held to the strainer by hair until pulled harder than "
                             "the hair holds (not reported)"}}
    b = sp["basin"]; dr = sp["drain"]; d = sp["dish"]
    fx = {"basin": {"center_xy": b["center_xy"], "floor_z": b["floor_z"], "rim_z": b["rim_z"], "rim_r_m": BASIN_R,
                    "flat_floor_r_m": BASIN_FLAT, "wall": "45 deg from the flat floor's edge up to the rim"},
          "drain": {"axis_xy": dr["axis_xy"], "top_z": dr["top_z"], "r_m": DRAIN_R, "strainer_z": dr["strainer_z"]},
          "dish": {"center_xy": d["center_xy"], "r_m": DISH_R, "top_z": d["top_z"], "rim_z": d["rim_z"]},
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
    """The bathroom's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "drain_top": ((0.53, 0.09, BT + 0.55), (0.52, 0.10, BT + 0.03), 22.0),       # straight down the drain
        "dish": ((0.55, -0.45, BT + 0.30), (0.42, -0.24, BT + 0.01), 26.0),
    }
