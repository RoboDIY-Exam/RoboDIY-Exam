"""Scene module of the RoboDIY Exam task sheet-onto-the-press-pins.

Take the top sheet off the stack and lay it on the press's die, its two holes over the die's two locating pins.

A maintenance bay in a warehouse (the bay and the fitter's bench of the gear task). On the bench, toward the right
(-y), a stacking fixture: a steel pallet plate with four angle guides at its corners, holding a stack of blank steel
aluminium sheets (220 x 150 x 1.5 mm, 134 g each, two holes 8.5 mm across on the long centre line, 170 mm apart). The guides
stand 16 mm above the top sheet, 2 mm clear of its edges: it cannot be slid off, only lifted. An oil film sticks the
top sheet to the one under it (hidden: 4-6 N). On the left (+y) a press's die (static, 250 x 170 x 30 mm) with two
locating pins (6 mm across, 12 mm tall, their tips coned) 170 mm apart, under the press's frame and ram (high above).

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the sheet
can touch is a real PhysX collider (the bench, the pallet, the stack below the top sheet, the guides, the die, its pins:
static; the top sheet: a rigid body, its holes real, square in its colliders); the press's frame, the ram and the bay are visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the oil film, a fixed joint world -> top sheet at its pose,
breakForce = the hidden stick, breakTorque = the stick x 50 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "sheet-onto-the-press-pins"
TITLE = "Sheet onto the press pins"
GOAL = "Take the top sheet off the stack and lay it on the press's die, its two holes over the die's two locating pins."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 99000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · oil film = declared joint (its stick hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the oil film sticks the top sheet."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.35, -0.80, 1.50), (0.46, -0.01, 0.86), 30.0)
PIP_OFF = (0.12, -0.16, 0.12)
PIP_FOCAL = 40.0
PARTS = {"sheet": ROOT + "/Sheet"}
SEALABLE = {"sheet": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
STICK_J = ROOT + "/Mech/OilFilm"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

SHEET = (0.220, 0.150, 0.0015)                # a sheet: x (long), y, thick
HOLE_R, HOLE_X = 0.00425, 0.085               # its holes: radius, along its long centre line at +-
SHEET_MASS, SHEET_MU = 0.134, 0.30            # oiled aluminium
PALLET = (0.280, 0.210, 0.020)                # the stacking fixture's plate
STACK_H = 0.012                               # the sheets under the top one
GUIDE = (0.030, 0.003, 0.030)                 # an angle guide: leg length, thick, tall above the pallet
CLEAR = 0.002                                 # the guides clear the sheets' edges by
DIE = (0.250, 0.170, 0.030)                   # the press's die
PIN_R, PIN_H, PIN_TIP = 0.0030, 0.012, 0.004  # a locating pin: radius, tall above the die, its coned tip (to r 1 mm)
STICK = (4.0, 6.0)                            # the oil film's stick (N; hidden)
ON_TOL = {"z_mm": 0.5, "tilt_deg": 1.0, "hole_mm": 1.25}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    px, py, pyaw = 0.44 + j(0.012), -0.24 + j(0.012), j(4.0)            # the stacking fixture
    dx, dy, dyaw = 0.48 + j(0.012), 0.24 + j(0.012), j(6.0)             # the die
    sjx, sjy = j(CLEAR * 0.8), j(CLEAR * 0.8)                           # the top sheet's play in the guides
    stick = float(rng.uniform(*STICK))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + PALLET[2] + STACK_H                                       # the top sheet's underside
    sx, sy = _rot(pyaw, sjx, sjy)
    pins = [list(map(float, (dx + _rot(dyaw, s * HOLE_X, 0.0)[0], dy + _rot(dyaw, s * HOLE_X, 0.0)[1]))) for s in (-1, 1)]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(BT + DIE[2] + PIN_H + 0.06, 5),
        "fixture": {"center_xy": r5([px, py]), "yaw_deg": round(pyaw, 4), "pallet_top_z": round(BT + PALLET[2], 5),
                    "stack_top_z": round(top, 5), "guide_top_z": round(BT + PALLET[2] + GUIDE[2], 5)},
        "sheet": {"pos": r5([px + sx, py + sy, top + SHEET[2] / 2]), "yaw_deg": round(pyaw, 4), "stick_N": round(stick, 3)},
        "die": {"center_xy": r5([dx, dy]), "yaw_deg": round(dyaw, 4), "top_z": round(BT + DIE[2], 5), "pins_xy": [r5(p) for p in pins]},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["sheet.stick_N (how hard the oil film sticks the top sheet to the stack)"],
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
def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _rect(cx, cy, z0, z1, sx, sy, yaw, ox=0.0, oy=0.0):
    """A box sx by sy, z0..z1, its middle at (ox, oy) in a frame at (cx, cy) turned yaw deg."""
    pts = []
    for z in (z0, z1):
        for ux, uy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            dx, dy = _rot(yaw, ox + ux * sx / 2, oy + uy * sy / 2)
            pts.append([cx + dx, cy + dy, z])
    return pts


def _square_ring(cx, cy, r, half, z0, z1, n=16):
    """n convex pieces filling a square (half-size half) round a hole of radius r, all about (cx, cy) (local)."""
    out = []
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        pts2 = [(r * math.cos(a0), r * math.sin(a0)), (r * math.cos(a1), r * math.sin(a1))]
        for a in (a0, a1):
            c, s = math.cos(a), math.sin(a); t = half / max(abs(c), abs(s))
            pts2.append((t * c, t * s))
        for cxn, cyn in ((half, half), (-half, half), (-half, -half), (half, -half)):
            ac = math.atan2(cyn, cxn) % (2 * math.pi)
            if a0 < ac < a1:
                pts2.append((cxn, cyn))
        out.append([[cx + x, cy + y, z] for x, y in pts2 for z in (z0, z1)])
    return out


def _sheet_cols(A, path, pm):
    """The sheet's colliders in its own frame (its middle): seven boxes round two square holes 8.5 mm across (the
    holes are round in its look; a pin 6 mm across has 1.25 mm to spare either way in both)."""
    L, W, T = SHEET; h = T / 2; q = HOLE_R
    boxes = [((0.0, 0.0), (2 * (HOLE_X - q), W))]
    for s in (-1, 1):
        boxes.append(((s * (HOLE_X + q + (L / 2 - HOLE_X - q) / 2), 0.0), (L / 2 - HOLE_X - q, W)))
        for t in (-1, 1):
            boxes.append(((s * HOLE_X, t * (q + (W / 2 - q) / 2)), (2 * q, W / 2 - q)))
    for k, ((ox, oy), (sx, sy)) in enumerate(boxes):
        _hull(A, f"{path}/Col{k}", _rect(0.0, 0.0, -h, h, sx, sy, 0.0, ox, oy), pm=pm, offset=0.0002)


def add_task(A, spec):
    """The stacking fixture (pallet, the stack under the top sheet, four angle guides), the press's die with its two
    pins and the press's frame (visual), the top sheet (a rigid body)."""
    f = spec["fixture"]; fx, fy = f["center_xy"]; fyaw = f["yaw_deg"]
    steel = A.mat("FixtureSteel", (.30, .32, .34), .4, .85); oiled = A.mat("SheetOiled", (.62, .64, .66), .22, .95)
    pm = A.pmat("fixture_steel", .45, .4); pms = A.pmat("sheet_oiled", SHEET_MU, SHEET_MU - 0.05)
    P = ROOT + "/Fixture"
    _hull(A, P + "/Pallet", _rect(fx, fy, BT, BT + PALLET[2], PALLET[0], PALLET[1], fyaw), steel)
    _hull(A, P + "/PalletCol", _rect(fx, fy, BT, BT + PALLET[2], PALLET[0], PALLET[1], fyaw), pm=pm)
    z0 = BT + PALLET[2]; z1 = z0 + STACK_H
    _hull(A, P + "/Stack", _rect(fx, fy, z0, z1 - 0.0002, SHEET[0], SHEET[1], fyaw), oiled)
    for k in range(8):                                   # the stack's edges (visual lines)
        _hull(A, P + f"/StackLine{k}", _rect(fx, fy, z0 + 0.0015 * k + 0.0013, z0 + 0.0015 * k + 0.0015, SHEET[0] + 0.0004, SHEET[1] + 0.0004, fyaw),
              A.mat("StackLine", (.18, .19, .20), .5, .6))
    _hull(A, P + "/StackCol", _rect(fx, fy, z0, z1, SHEET[0], SHEET[1], fyaw), pm=pms)
    gx, gy = SHEET[0] / 2 + CLEAR, SHEET[1] / 2 + CLEAR; Lg, Tg, Hg = GUIDE
    yellow = A.mat("GuideYellow", (.85, .62, .05), .5, .3)
    for i, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        for name, (ox, oy, ax, ay) in (("X", (sx * (gx + Tg / 2) - sx * 0.0, sy * (gy - Lg / 2 + Tg), Tg, Lg)),
                                       ("Y", (sx * (gx - Lg / 2 + Tg), sy * (gy + Tg / 2), Lg, Tg))):
            pts = _rect(fx, fy, z0, z0 + Hg, ax, ay, fyaw, ox, oy)
            _hull(A, P + f"/Guide{i}{name}", pts, yellow)
            _hull(A, P + f"/Guide{i}{name}Col", pts, pm=pm)
    # the press's die and its pins
    d = spec["die"]; dx, dy = d["center_xy"]; dyaw = d["yaw_deg"]; Q = ROOT + "/Press"
    die = A.mat("DieSteel", (.46, .48, .50), .3, .9); pin = A.mat("PinSteel", (.78, .79, .80), .2, .95)
    _hull(A, Q + "/Die", _rect(dx, dy, BT, BT + DIE[2], DIE[0], DIE[1], dyaw), die)
    _hull(A, Q + "/DieCol", _rect(dx, dy, BT, BT + DIE[2], DIE[0], DIE[1], dyaw), pm=pm)
    zt = BT + DIE[2]
    for k, (px, py) in enumerate(d["pins_xy"]):
        body = [[px + PIN_R * math.cos(a), py + PIN_R * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, 24, endpoint=False)
                for z in (zt, zt + PIN_H - PIN_TIP)]
        tip = [[px + rr * math.cos(a), py + rr * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, 24, endpoint=False)
               for rr, z in ((PIN_R, zt + PIN_H - PIN_TIP), (0.001, zt + PIN_H))]
        _hull(A, Q + f"/Pin{k}", body, pin); _hull(A, Q + f"/Pin{k}Tip", tip, pin)
        _hull(A, Q + f"/Pin{k}Col", body, pm=pm); _hull(A, Q + f"/Pin{k}TipCol", tip, pm=pm)
    # the press's frame: a C-frame, its column behind the die (away from the robot), its arm over the die (visual)
    frame = A.mat("PressGreen", (.12, .30, .22), .45, .3)
    cx, cy = _rot(dyaw, 0.21, 0.0)
    A.box(Q + "/Column", (dx + cx, dy + cy, BT + 0.38), (0.10, 0.16, 0.76), frame, .008)
    A.box(Q + "/Crosshead", (dx + cx / 2, dy + cy / 2, BT + 0.73), (0.30, 0.12, 0.08), frame, .008)
    A.box(Q + "/RamArm", (dx + cx / 4, dy + cy / 4, BT + 0.68), (0.10, 0.06, 0.04), frame, .004)
    A.prism(Q + "/Ram", (dx, dy, BT + 0.62), 0.040, 0.10, A.mat("RamChrome", (.80, .81, .83), .15, .95), 32)
    # the top sheet
    s = spec["sheet"]
    body = S._rigid(A, PARTS["sheet"], tuple(float(v) for v in s["pos"]), float(s["yaw_deg"]), SHEET_MASS)
    _sheet_cols(A, PARTS["sheet"], pms)
    L, W, T = SHEET; h = T / 2
    for k, ((ox, oy), (sx, sy)) in enumerate([((0.0, 0.0), (2 * (HOLE_X - 0.006), W)), ((-(HOLE_X + 0.006 + (L / 2 - HOLE_X - 0.006) / 2), 0.0), (L / 2 - HOLE_X - 0.006, W)),
                                             (((HOLE_X + 0.006 + (L / 2 - HOLE_X - 0.006) / 2), 0.0), (L / 2 - HOLE_X - 0.006, W))]):
        A.hull(PARTS["sheet"] + f"/Vis{k}", np.asarray(_rect(0.0, 0.0, -h, h, sx, sy, 0.0, ox, oy), float), oiled)
    for sgn, tag in ((-1, "A"), (1, "B")):
        for t in (-1, 1):
            A.hull(PARTS["sheet"] + f"/VisS{tag}{t + 1}", np.asarray(_rect(0.0, 0.0, -h, h, 0.012, W / 2 - 0.006, 0.0, sgn * HOLE_X,
                                                                         t * (0.006 + (W / 2 - 0.006) / 2)), float), oiled)
        for k, pts in enumerate(_square_ring(sgn * HOLE_X, 0.0, HOLE_R, 0.006, -h, h, n=24)):
            A.hull(PARTS["sheet"] + f"/VisH{tag}{k:02d}", np.asarray(pts, float), oiled)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PARTS["sheet"])).CreateAngularDampingAttr(0.5)
    return {"fixture": P, "press": Q, "sheet": PARTS["sheet"]}


def _quat_z(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))


def post_build(H, spec):
    """Declared mechanism: the oil film, a fixed joint world -> top sheet at its pose (breakForce = the hidden stick,
    breakTorque = the stick x 50 mm)."""
    stage = H["stage"]; s = spec["sheet"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, STICK_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["sheet"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in s["pos"]])); k.CreateLocalRot0Attr().Set(_quat_z(s["yaw_deg"]))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(s["stick_N"])); k.CreateBreakTorqueAttr(float(s["stick_N"]) * 0.050)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"oil_film": STICK_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))




# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Fixture/Guide" in p: return "guide"
    if "/Fixture/Stack" in p: return "stack"
    if "/Fixture/" in p: return "pallet"
    if "/Press/Pin" in p: return "pin"
    if "/Press/" in p: return "die"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def sheet_geom(spec, st):
    """The sheet: its holes' middles (world), each hole's offset from the pin nearer it (m), its underside's middle above
    the die's top and above the stack's top (m), its tilt (deg), its lowest corner (z)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    holes = [c + R @ np.array([s * HOLE_X, 0.0, 0.0]) for s in (-1, 1)]
    pins = [np.asarray(p, float) for p in spec["die"]["pins_xy"]]
    off = []
    for hh in holes:
        off.append(min(float(np.linalg.norm(hh[:2] - p)) for p in pins))
    under = c - R[:, 2] * SHEET[2] / 2
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    corners = [c + R @ np.array([sx * SHEET[0] / 2, sy * SHEET[1] / 2, -SHEET[2] / 2]) for sx in (-1, 1) for sy in (-1, 1)]
    return {"holes": holes, "off": off, "above_die": float(under[2] - spec["die"]["top_z"]),
            "above_stack": float(under[2] - spec["fixture"]["stack_top_z"]), "tilt": tilt, "low": float(min(p[2] for p in corners))}


def extra_state(env):
    """30 Hz: sheet_free (latched: its underside rose 2 mm off the stack), sheet_above_die_mm, sheet_tilt_deg,
    hole_off_mm (the larger of its two holes' offsets from the pins), sheet_low_z. Events: sheet_free, sheet_on_pins."""
    st = getattr(env, "_sh", None)
    if st is None:
        st = env._sh = {"free": False, "on": False}
    g = sheet_geom(env.spec, env.part_state("sheet"))
    if not st["free"] and g["above_stack"] > 0.002:
        st["free"] = True
        env.event("sheet_free", label="the top sheet is off the stack")
    on = abs(g["above_die"]) * 1000 <= ON_TOL["z_mm"] and g["tilt"] <= ON_TOL["tilt_deg"] and max(g["off"]) * 1000 <= ON_TOL["hole_mm"]
    if not st["on"] and on:
        st["on"] = True
        env.event("sheet_on_pins", label="the sheet lies on the die, over both pins")
    return {"sheet_free": bool(st["free"]), "sheet_above_die_mm": round(1000 * g["above_die"], 3), "sheet_tilt_deg": round(g["tilt"], 3),
            "hole_off_mm": round(1000 * max(g["off"]), 3), "sheet_low_z": round(g["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the oil film is a fixed joint world -> top sheet, breakForce = the hidden stick, breakTorque = the stick x 50 mm; "
                    "nothing changes it at run time. No pose writes to parts."}


def hud(env):
    try:
        g = sheet_geom(env.spec, env.part_state("sheet"))
        return (f"Measured: sheet {1000 * g['above_stack']:+.0f} mm off the stack · {1000 * g['above_die']:+.1f} mm above the die · "
                f"holes {1000 * max(g['off']):.1f} mm off the pins · tilt {g['tilt']:.1f}°")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("sheet"); g = sheet_geom(sp, st); R = _R(st["quat_wxyz"])
    objs = {"sheet": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                      "yaw_deg": round(math.degrees(math.atan2(R[1, 0], R[0, 0])), 3),
                      "holes_xyz": [np.round(hh, 5).tolist() for hh in g["holes"]], "hole_r_m": HOLE_R,
                      "size_m": list(SHEET), "mass_kg": SHEET_MASS, "friction": SHEET_MU, "tilt_deg": round(g["tilt"], 3),
                      "underside_above_die_m": round(g["above_die"], 5), "underside_above_stack_m": round(g["above_stack"], 5),
                      "note": "pos = its middle; its holes lie on its long (local x) centre line, 85 mm either side; stuck to the "
                              "stack until pulled harder than the oil film holds (not reported)"}}
    f = sp["fixture"]; d = sp["die"]
    fx = {"stacking_fixture": {"center_xy": f["center_xy"], "yaw_deg": f["yaw_deg"], "pallet_top_z": f["pallet_top_z"],
                               "stack_top_z": f["stack_top_z"], "guide_top_z": f["guide_top_z"], "guides_clear_m": CLEAR},
          "die": {"center_xy": d["center_xy"], "yaw_deg": d["yaw_deg"], "top_z": d["top_z"], "size_m": list(DIE),
                  "pins_xy": d["pins_xy"], "pin_r_m": PIN_R, "pin_top_z": round(d["top_z"] + PIN_H, 5), "pin_tip_m": PIN_TIP},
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
    d = env.spec["die"]
    return np.array([d["center_xy"][0], d["center_xy"][1], d["top_z"]])


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "stack": ((0.25, -0.40, BT + 0.30), (0.44, -0.24, BT + 0.03), 30.0),          # the stacking fixture
        "die": ((0.25, 0.08, BT + 0.30), (0.48, 0.24, BT + 0.03), 30.0),             # the die and its pins
    }
