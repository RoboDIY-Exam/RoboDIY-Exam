"""Scene module of the RoboDIY Exam task spoon-out-of-the-carafe.

A teaspoon fell into the water carafe. Get it out onto the saucer without tipping the carafe.

A kitchen. On the counter in front of the robot stands a glass water carafe, full of water: a body 110 mm across and
150 mm tall, a shoulder narrowing to a neck 40 mm across (34 mm inside) and its mouth 250 mm up. A steel teaspoon
(140 mm long, 25 g) lies inside: its bowl on the bottom against the wall, its handle leaning across to the wall
opposite, its end about 90 mm up. Which way it leans is hidden. The hand (63 x 200 mm) does not go into the neck and
the stock fingers reach only 47 mm below it, so they cannot reach the spoon, which is 150 mm or more below the mouth; the
carafe is full: tipped more than 10 deg it spills (and it weighs 2 kg). A saucer stands on the counter beside it.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything the spoon and the
tools can touch is a real PhysX collider (the counter top; the carafe: its bottom, a ring of wall sectors, a ring of
shoulder sectors, a ring of neck sectors and its lip, one rigid body; the spoon: its bowl, its neck and its handle; the
saucer: its floor and a ring of rim sectors); the room around is visual only, and so is the water. The saucer is static.
No declared mechanism.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "spoon-out-of-the-carafe"
TITLE = "Spoon out of the carafe"
GOAL = "A teaspoon fell into the water carafe. Get it out onto the saucer without tipping the carafe."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 61000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the water is visual; tipped over 10 deg the carafe counts as spilled"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: which way the spoon leans inside the carafe."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.95, -0.85, 1.40), (0.46, -0.04, 0.95), 28.0)
PIP_OFF = (0.12, -0.14, 0.06)
PIP_FOCAL = 40.0
PARTS = {"spoon": ROOT + "/Spoon", "carafe": ROOT + "/Carafe"}
SEALABLE = {"spoon": False, "carafe": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
GLASS_T = 0.003                               # the carafe's glass
BODY_R, BODY_H = 0.055, 0.150                 # outside radius; the body's straight wall up to here
FLOOR_T = 0.006                               # its bottom
NECK_R, NECK_Z0, MOUTH_Z = 0.020, 0.200, 0.250   # the neck: outside radius, from this height (the shoulder's end) to the mouth
LIP_R, LIP_H = 0.0235, 0.005                  # the lip round the mouth
CARAFE_MASS = 2.0                             # glass and water
WATER_Z = 0.185                               # the water's surface (visual)
TILT_SPILL = 10.0                             # tipped beyond this: spilled
SPOON_MASS, SPOON_MU = 0.025, 0.3
BOWL_A, BOWL_B, BOWL_D = 0.021, 0.014, 0.007  # the bowl: half length, half width, depth
HANDLE_END = 0.119                            # the handle's end (from the bowl's centre)
HANDLE_T = 0.0025
LEAN_DEG = 45.0                               # its start: leaning at about this pitch (it settles)
SAUCER_R, SAUCER_RIM, SAUCER_T = 0.085, 0.012, 0.004


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    cx, cy = 0.48 + j(0.015), 0.06 + j(0.030)
    lean = float(rng.uniform(0.0, 360.0))     # hidden: the azimuth (world) toward which the handle's end leans
    sx, sy = 0.40 + j(0.015), -0.20 + j(0.020)
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + MOUTH_Z + 0.08,
        "counter": {"top_z": BT, "x": [COUNTER_X0, COUNTER_X1], "y": [COUNTER_Y0, COUNTER_Y1]},
        "carafe": {"center_xy": r5([cx, cy]), "body_r": BODY_R, "neck_r": NECK_R, "neck_r_in": NECK_R - GLASS_T,
                   "neck_z0": round(BT + NECK_Z0, 5), "mouth_z": round(BT + MOUTH_Z, 5), "floor_z": round(BT + FLOOR_T, 5),
                   "mass": CARAFE_MASS},
        "spoon": {"lean_deg": round(lean, 3), "length": HANDLE_END + BOWL_A, "mass": SPOON_MASS},
        "saucer": {"center_xy": r5([sx, sy]), "r": SAUCER_R, "top_z": round(BT + SAUCER_T, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["spoon.lean_deg (which way the spoon leans inside the carafe)"],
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
    A.prism(P + "/Kettle", (0.62, 0.58, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (0.20, 0.55, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.20 + dx, 0.55 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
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


def _shell(A, path, prof, n, pm=None, look=None, offset=0.0003):
    """A ring of sectors of a shell of revolution: prof = [(r_in, r_out, z), ...] from bottom to top; one convex piece per
    sector and profile step. Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            pts = []
            for (ri, ro, z) in (prof[m], prof[m + 1]):
                for a in (a0, a1):
                    for r in ((ri * c if pm is not None else ri), ro):
                        pts.append([r * math.cos(a), r * math.sin(a), z])
            _hull(A, path + f"{k:02d}_{m}", pts, look=look, pm=pm, offset=offset)


def _ellipse(a, b, n=20):
    return [[a * math.cos(2 * math.pi * k / n), b * math.sin(2 * math.pi * k / n)] for k in range(n)]


def spoon_pieces():
    """The spoon's convex pieces in its own frame (origin under the bowl's centre, x toward the handle's end, z up): the
    bowl (a dish 42 x 28 mm, 7 mm deep), the neck, the handle (to x 119 mm, 2.5 mm thick, 7 to 11 mm wide)."""
    bowl = [[x * 0.55, y * 0.55, 0.0] for x, y in _ellipse(BOWL_A, BOWL_B)] + [[x, y, BOWL_D] for x, y in _ellipse(BOWL_A, BOWL_B)]
    neck = [[x, y, z] for x, zb in ((BOWL_A - 0.003, BOWL_D - HANDLE_T), (0.036, BOWL_D + 0.002)) for y in (-0.003, 0.003) for z in (zb, zb + HANDLE_T)]
    handle = [[x, y, z] for x, hw, zb in ((0.036, 0.0035, BOWL_D + 0.002), (HANDLE_END, 0.0055, BOWL_D + 0.008))
              for y in (-hw, hw) for z in (zb, zb + HANDLE_T)]
    return [("Bowl", bowl), ("Neck", neck), ("Handle", handle)]


def _rpy_q(yaw_deg, pitch_deg):
    """Quaternion (w, x, y, z) of yaw about z after a pitch about y (positive pitch: the frame's x rises)."""
    cy, sy = math.cos(math.radians(yaw_deg) / 2), math.sin(math.radians(yaw_deg) / 2)
    cp, sp = math.cos(math.radians(-pitch_deg) / 2), math.sin(math.radians(-pitch_deg) / 2)
    return (cy * cp, -sy * sp, cy * sp, sy * cp)


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def spoon_start(spec):
    """The spoon's start pose: leaning toward the lean azimuth at LEAN_DEG, the back of its bowl 2 mm from the wall
    opposite, its lowest point 1 mm above the carafe's floor."""
    c = spec["carafe"]; cx, cy = c["center_xy"]; lean = spec["spoon"]["lean_deg"]
    q = _rpy_q(lean, LEAN_DEG); R = _R(q)
    pts = np.array([p for _, ps in spoon_pieces() for p in ps])
    w = pts @ R.T
    u = np.array([math.cos(math.radians(lean)), math.sin(math.radians(lean)), 0.0])
    back = float(np.min(w @ u))                                       # the bowl's back, along the lean direction
    r_in = BODY_R - GLASS_T
    off = -(r_in - 0.002) - back                                      # its back 2 mm from the wall opposite
    zlow = float(np.min(w[:, 2]))
    pos = np.array([cx, cy, BT + FLOOR_T + 0.001 - zlow]) + u * off
    return pos, q


def add_task(A, spec):
    c = spec["carafe"]; cx, cy = c["center_xy"]
    glass = A.mat("CarafeGlass", (.80, .88, .90), .05, opacity=0.25)
    water = A.mat("CarafeWater", (.55, .75, .85), .05, opacity=0.18)
    pm_glass = A.pmat("carafe_glass", .4, .35)
    # ---- the carafe: one rigid body (glass + water), its frame at the bottom's centre on the counter
    PC = PARTS["carafe"]
    cp = S._rigid(A, PC, (float(cx), float(cy), float(BT)), 0.0, CARAFE_MASS)
    UsdPhysics.MassAPI(cp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, 0.075))
    UsdPhysics.MassAPI(cp).CreateDiagonalInertiaAttr(Gf.Vec3f(0.006, 0.006, 0.003))
    ri = BODY_R - GLASS_T; ni = NECK_R - GLASS_T
    _hull(A, PC + "/FloorCol", _prism(_poly(BODY_R, 32), 0.0, FLOOR_T), pm=pm_glass)
    _hull(A, PC + "/Floor", _prism(_poly(BODY_R, 48), 0.0, FLOOR_T), glass)
    shoulder = []
    for k in range(5):
        t = k / 4.0
        shoulder.append((ri + (ni - ri) * t, BODY_R + (NECK_R - BODY_R) * t, BODY_H + (NECK_Z0 - BODY_H) * t))
    _shell(A, PC + "/WallCol", [(ri, BODY_R, FLOOR_T), (ri, BODY_R, BODY_H)], 32, pm=pm_glass)
    _shell(A, PC + "/ShoulderCol", shoulder, 32, pm=pm_glass)
    _shell(A, PC + "/NeckCol", [(ni, NECK_R, NECK_Z0), (ni, NECK_R, MOUTH_Z - LIP_H)], 24, pm=pm_glass)
    _shell(A, PC + "/LipCol", [(ni, LIP_R, MOUTH_Z - LIP_H), (ni, LIP_R, MOUTH_Z)], 24, pm=pm_glass)
    _shell(A, PC + "/Wall", [(ri, BODY_R, FLOOR_T), (ri, BODY_R, BODY_H)], 48, look=glass)
    _shell(A, PC + "/Shoulder", shoulder, 48, look=glass)
    _shell(A, PC + "/Neck", [(ni, NECK_R, NECK_Z0), (ni, NECK_R, MOUTH_Z - LIP_H)], 48, look=glass)
    _shell(A, PC + "/Lip", [(ni, LIP_R, MOUTH_Z - LIP_H), (ni, LIP_R, MOUTH_Z)], 48, look=glass)
    A.prism(PC + "/Water", (0.0, 0.0, (FLOOR_T + BODY_H) / 2 + 0.0002), ri - 0.0005, BODY_H - FLOOR_T, water, 48)
    wt = []
    for k in range(3):
        t = k / 2.0; z = BODY_H + (WATER_Z - BODY_H) * t
        r = ri + (ni - ri) * (z - BODY_H) / (NECK_Z0 - BODY_H) - 0.0005
        wt.append((0.0, r, z))
    _shell(A, PC + "/WaterTop", wt, 32, look=water)
    # ---- the spoon: a free rigid body
    # (its body frame starts world-aligned at the spoon frame's place; the lean is in its pieces: R0)
    PS = PARTS["spoon"]; pos, q = spoon_start(spec); R0 = _R(q)
    sp = S._rigid(A, PS, (float(pos[0]), float(pos[1]), float(pos[2])), 0.0, SPOON_MASS)
    UsdPhysics.MassAPI(sp).CreateDiagonalInertiaAttr(Gf.Vec3f(1.5e-5, 1.5e-5, 1.5e-5))
    com = R0 @ np.array([0.040, 0.0, 0.008])
    UsdPhysics.MassAPI(sp).CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in com]))
    steel = A.mat("SpoonSteel", (.82, .83, .85), .15, 1.0)
    pm_sp = A.pmat("spoon_steel", SPOON_MU, SPOON_MU - .05)
    for name, pts in spoon_pieces():
        w = (np.asarray(pts, float) @ R0.T).tolist()
        _hull(A, PS + "/Col" + name, w, pm=pm_sp, offset=0.0005)
        _hull(A, PS + "/" + name, w, steel)
    # ---- the saucer: static
    s = spec["saucer"]; sx, sy = s["center_xy"]; PD = ROOT + "/Saucer"
    A.xform(PD, (sx, sy, BT), 0.0)
    china = A.mat("SaucerChina", (.94, .93, .90), .25); pm_s = A.pmat("saucer_china", .45, .4)
    _hull(A, PD + "/FloorCol", _prism(_poly(SAUCER_R, 32), 0.0, SAUCER_T), pm=pm_s)
    _hull(A, PD + "/Floor", _prism(_poly(SAUCER_R, 48), 0.0, SAUCER_T), china)
    _shell(A, PD + "/RimCol", [(SAUCER_R - 0.004, SAUCER_R, SAUCER_T), (SAUCER_R + 0.006, SAUCER_R + 0.010, SAUCER_RIM)], 32, pm=pm_s)
    _shell(A, PD + "/Rim", [(SAUCER_R - 0.004, SAUCER_R, SAUCER_T), (SAUCER_R + 0.006, SAUCER_R + 0.010, SAUCER_RIM)], 48, look=china)
    return {"carafe": PC, "spoon": PS, "saucer": PD, "spoon_start": {"pos": [float(v) for v in pos], "quat_wxyz": [float(v) for v in q]}}


def post_build(H, spec):
    return {}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Saucer" in p: return "saucer"
    if "/Bench/" in p: return "counter"
    return None


def _mat_q(M):
    """Quaternion (w, x, y, z) of a rotation matrix."""
    t = M[0, 0] + M[1, 1] + M[2, 2]
    if t > 0:
        r = math.sqrt(1 + t) * 2; return [0.25 * r, (M[2, 1] - M[1, 2]) / r, (M[0, 2] - M[2, 0]) / r, (M[1, 0] - M[0, 1]) / r]
    i = int(np.argmax([M[0, 0], M[1, 1], M[2, 2]]))
    if i == 0:
        r = math.sqrt(1 + M[0, 0] - M[1, 1] - M[2, 2]) * 2; return [(M[2, 1] - M[1, 2]) / r, 0.25 * r, (M[0, 1] + M[1, 0]) / r, (M[0, 2] + M[2, 0]) / r]
    if i == 1:
        r = math.sqrt(1 + M[1, 1] - M[0, 0] - M[2, 2]) * 2; return [(M[0, 2] - M[2, 0]) / r, (M[0, 1] + M[1, 0]) / r, 0.25 * r, (M[1, 2] + M[2, 1]) / r]
    r = math.sqrt(1 + M[2, 2] - M[0, 0] - M[1, 1]) * 2; return [(M[1, 0] - M[0, 1]) / r, (M[0, 2] + M[2, 0]) / r, (M[1, 2] + M[2, 1]) / r, 0.25 * r]


def spoon_frame(env):
    """The spoon's own frame now (origin under the bowl's centre, x along the spoon to the handle's end, z the bowl's
    up): its body's pose times the start lean R0."""
    s = env.part_state("spoon"); _, q0 = spoon_start(env.spec)
    return np.asarray(s["pos"], float), _R(s["quat_wxyz"]) @ _R(q0)


def geom(env):
    """The carafe's tilt and how far its base has moved (mm); the spoon's centre: inside the carafe or not, its height
    above the mouth, its distance from the saucer's centre and height above the saucer."""
    sp = env.spec; c = sp["carafe"]
    cs = env.part_state("carafe"); Rc = _R(cs["quat_wxyz"]); pc = np.asarray(cs["pos"], float)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(Rc[2, 2])))))
    moved = 1000.0 * math.hypot(pc[0] - c["center_xy"][0], pc[1] - c["center_xy"][1])
    ps, Rs = spoon_frame(env)
    m = ps + Rs @ np.array([0.040, 0.0, 0.008])                       # the spoon's centre of mass
    loc = Rc.T @ (m - pc)                                             # in the carafe's frame
    inside = bool(loc[2] < MOUTH_Z + 0.005 and math.hypot(loc[0], loc[1]) < BODY_R)
    d = np.array(sp["saucer"]["center_xy"])
    return {"tilt_deg": tilt, "moved_mm": moved, "spoon_c": m, "inside": inside,
            "above_mouth_mm": 1000.0 * (float(m[2]) - c["mouth_z"]),
            "saucer_r_mm": 1000.0 * float(np.linalg.norm(m[:2] - d)), "saucer_up_mm": 1000.0 * (float(m[2]) - sp["saucer"]["top_z"]),
            "spoon_up_mm": 1000.0 * (float(m[2]) - (BT + FLOOR_T))}


def extra_state(env):
    """30 Hz: carafe_tilt_deg, carafe_tilt_max_deg, spilled (latched: tipped beyond 10 deg), carafe_moved_mm,
    spoon_inside (its centre inside the carafe), spoon_out (latched: it has been out), spoon_up_mm (its centre above the
    carafe's floor), saucer_r_mm, saucer_up_mm (its centre from the saucer's centre and above its floor); the events
    carafe_spilled, spoon_out."""
    st = getattr(env, "_cf", None)
    if st is None:
        st = env._cf = {"tmax": 0.0, "spilled": False, "out": False}
    g = geom(env)
    st["tmax"] = max(st["tmax"], g["tilt_deg"])
    if not st["spilled"] and g["tilt_deg"] > TILT_SPILL:
        st["spilled"] = True
        env.event("carafe_spilled", tilt_deg=round(g["tilt_deg"], 1), label="the carafe tipped: the water spills")
    if not st["out"] and not g["inside"] and g["above_mouth_mm"] > -250.0:
        st["out"] = True
        env.event("spoon_out", label="the spoon is out of the carafe")
    return {"carafe_tilt_deg": round(g["tilt_deg"], 2), "carafe_tilt_max_deg": round(st["tmax"], 2), "spilled": bool(st["spilled"]),
            "carafe_moved_mm": round(g["moved_mm"], 2), "spoon_inside": g["inside"], "spoon_out": bool(st["out"]),
            "spoon_up_mm": round(g["spoon_up_mm"], 2), "saucer_r_mm": round(g["saucer_r_mm"], 2), "saucer_up_mm": round(g["saucer_up_mm"], 2)}


def audit_extra(env):
    st = getattr(env, "_cf", None) or {}
    return {"carafe_tilt_max_deg": round(st.get("tmax", 0.0), 2),
            "note": "no declared mechanism: the carafe (glass and water, 2 kg) and the spoon are free rigid bodies; the water is "
                    "visual, and a tilt over 10 deg counts as spilled. No pose writes to parts after the start (the spoon's "
                    "leaning start pose is set before the simulation starts)."}


def hud(env):
    try:
        g = geom(env)
        where = "in the carafe" if g["inside"] else f"{g['saucer_r_mm']:.0f} mm from the saucer's centre"
        return f"Measured: carafe tilted {g['tilt_deg']:.1f} deg · spoon {where}"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; c = sp["carafe"]; k = env.part_state("carafe")
    p, R = spoon_frame(env)
    end = p + R @ np.array([HANDLE_END, 0.0, BOWL_D + 0.008 + HANDLE_T / 2])
    objs = {"spoon": {"pos": np.round(p, 5).tolist(), "quat_wxyz": np.round(_mat_q(R), 5).tolist(),
                      "handle_end_xyz": np.round(end, 5).tolist(), "length_m": HANDLE_END + BOWL_A, "mass_kg": SPOON_MASS,
                      "handle_thickness_m": HANDLE_T, "handle_width_m": [0.007, 0.011],
                      "note": "pos = under the bowl's centre; its x axis runs along the spoon to the handle's end (x 0.119 m), "
                              "its z axis is the bowl's up; the handle (2.5 mm thick) is 7 mm wide at x 0.036 and 11 mm at its "
                              "end; its middle line runs at z 0.01025 + 0.006 (x - 0.036) / 0.083 above the frame"},
            "carafe": {"pos": np.round(k["pos"], 5).tolist(), "quat_wxyz": np.round(k["quat_wxyz"], 5).tolist(),
                       "note": "pos = the bottom's centre on the counter; glass and water, 2 kg; tipped over 10 deg it spills"}}
    fx = {"carafe": {"center_xy": c["center_xy"], "body_r_m": BODY_R, "inner_r_m": BODY_R - GLASS_T, "floor_z": c["floor_z"],
                     "neck_r_m": NECK_R, "neck_inner_r_m": NECK_R - GLASS_T, "neck_z0": c["neck_z0"], "mouth_z": c["mouth_z"],
                     "lip_r_m": LIP_R},
          "saucer": {"center_xy": sp["saucer"]["center_xy"], "r_m": SAUCER_R, "top_z": sp["saucer"]["top_z"]},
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
        "carafe_side": ((0.75, -0.22, BT + 0.14), (0.48, 0.06, BT + 0.10), 26.0),    # through the glass, level with the spoon
        "carafe_top": ((0.52, -0.02, BT + 0.62), (0.48, 0.06, BT + 0.20), 24.0),     # down the neck
        "saucer": ((0.55, -0.45, BT + 0.35), (0.40, -0.20, BT + 0.01), 26.0),
    }
