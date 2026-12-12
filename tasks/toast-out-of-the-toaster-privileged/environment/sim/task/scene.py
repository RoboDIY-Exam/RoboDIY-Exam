"""Scene module of the RoboDIY Exam task toast-out-of-the-toaster.

The toast did not pop up: get the slice out of the toaster and put it on the plate.

A kitchen (the kitchen of the carafe task). On the counter in front of the robot stands a two-slot toaster (static:
280 x 170 x 190 mm; its slots run along x, each 130 mm long and 28 mm wide). In its slot nearer the robot's right
stands a slice of toast (110 x 12 x 100 mm, 25 g) on the rack, its top 20 mm down in the slot; the warm guard wires
hold it (hidden: 0.8-2.0 N). Either side of the slice there are 8 mm, narrower than a fingertip, and the slice is
longer than the fingers open. A plate stands on the counter beside the toaster.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything the slice and the
tools can touch is a real PhysX collider (the counter top; the toaster: its top round the slots, the slots' walls and
rack, static; the slice, a rigid body; the plate: its floor and a ring of rim sectors, static); the kitchen around and
the toaster's lever and dial are visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the guard wires, a fixed joint world -> slice at its pose,
breakForce = the hidden hold, breakTorque = the hold x 30 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "toast-out-of-the-toaster"
TITLE = "Toast out of the toaster"
GOAL = "The toast did not pop up: get the slice out of the toaster and put it on the plate."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 110000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · guard wires = declared joint (their hold hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the toaster's guard wires hold the slice."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.95, -0.85, 1.40), (0.46, -0.04, 0.92), 28.0)
PIP_OFF = (0.12, -0.14, 0.08)
PIP_FOCAL = 40.0
PARTS = {"toast": ROOT + "/Toast"}
SEALABLE = {"toast": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HOLD_J = ROOT + "/Mech/GuardWires"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
TOASTER = (0.280, 0.170, 0.190)               # the toaster: x, y, tall
SLOT_L, SLOT_W, SLOT_D = 0.130, 0.028, 0.120  # a slot: long (x), wide (y), deep (its top to the rack)
SLOT_Y = 0.035                                # the slots' middles at y = +-
TOAST = (0.110, 0.012, 0.100)                 # the slice: long (x), thick (y), tall
TOAST_MASS, TOAST_MU = 0.025, 0.6
HOLD = (0.8, 2.0)                             # the guard wires' hold (N; hidden)
PLATE_R, PLATE_RIM, PLATE_T = 0.130, 0.014, 0.005
ON_TOL = {"r_mm": 100.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    tx, ty = 0.52 + j(0.012), 0.10 + j(0.015)                   # the toaster
    sx = j(0.008)                                               # the slice along its slot
    px, py = 0.40 + j(0.012), -0.24 + j(0.015)                  # the plate
    hold = float(rng.uniform(*HOLD))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + TOASTER[2]; rack = top - SLOT_D
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(top + 0.12, 5),
        "counter": {"top_z": BT, "x": [COUNTER_X0, COUNTER_X1], "y": [COUNTER_Y0, COUNTER_Y1]},
        "toaster": {"center_xy": r5([tx, ty]), "top_z": round(top, 5), "rack_z": round(rack, 5),
                    "slots_y": [round(ty - SLOT_Y, 5), round(ty + SLOT_Y, 5)], "slot": [SLOT_L, SLOT_W, SLOT_D]},
        "toast": {"pos": r5([tx + sx, ty - SLOT_Y, rack]), "hold_N": round(hold, 3)},
        "plate": {"center_xy": r5([px, py]), "r": PLATE_R, "top_z": round(BT + PLATE_T, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["toast.hold_N (how hard the guard wires hold the slice)"],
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



def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def add_task(A, spec):
    """The toaster (static: its top round the slots, the slots' walls, its rack and body), the plate (static), the slice
    (a rigid body)."""
    t = spec["toaster"]; tx, ty = t["center_xy"]; P = ROOT + "/Toaster"
    A.xform(P, (tx, ty, BT), 0.0)
    shell = A.mat("ToasterCream", (.90, .86, .74), .35, .2); chrome = A.mat("ToasterChrome", (.84, .85, .87), .12, 1.0)
    dark = A.mat("SlotDark", (.05, .04, .04), .7); wire = A.mat("GuardWire", (.55, .55, .56), .3, .9)
    pm = A.pmat("toaster", .4, .35)
    X, Y, H = TOASTER; top = H; rack = H - SLOT_D; hl, hw = SLOT_L / 2, SLOT_W / 2
    # the top plate round the two slots: four bars along x and across, as boxes (colliders and looks)
    ys = sorted([-SLOT_Y - hw, -SLOT_Y + hw, SLOT_Y - hw, SLOT_Y + hw])
    bars = [((-X / 2, -Y / 2, top - 0.006), (X / 2, ys[0], top)), ((-X / 2, ys[1], top - 0.006), (X / 2, ys[2], top)),
            ((-X / 2, ys[3], top - 0.006), (X / 2, Y / 2, top))]
    for sy in (-SLOT_Y, SLOT_Y):
        for sx in (-1, 1):
            bars.append(((sx * hl if sx > 0 else -X / 2, sy - hw, top - 0.006), (X / 2 if sx > 0 else -hl, sy + hw, top)))
    for k, (lo, hi) in enumerate(bars):
        _hull(A, P + f"/TopCol{k}", _box(lo, hi), pm=pm)
        _hull(A, P + f"/Top{k}", _box(lo, hi), chrome)
    # each slot: its walls (along x), its ends and its rack (colliders), dark inside (visual)
    for i, sy in enumerate((-SLOT_Y, SLOT_Y)):
        for s in (-1, 1):
            _hull(A, P + f"/Slot{i}WallCol{'NP'[s > 0]}", _box((-hl, sy + s * hw - (0.004 if s < 0 else 0.0), rack), (hl, sy + s * hw + (0.004 if s > 0 else 0.0), top - 0.006)), pm=pm)
            _hull(A, P + f"/Slot{i}EndCol{'NP'[s > 0]}", _box((s * hl - (0.004 if s < 0 else 0.0), sy - hw, rack), (s * hl + (0.004 if s > 0 else 0.0), sy + hw, top - 0.006)), pm=pm)
        _hull(A, P + f"/Slot{i}RackCol", _box((-hl, sy - hw, rack - 0.004), (hl, sy + hw, rack)), pm=pm)
        _hull(A, P + f"/Slot{i}Inside", _box((-hl, sy - hw - 0.0005, rack - 0.004), (hl, sy + hw + 0.0005, top - 0.0065)), dark)
        for k in range(5):                                 # the guard wires (visual)
            for s in (-1, 1):
                _hull(A, P + f"/Slot{i}Wire{k}{'NP'[s > 0]}", _box((-hl + 0.012 + 0.026 * k, sy + s * (hw - 0.0012), rack + 0.01),
                                                                  (-hl + 0.014 + 0.026 * k, sy + s * (hw - 0.0002), top - 0.02)), wire)
    # the body below the top, round the slots (visual), the lever and the dial
    for k, (lo, hi) in enumerate([((-X / 2, -Y / 2, 0.0), (X / 2, ys[0], top - 0.006)), ((-X / 2, ys[3], 0.0), (X / 2, Y / 2, top - 0.006)),
                                  ((-X / 2, ys[1], 0.0), (X / 2, ys[2], top - 0.006)), ((-X / 2, -Y / 2, 0.0), (-hl, Y / 2, top - 0.006)),
                                  ((hl, -Y / 2, 0.0), (X / 2, Y / 2, top - 0.006)), ((-hl, -Y / 2, 0.0), (hl, Y / 2, rack - 0.004))]):
        _hull(A, P + f"/Body{k}", _box(lo, hi), shell)
    A.box(P + "/Lever", (X / 2 + 0.012, 0.0, top - 0.04), (0.024, 0.030, 0.012), dark, .003)
    A.prism(P + "/Dial", (X / 2 + 0.004, -0.04, 0.06), 0.014, 0.008, chrome, 24)
    # the plate: static
    pl = spec["plate"]; px, py = pl["center_xy"]; PD = ROOT + "/Plate"
    A.xform(PD, (px, py, BT), 0.0)
    china = A.mat("PlateChina", (.95, .95, .93), .22); band = A.mat("PlateBand", (.20, .45, .60), .3)
    pm_p = A.pmat("plate_china", .45, .4)
    _hull(A, PD + "/FloorCol", _prism(_poly(PLATE_R, 32), 0.0, PLATE_T), pm=pm_p)
    _hull(A, PD + "/Floor", _prism(_poly(PLATE_R, 64), 0.0, PLATE_T), china)
    _shell(A, PD + "/RimCol", [(PLATE_R - 0.004, PLATE_R, PLATE_T), (PLATE_R + 0.010, PLATE_R + 0.014, PLATE_RIM)], 32, pm=pm_p)
    _shell(A, PD + "/Rim", [(PLATE_R - 0.004, PLATE_R, PLATE_T), (PLATE_R + 0.010, PLATE_R + 0.014, PLATE_RIM)], 64, look=china)
    _shell(A, PD + "/RimBand", [(PLATE_R + 0.0102, PLATE_R + 0.0142, PLATE_RIM - 0.0006), (PLATE_R + 0.0102, PLATE_R + 0.0142, PLATE_RIM + 0.0002)], 64, look=band)
    # the slice: a rigid body, its frame at its bottom's middle
    s = spec["toast"]; PT = PARTS["toast"]
    tp = S._rigid(A, PT, tuple(float(v) for v in s["pos"]), 0.0, TOAST_MASS)
    UsdPhysics.MassAPI(tp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, TOAST[2] / 2))
    tl, tw, th = TOAST
    _hull(A, PT + "/Col", _box((-tl / 2, -tw / 2, 0.0), (tl / 2, tw / 2, th)), pm=A.pmat("toast", TOAST_MU, TOAST_MU - 0.05), offset=0.0003)
    crumb = A.mat("ToastCrumb", (.93, .80, .55), .8); crust = A.mat("ToastCrust", (.55, .33, .12), .8)
    _hull(A, PT + "/Crumb", _box((-tl / 2 + 0.004, -tw / 2 - 0.0002, 0.004), (tl / 2 - 0.004, tw / 2 + 0.0002, th - 0.004)), crumb)
    _hull(A, PT + "/Crust", _box((-tl / 2, -tw / 2, 0.0), (tl / 2, tw / 2, th)), crust)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PT)).CreateAngularDampingAttr(0.5)
    return {"toaster": P, "plate": PD, "toast": PT}


def post_build(H, spec):
    """Declared mechanism: the guard wires, a fixed joint world -> slice at its pose (breakForce = the hidden hold,
    breakTorque = the hold x 30 mm)."""
    stage = H["stage"]; s = spec["toast"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, HOLD_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["toast"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in s["pos"]])); k.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(s["hold_N"])); k.CreateBreakTorqueAttr(float(s["hold_N"]) * 0.030)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"guard_wires": HOLD_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.),
             ("ToasterLamp", (0.55, 0.05, 1.50), (0.25, 0.25), 260., 5000.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Toaster" in p: return "toaster"
    if "/Plate" in p: return "plate"
    if "/Bench/" in p: return "counter"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])




def toast_geom(spec, st):
    """The slice: its middle (world), its bottom's lowest point (z), how far it is off its start (z), whether it is in
    the toaster (its middle inside the toaster's outline and under its top), its middle's distance from the plate's
    centre (m), its lowest point above the plate (m)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    mid = c + R @ np.array([0.0, 0.0, TOAST[2] / 2])
    corners = [c + R @ np.array([x, y, z]) for x in (-TOAST[0] / 2, TOAST[0] / 2) for y in (-TOAST[1] / 2, TOAST[1] / 2) for z in (0.0, TOAST[2])]
    low = float(min(p[2] for p in corners))
    t = spec["toaster"]; pl = spec["plate"]
    inside = bool(abs(mid[0] - t["center_xy"][0]) < TOASTER[0] / 2 and abs(mid[1] - t["center_xy"][1]) < TOASTER[1] / 2 and mid[2] < t["top_z"])
    return {"mid": mid, "low": low, "up": float(c[2] - spec["toast"]["pos"][2]), "inside": inside,
            "plate_r": float(math.hypot(mid[0] - pl["center_xy"][0], mid[1] - pl["center_xy"][1])), "above_plate": float(low - pl["top_z"]),
            "top": float(max(p[2] for p in corners))}


def extra_state(env):
    """30 Hz: toast_free (latched: it rose 3 mm), toast_out (latched: its lowest point rose above the toaster's top),
    toast_inside, toast_plate_r_mm (its middle from the plate's centre), toast_above_plate_mm (its lowest point above the
    plate), toast_low_z. Events: toast_free, toast_out."""
    st = getattr(env, "_ts", None)
    if st is None:
        st = env._ts = {"free": False, "out": False}
    g = toast_geom(env.spec, env.part_state("toast"))
    if not st["free"] and g["up"] > 0.003:
        st["free"] = True
        env.event("toast_free", label="the guard wires let the slice go")
    if not st["out"] and g["low"] > env.spec["toaster"]["top_z"]:
        st["out"] = True
        env.event("toast_out", label="the slice is out of the toaster")
    return {"toast_free": bool(st["free"]), "toast_out": bool(st["out"]), "toast_inside": g["inside"],
            "toast_plate_r_mm": round(1000 * g["plate_r"], 2), "toast_above_plate_mm": round(1000 * g["above_plate"], 2),
            "toast_low_z": round(g["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the guard wires are a fixed joint world -> slice, breakForce = the hidden hold, breakTorque = the hold x "
                    "30 mm; nothing changes it at run time. The toaster and the plate are static. No pose writes to parts."}


def hud(env):
    try:
        g = toast_geom(env.spec, env.part_state("toast"))
        where = "in the toaster" if g["inside"] else f"{1000 * g['plate_r']:.0f} mm from the plate's centre"
        return f"Measured: slice {where} · its top {1000 * (g['top'] - env.spec['toaster']['top_z']):+.0f} mm from the toaster's top"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("toast"); g = toast_geom(sp, st)
    objs = {"toast": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                      "middle_xyz": np.round(g["mid"], 5).tolist(), "top_z": round(g["top"], 5), "size_m": list(TOAST),
                      "mass_kg": TOAST_MASS, "in_toaster": g["inside"], "lowest_above_plate_m": round(g["above_plate"], 5),
                      "note": "pos = its bottom's middle; its long side runs along x, its 12 mm thickness along y; held by the "
                              "guard wires until pulled up harder than they hold (not reported)"}}
    t = sp["toaster"]; pl = sp["plate"]
    fx = {"toaster": {"center_xy": t["center_xy"], "top_z": t["top_z"], "rack_z": t["rack_z"], "slots_y": t["slots_y"],
                      "slot_m": t["slot"], "size_m": list(TOASTER), "slice_in_slot": 0},
          "plate": {"center_xy": pl["center_xy"], "r_m": PLATE_R, "top_z": pl["top_z"]},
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


    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "toaster_top": ((0.62, -0.06, BT + 0.50), (0.52, 0.08, BT + 0.15), 24.0),
        "plate": ((0.55, -0.48, BT + 0.35), (0.40, -0.24, BT + 0.01), 26.0),
    }
