"""Scene module of the RoboDIY Exam task stir-bar-from-the-flask.

Get the stir bar out of the flask and lay it on the paper towel.

A lab bench (the lab of the crucible task). On the bench stands a magnetic stirrer, and on it an empty 250 mL glass
Erlenmeyer flask (static: 85 mm across at its foot, its neck 34 mm across inside, its mouth 145 mm above its foot). On
the flask's floor, near its middle, lies a PTFE stir bar (25 mm long, 8 mm across, 8 g); the stirrer's magnet holds
it down (hidden: 0.5-1.5 N). The hand (63 x 200 mm) does not go into the neck and the stock fingers reach only 47 mm
below it. A paper towel lies on the bench beside the stirrer.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the bar
can touch is a real PhysX collider (the bench; the stirrer's body; the flask: its floor and a ring of wall sectors up
its cone and neck; the towel, static; the bar: one convex piece, a rigid body); the lab around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the stirrer's magnet, a fixed joint world -> bar at its pose,
breakForce = the hidden hold, breakTorque = the hold x 10 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "stir-bar-from-the-flask"
TITLE = "Stir bar from the flask"
GOAL = "Get the stir bar out of the flask and lay it on the paper towel."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 117000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the stirrer's magnet = declared joint (its hold hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the stirrer's magnet holds the bar."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.05, -0.90, 1.40), (0.48, -0.02, 0.92), 28.0)
PIP_OFF = (0.08, -0.12, 0.14)
PIP_FOCAL = 40.0
PARTS = {"bar": ROOT + "/StirBar"}
SEALABLE = {"bar": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
MAGNET_J = ROOT + "/Mech/Magnet"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

STIRRER = (0.160, 0.160, 0.060)               # the stirrer: x, y, its top above the bench
FL_T, FL_R0, FL_RN, FL_H = 0.002, 0.0425, 0.019, 0.145   # the flask: glass, its foot's outer radius, its neck's, its mouth's height
FL_SHOULDER, FL_FLOOR = 0.105, 0.003          # where its cone meets its neck; its floor's thickness
BAR_R, BAR_L, BAR_MASS, BAR_MU = 0.004, 0.025, 0.008, 0.20
HOLD = (0.5, 1.5)                             # the magnet's hold (N; hidden)
TOWEL = (0.200, 0.200, 0.002)
ON_TOL = {"r_mm": 70.0, "up_mm": 2.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    fx, fy = 0.52 + j(0.012), 0.08 + j(0.015)                   # the stirrer and the flask on it
    bx, by, byaw = j(0.002), j(0.002), float(rng.uniform(0.0, 180.0))   # the bar off the flask's axis, its turn
    tx, ty = 0.42 + j(0.012), -0.22 + j(0.012)                  # the towel
    hold = float(rng.uniform(*HOLD))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    base = BT + STIRRER[2]; floor = base + FL_FLOOR
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(base + FL_H + 0.08, 5),
        "flask": {"center_xy": r5([fx, fy]), "base_z": round(base, 5), "floor_z": round(floor, 5), "mouth_z": round(base + FL_H, 5),
                  "neck_r": round(FL_RN - FL_T, 5)},
        "bar": {"pos": r5([fx + bx, fy + by, floor + BAR_R]), "yaw_deg": round(byaw, 3), "hold_N": round(hold, 3)},
        "towel": {"center_xy": r5([tx, ty]), "top_z": round(BT + TOWEL[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["bar.hold_N (how hard the stirrer's magnet holds the bar)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


def add_backdrop(A, spec):
    """Visual-only molecular-biology lab: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles,
    a benchtop centrifuge and a pipette stand. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 3.0)
    X0 = -1.10
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("LabWallBlue", (.62, .72, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, -1.65, 1.6), (6.0, 0.12, 3.2), A.mat("LabWallWhite", (.88, .89, .88), .85), .002, 3.0)
    cab = A.mat("LabCabinetWhite", (.90, .91, .90), .45); handle = A.mat("LabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-1.0, -0.4, 0.2, 0.8)):
        A.box(P + f"/WallCab{i}", (X0 + 0.18, yy, 2.05), (0.34, 0.58, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (X0 + 0.355, yy + 0.22, 1.80), (0.012, 0.012, 0.12), handle, .002)
    shelf = A.mat("ShelfSteel", (.70, .72, .74), .35, .8)
    A.box(P + "/ReagentShelf", (X0 + 0.12, 1.30, 1.30), (0.22, 0.70, 0.02), shelf, .003)
    for i in range(7):
        col = [(.55, .30, .10), (.85, .85, .80), (.20, .35, .70), (.80, .75, .20)][i % 4]
        A.prism(P + f"/Bottle{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.075), 0.032, 0.15, A.mat(f"Bottle{i % 4}", col, .2, opacity=None), 20)
        A.prism(P + f"/BottleCap{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.16), 0.016, 0.02, A.mat("BottleCapBlue", (.10, .20, .55), .5), 16)
    # centrifuge (right corner of the bench) and pipette stand (left corner): visual only
    grey = A.mat("CentrifugeGrey", (.78, .80, .82), .4, .2)
    A.box(P + "/Centrifuge/Body", (-0.18, 0.60, BENCH_Z + 0.11), (0.30, 0.34, 0.22), grey, .02)
    A.prism(P + "/Centrifuge/Lid", (-0.18, 0.60, BENCH_Z + 0.225), 0.13, 0.012, A.mat("CentrifugeLid", (.25, .45, .70), .3), 32)
    A.box(P + "/Pipettes/Base", (0.60, 0.62, BENCH_Z + 0.01), (0.16, 0.10, 0.02), A.mat("PipStand", (.15, .15, .17), .5), .004)
    for i in range(3):
        A.prism(P + f"/Pipettes/P{i}", (0.56 + 0.04 * i, 0.62, BENCH_Z + 0.16), 0.008, 0.26, A.mat("PipetteBody", (.88, .88, .86), .4), 12)
    lamp = A.mat("LabLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.2, 9.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    for name, asset, xy, yaw in [("Stool", "stool_a01", (1.25, -0.95), 30.0), ("Bin", "trashcan_a02", (1.35, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    return info


def add_bench(A, spec):
    """Epoxy lab bench (x -0.34..0.80, y -0.48..0.78; the tool station stands beyond its -y end) with white cabinets,
    the robot on a riser plate."""
    top = A.mat("EpoxyBenchGrey", (.20, .22, .24), .35, .05)
    frame = A.mat("BenchFrameWhite", (.86, .87, .86), .45, .2)
    x0, x1, y0, y1 = -0.34, 0.80, -0.48, 0.78
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BENCH_Z - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BENCH_Z - 0.16), frame, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for i, yy in enumerate((-0.30, 0.0, 0.30, 0.60)):
        A.box(ROOT + f"/Bench/Drawer{i}", (x1 - 0.018, yy, BENCH_Z - 0.16), (0.006, 0.26, 0.16), A.mat("DrawerFront", (.80, .82, .84), .4), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"bench_xy": [x0, x1, y0, y1]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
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


def bar_points(n=16):
    """The bar in its own frame (origin at its middle, x along it): a cylinder 8 mm across, 25 mm long, its ends
    rounded a little (a convex hull)."""
    pts = []
    for x, r in ((-BAR_L / 2, BAR_R * 0.6), (-BAR_L / 2 + 0.002, BAR_R), (BAR_L / 2 - 0.002, BAR_R), (BAR_L / 2, BAR_R * 0.6)):
        for k in range(n):
            a = 2 * math.pi * k / n
            pts.append([x, r * math.cos(a), r * math.sin(a)])
    return pts


def add_task(A, spec):
    """The stirrer (static), the flask on it (static: its floor and a ring of wall sectors), the towel (static), the bar
    (a rigid body)."""
    f = spec["flask"]; fx, fy = f["center_xy"]; base = f["base_z"]; PS = ROOT + "/Stirrer"; PF = ROOT + "/Flask"
    white = A.mat("StirrerWhite", (.90, .91, .92), .35); plate = A.mat("StirrerPlate", (.78, .80, .82), .25, .6)
    knob = A.mat("KnobBlack", (.05, .05, .06), .5); led = A.mat("StirLed", (.2, .7, .3), .3, 0, emissive=(0.4, 2.5, 0.8))
    X, Y, Z = STIRRER
    lo, hi = (fx - X / 2 - 0.04, fy - Y / 2, BT), (fx + X / 2, fy + Y / 2, base - 0.004)
    _hull(A, PS + "/BodyCol", _box(lo, (hi[0], hi[1], base)), pm=A.pmat("stirrer", .5, .45)); _hull(A, PS + "/Body", _box(lo, hi), white)
    _hull(A, PS + "/Plate", _box((fx - X / 2, fy - Y / 2, base - 0.004), (fx + X / 2, fy + Y / 2, base)), plate)
    for k, dy in enumerate((-0.04, 0.04)):
        A.box(PS + f"/Knob{k}", (fx - X / 2 - 0.046, fy + dy, BT + 0.03), (0.012, 0.022, 0.022), knob, .005)
    A.box(PS + "/Led", (fx - X / 2 - 0.0405, fy, BT + 0.048), (0.002, 0.008, 0.004), led, .0005)
    # the flask: static, its frame at its foot's middle
    A.xform(PF, (fx, fy, base), 0.0)
    pm = A.pmat("flask_glass", .35, .3)
    glass = A.mat("FlaskGlass", (.86, .93, .96), .04, opacity=0.22); mark = A.mat("FlaskMark", (.95, .95, .95), .5)
    prof = [(FL_R0 - FL_T, FL_R0, FL_FLOOR), (FL_R0 - FL_T, FL_R0, 0.012), (FL_RN - FL_T, FL_RN, FL_SHOULDER), (FL_RN - FL_T, FL_RN, FL_H)]
    _hull(A, PF + "/FloorCol", _prism(_poly(FL_R0, 32), 0.0, FL_FLOOR), pm=pm)
    _shell(A, PF + "/WallCol", prof, 32, pm=pm)
    _hull(A, PF + "/Floor", _prism(_poly(FL_R0, 48), 0.0, FL_FLOOR), glass)
    _shell(A, PF + "/Wall", prof, 48, look=glass)
    _shell(A, PF + "/Lip", [(FL_RN - FL_T, FL_RN + 0.0015, FL_H - 0.004), (FL_RN - FL_T, FL_RN + 0.0015, FL_H)], 48, look=glass)
    for k in range(3):                                     # graduation marks (visual)
        z = 0.035 + 0.02 * k; r = FL_R0 + (FL_RN - FL_R0) * (z - 0.012) / (FL_SHOULDER - 0.012) + 0.0003
        A.box(PF + f"/Mark{k}", (0.0, -r, z), (0.014, 0.0005, 0.0012), mark, .0001)
    # the towel: static
    t = spec["towel"]; tx, ty = t["center_xy"]; PT = ROOT + "/Towel"
    lo, hi = (tx - TOWEL[0] / 2, ty - TOWEL[1] / 2, BT), (tx + TOWEL[0] / 2, ty + TOWEL[1] / 2, BT + TOWEL[2])
    _hull(A, PT + "/Col", _box(lo, hi), pm=A.pmat("towel", .7, .6)); _hull(A, PT + "/Sheet", _box(lo, hi), A.mat("PaperTowel", (.95, .95, .93), .95))
    for k in range(3):
        A.box(PT + f"/Emboss{k}", (tx, ty - 0.05 + 0.05 * k, BT + TOWEL[2] + 0.0001), (TOWEL[0] - 0.02, 0.002, 0.0002), A.mat("TowelEmboss", (.90, .90, .88), .95), .0001)
    # the bar: a rigid body, its frame at its middle, x along it
    b = spec["bar"]; PB = PARTS["bar"]
    bp = S._rigid(A, PB, tuple(float(v) for v in b["pos"]), float(b["yaw_deg"]), BAR_MASS)
    UsdPhysics.MassAPI(bp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, 0.0))
    UsdPhysics.MassAPI(bp).CreateDiagonalInertiaAttr(Gf.Vec3f(6.4e-8, 4.5e-7, 4.5e-7))
    _hull(A, PB + "/Col", bar_points(), pm=A.pmat("ptfe", BAR_MU, BAR_MU - 0.05), offset=0.0002)
    _hull(A, PB + "/Body", bar_points(24), A.mat("PTFEWhite", (.96, .96, .95), .35))
    A.prism(PB + "/PivotRing", (0.0, 0.0, 0.0), BAR_R + 0.0004, 0.002, A.mat("PTFERing", (.88, .88, .86), .4), 24, axis="X")
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PB)).CreateAngularDampingAttr(1.0)
    return {"stirrer": PS, "flask": PF, "towel": PT, "bar": PB}


def _quat_z(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))


def post_build(H, spec):
    """Declared mechanism: the stirrer's magnet, a fixed joint world -> bar at its pose (breakForce = the hidden hold,
    breakTorque = the hold x 10 mm)."""
    stage = H["stage"]; b = spec["bar"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, MAGNET_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["bar"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in b["pos"]])); k.CreateLocalRot0Attr().Set(_quat_z(b["yaw_deg"]))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(b["hold_N"])); k.CreateBreakTorqueAttr(float(b["hold_N"]) * 0.010)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"magnet": MAGNET_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Flask" in p: return "flask"
    if "/Stirrer" in p: return "stirrer"
    if "/Towel" in p: return "towel"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])




def bar_geom(spec, st):
    """The bar: its middle, its axis (world), its lowest and highest points, in the flask or not (its middle within the
    flask's foot radius of its axis and under its mouth), on the towel or not (its middle within 70 mm of the towel's
    centre, its lowest point within 2 mm of the towel's top)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    pts = [c + R @ np.array(p) for p in bar_points(8)]
    low = float(min(p[2] for p in pts)); top = float(max(p[2] for p in pts))
    f = spec["flask"]; t = spec["towel"]
    in_flask = bool(math.hypot(c[0] - f["center_xy"][0], c[1] - f["center_xy"][1]) < FL_R0 and c[2] < f["mouth_z"])
    r = math.hypot(c[0] - t["center_xy"][0], c[1] - t["center_xy"][1])
    on_towel = bool(r * 1000 <= ON_TOL["r_mm"] and low - t["top_z"] <= ON_TOL["up_mm"] / 1000)
    return {"c": c, "axis": R[:, 0], "low": low, "top": top, "in_flask": in_flask, "on_towel": on_towel, "towel_r": r,
            "up": float(c[2] - spec["bar"]["pos"][2])}


def extra_state(env):
    """30 Hz: bar_free (latched: it rose 3 mm), bar_out (latched: its lowest point rose above the flask's mouth),
    bar_in_flask, bar_on_towel, bar_towel_r_mm, bar_low_z. Events: bar_free, bar_out, bar_on_towel."""
    st = getattr(env, "_sb", None)
    if st is None:
        st = env._sb = {"free": False, "out": False, "towel": False}
    g = bar_geom(env.spec, env.part_state("bar"))
    if not st["free"] and g["up"] > 0.003:
        st["free"] = True
        env.event("bar_free", label="the magnet lets the bar go")
    if not st["out"] and g["low"] > env.spec["flask"]["mouth_z"]:
        st["out"] = True
        env.event("bar_out", label="the bar is out of the flask")
    if not st["towel"] and g["on_towel"]:
        st["towel"] = True
        env.event("bar_on_towel", label="the bar lies on the towel")
    return {"bar_free": bool(st["free"]), "bar_out": bool(st["out"]), "bar_in_flask": g["in_flask"], "bar_on_towel": g["on_towel"],
            "bar_towel_r_mm": round(1000 * g["towel_r"], 2), "bar_low_z": round(g["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the stirrer's magnet is a fixed joint world -> bar, breakForce = the hidden hold, breakTorque = the hold x "
                    "10 mm; nothing changes it at run time. The stirrer, the flask and the towel are static. No pose writes to parts."}


def hud(env):
    try:
        g = bar_geom(env.spec, env.part_state("bar"))
        where = "in the flask" if g["in_flask"] else ("on the towel" if g["on_towel"] else "out")
        return f"Measured: stir bar {where} · {1000 * (g['low'] - env.spec['flask']['floor_z']):.0f} mm above the flask's floor"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("bar"); g = bar_geom(sp, st)
    objs = {"stir_bar": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                         "axis_xyz": np.round(g["axis"], 4).tolist(), "radius_m": BAR_R, "length_m": BAR_L, "mass_kg": BAR_MASS,
                         "in_flask": g["in_flask"], "on_towel": g["on_towel"], "lowest_z": round(g["low"], 5),
                         "note": "pos = its middle; axis_xyz runs along it; PTFE (slippery); held by the stirrer's magnet until "
                                 "pulled harder than it holds (not reported)"}}
    f = sp["flask"]; t = sp["towel"]
    fx = {"flask": {"center_xy": f["center_xy"], "floor_z": f["floor_z"], "mouth_z": f["mouth_z"], "neck_inner_r_m": f["neck_r"],
                    "foot_outer_r_m": FL_R0, "shoulder_z": round(f["base_z"] + FL_SHOULDER, 5),
                    "note": "a 250 mL Erlenmeyer: a cone from its foot up to its shoulder, then a straight neck up to its mouth"},
          "stirrer": {"center_xy": f["center_xy"], "top_z": f["base_z"], "size_m": list(STIRRER)},
          "towel": {"center_xy": t["center_xy"], "top_z": t["top_z"], "size_m": list(TOWEL[:2])},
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
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "flask_top": ((0.54, 0.04, BT + 0.60), (0.52, 0.08, BT + 0.07), 22.0),     # down the neck
        "towel": ((0.55, -0.48, BT + 0.30), (0.42, -0.22, BT + 0.01), 30.0),
    }
