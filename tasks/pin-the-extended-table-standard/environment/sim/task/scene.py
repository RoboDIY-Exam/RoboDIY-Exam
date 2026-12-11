"""Scene module of the RoboDIY Exam task pin-the-extended-table (Isaac Sim 5.1, two arms).

Pull the saw table's extension out to its stop mark and lock it there with its pin.

A maintenance bay in a warehouse. Two Franka arms stand side by side on a steel fitter's bench (right arm /World/Franka
at y = -0.32, left arm /World/Franka2 at y = +0.32, both facing +x; robodiy_sim.bimanual), each with its own tool
station. Between them stands the steel table of a band saw (200 x 160 x 60 mm, static). Its extension plate (180 x 120
x 8 mm, 0.6 kg, oiled: friction 0.1) lies on it between two rails whose lips cover its edges; a spring pulls it in
(hidden: 30-50 N at full extension). Its only handle is a slot 5 mm wide and 40 mm long through the plate near its
front edge, narrower than a fingertip (9 mm). Pulled out 100 mm, a 9.5 mm square hole in it lines up with one in the
table: a locking pin (8 mm across, 40 mm long under a head 16 mm across), standing in its holder on the bench in front
of the left arm, goes down through both and holds the extension out against its spring. One arm has to hold the
extension out while the other puts the pin in.

Coordinates: metres, Z up; bench top z = 0.80, the arms' bases on riser plates at z = 0.812. Everything a tool, the
plate or the pin can touch is a real PhysX collider (the bench, the table round its pin hole, the rails, the pin
holder: static; the plate and the pin: rigid bodies); the bay around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the extension's slide, a D6 joint world -> plate along x from
0 (in) to 105 mm out (toward -x), every other axis locked, with a linear spring drive toward 0 (stiffness = the hidden
force at 100 mm / 0.1 m, damping 30 N s/m).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "pin-the-extended-table"
TITLE = "Pin the extended table"
GOAL = "Pull the saw table's extension out to its stop mark and lock it there with its pin."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 77000
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · the extension's spring = declared slide drive (its force is hidden)"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: how hard the extension's spring pulls."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.45, -0.70, 1.40), (0.45, 0.0, 0.88), 28.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
PARTS = {"plate": ROOT + "/Extension", "pin": ROOT + "/Pin"}
SEALABLE = {"plate": False, "pin": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SLIDE_J = ROOT + "/Mech/ExtensionSlide"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

TABLE = (0.200, 0.160, 0.060)                 # the saw table: x, y, height
EXT = (0.180, 0.120, 0.008)                   # the extension plate
EXT_MASS, EXT_MU = 0.60, 0.10
EXT_IN_X = 0.005                              # the plate's middle from the table's middle, pushed in
OUT, OUT_MAX = 0.100, 0.105                   # the stop mark; the slide's end
SLOT = (0.005, 0.040, 0.012)                  # the handle slot: across (x), long (y), its middle from the plate's front edge
HOLE = 0.0095                                 # the square pin holes
HOLE_EXT = (0.025, 0.035)                     # the plate's hole (plate frame)
HOLE_TBL = (-0.070, 0.035)                    # the table's hole (table frame): the plate's, 100 mm out
RAIL = (0.004, 0.0115, 0.003)                 # the rails: width, height above the table, their lips' reach over the plate
RUN = (0.010, 0.001)                          # the runners the plate rides on (under its long edges): width, height
SPRING = (30.0, 50.0)                         # the spring's pull at 100 mm (N; hidden)
PIN_R, PIN_L = 0.004, 0.040                   # the pin's shaft
HEAD_R, HEAD_H = 0.008, 0.006                 # its head
PIN_MASS = 0.040
HOLDER = (0.040, 0.040, 0.030)                # the pin's holder on the bench; its hole 10 mm square, down to the bench


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    tx, ty = 0.53 + j(0.012), 0.0 + j(0.012)
    hx, hy = 0.37 + j(0.010), 0.26 + j(0.010)
    force = float(rng.uniform(*SPRING))                              # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + TABLE[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, -0.32, BT + 0.012],
        "clear_top_z": top + 0.20,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "table": {"center_xy": r5([tx, ty]), "size": list(TABLE), "top_z": round(top, 5),
                  "hole_xy": r5([tx + HOLE_TBL[0], ty + HOLE_TBL[1]]), "hole": HOLE},
        "plate": {"in_center_xy": r5([tx + EXT_IN_X, ty]), "size": list(EXT), "mass": EXT_MASS, "mu": EXT_MU, "out": OUT, "out_max": OUT_MAX,
                  "slot": list(SLOT), "hole_local_xy": list(HOLE_EXT), "spring_N_at_out": round(force, 3),
                  "stiffness_N_per_m": round(force / OUT, 3)},
        "pin": {"holder_xy": r5([hx, hy]), "shaft": [PIN_R, PIN_L], "head": [HEAD_R, HEAD_H], "mass": PIN_MASS,
                "bottom_z": BT, "head_under_z": round(BT + PIN_L, 5)},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["plate.spring_N_at_out (how hard the extension's spring pulls it in, at the stop mark)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.40, 0.95], "y": [-1.10, 1.10], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    saved_root = S.ROOT
    try:   # second station (left arm): same builder under its own prim path
        S.ROOT = ROOT + "/Left"
        info["station_left"] = S.add_station(A, {"station": spec["station_left"]})
    finally:
        S.ROOT = saved_root
    info["task"] = add_task(A, spec)
    return info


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
    """Steel fitter's bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a 40 mm steel-
    plated top on welded square legs, a lower shelf, a bench vice at its far corner (visual), the arms on riser plates."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.36, .38, .40), .38, .85)
    frame = A.mat("BenchFrameGrey", (.20, .30, .38), .5, .4)
    x0, x1, y0, y1 = -0.34, 0.80, -0.78, 0.78
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), top, .003, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("bench_steel", .5, .45))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .04, x1 - .04]:
        for y in [y0 + .04, 0.0, y1 - .04]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.04) / 2), (0.05, 0.05, BT - 0.04), frame, .003)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), frame, .002)
    for nm_, by in (("RiserR", -0.32), ("RiserL", 0.32)):
        A.box(P + "/" + nm_, (0.0, by, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    # bench vice at the far +y corner (visual only)
    V = P + "/Vice"; vx, vy = 0.64, 0.62
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- the task parts
def _circle(n, r, z, x=0.0, y=0.0):
    return [[x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n), z] for k in range(n)]


def _boxes_round_hole(A, P, cx, cy, sx, sy, z0, z1, hx, hy, h, mat, pm, vis=True):
    """Four boxes covering the rectangle (cx, cy, sx, sy) from z0 to z1 round a square hole h wide at (hx, hy)."""
    x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
    a0, a1, b0, b1 = hx - h / 2, hx + h / 2, hy - h / 2, hy + h / 2
    zc, zh = (z0 + z1) / 2, z1 - z0
    for n_, (xa, xb, ya, yb) in {"A": (x0, a0, y0, y1), "B": (a1, x1, y0, y1), "C": (a0, a1, y0, b0), "D": (a0, a1, b1, y1)}.items():
        if xb - xa < 1e-6 or yb - ya < 1e-6:
            continue
        c_, s_ = ((xa + xb) / 2, (ya + yb) / 2, zc), (xb - xa, yb - ya, zh)
        if vis:
            A.box(f"{P}{n_}", c_, s_, mat, .0005)
        A.collider_box(f"{P}{n_}Col", c_, s_, pm, .0004)


def add_task(A, spec):
    """The saw table (static, round its pin hole; the blade guard and the motor visual), the rails with their lips, the
    extension plate (a rigid body, origin = the middle of its underside: the front strip, the slot's sides, the rest round
    its pin hole; the stop mark), the pin holder and the pin (a rigid body, origin = the middle of its head's underside)."""
    t = spec["table"]; tx, ty = t["center_xy"]; top = t["top_z"]; X, Y, H = TABLE; hx, hy = t["hole_xy"]
    steel = A.mat("SawTableSteel", (.62, .64, .66), .35, .85); paint = A.mat("SawBlue", (.10, .25, .55), .45, .2)
    dark = A.mat("SawDark", (.08, .08, .09), .5, .3); pm = A.pmat("table_steel", .3, .25)
    P = ROOT + "/Table"
    _boxes_round_hole(A, P + "/Block", tx, ty, X, Y, BT, top, hx, hy, HOLE, steel, pm)
    A.box(P + "/Stand", (tx + 0.02, ty, BT - 0.0001), (X - 0.04, Y - 0.02, 0.0002), paint, .0001)
    A.box(P + "/Motor", (tx + X / 2 + 0.05, ty - 0.03, BT + 0.06), (0.10, 0.08, 0.12), paint, .01)
    A.box(P + "/Guard", (tx + 0.04, ty - Y / 2 - 0.01, top + 0.05), (0.06, 0.02, 0.10), A.mat("GuardYellow", (.85, .65, .05), .5), .004)
    for k, s_ in enumerate((-1, 1)):
        yr = ty + s_ * (EXT[1] / 2 + 0.0005 + RAIL[0] / 2)
        A.box(P + f"/Rail{k}", (tx, yr, top + RAIL[1] / 2), (X, RAIL[0], RAIL[1]), dark, .0005)
        A.collider_box(P + f"/Rail{k}Col", (tx, yr, top + RAIL[1] / 2), (X, RAIL[0], RAIL[1]), pm, .0004)
        yl = ty + s_ * (EXT[1] / 2 + 0.0005 - RAIL[2] / 2)
        A.box(P + f"/Lip{k}", (tx, yl, top + RAIL[1] - 0.001), (X, RAIL[2] + 0.001, 0.002), dark, .0003)
        A.collider_box(P + f"/Lip{k}Col", (tx, yl, top + RAIL[1] - 0.001), (X, RAIL[2] + 0.001, 0.002), pm, .0003)
    for k, s_ in enumerate((-1, 1)):                                  # one seamless strip each, so the plate never meets the hole's edges
        yr = ty + s_ * (EXT[1] / 2 - RUN[0] / 2)
        A.box(P + f"/Runner{k}", (tx, yr, top + RUN[1] / 2), (X, RUN[0], RUN[1]), dark, .0002)
        A.collider_box(P + f"/Runner{k}Col", (tx, yr, top + RUN[1] / 2), (X, RUN[0], RUN[1]), pm, .0003)
    A.box(P + "/HoleShade", (hx, hy, top - 0.0003), (HOLE, HOLE, 0.0004), A.mat("HoleDark", (.02, .02, .02), .7), .0001)
    # the extension plate
    pl = spec["plate"]; E = PARTS["plate"]; ex, ey = pl["in_center_xy"]; Lx, Ly, Lt = EXT
    S._rigid(A, E, (ex, ey, top + RUN[1]), 0.0, EXT_MASS)
    pe = A.pmat("extension_oiled", EXT_MU, EXT_MU, combine="min"); em = A.mat("ExtensionSteel", (.70, .72, .74), .3, .9)
    sx0 = -Lx / 2 + SLOT[2] - SLOT[0] / 2; sx1 = sx0 + SLOT[0]
    A.box(E + "/Front", ((-Lx / 2 + sx0) / 2, 0.0, Lt / 2), (sx0 + Lx / 2, Ly, Lt), em, .0005)
    A.collider_box(E + "/FrontCol", ((-Lx / 2 + sx0) / 2, 0.0, Lt / 2), (sx0 + Lx / 2, Ly, Lt), pe, .0004)
    for k, s_ in enumerate((-1, 1)):
        yc = s_ * (SLOT[1] / 2 + (Ly - SLOT[1]) / 4)
        A.box(E + f"/SlotSide{k}", ((sx0 + sx1) / 2, yc, Lt / 2), (SLOT[0], (Ly - SLOT[1]) / 2, Lt), em, .0003)
        A.collider_box(E + f"/SlotSide{k}Col", ((sx0 + sx1) / 2, yc, Lt / 2), (SLOT[0], (Ly - SLOT[1]) / 2, Lt), pe, .0003)
    _boxes_round_hole(A, E + "/Rest", (sx1 + Lx / 2) / 2, 0.0, Lx / 2 - sx1, Ly, 0.0, Lt, HOLE_EXT[0], HOLE_EXT[1], HOLE, em, pe)
    mark = A.mat("StopMarkRed", (.85, .1, .1), .5)
    mx_ = (tx - X / 2) - (ex - OUT)                                    # over the table's front edge when 100 mm out
    A.box(E + "/StopMark", (mx_, Ly / 2 - 0.010, Lt + 0.0002), (0.002, 0.008, 0.0004), mark, .0001)
    A.box(E + "/SlotShade", ((sx0 + sx1) / 2, 0.0, 0.0002), (SLOT[0], SLOT[1], 0.0004), A.mat("SlotShadow", (.03, .03, .03), .7), .0001)
    # the pin holder and the pin
    p = spec["pin"]; px, py = p["holder_xy"]; hm = A.mat("HolderBlack", (.07, .07, .08), .5); ph = A.pmat("holder", .5, .45)
    _boxes_round_hole(A, ROOT + "/PinHolder/Block", px, py, HOLDER[0], HOLDER[1], BT, BT + HOLDER[2], px, py, 0.010, hm, ph)
    Pn = PARTS["pin"]
    S._rigid(A, Pn, (px, py, p["head_under_z"]), 0.0, PIN_MASS)
    pin_m = A.mat("PinSteel", (.80, .81, .83), .2, .95); pp = A.pmat("pin_steel", .4, .35)
    h = A.hull(Pn + "/Shaft", _circle(20, PIN_R - 0.001, -PIN_L) + _circle(20, PIN_R, -PIN_L + 0.003) + _circle(20, PIN_R, 0.0), pin_m); A.make_collider(h, pp, .0003)
    h = A.hull(Pn + "/Head", _circle(32, HEAD_R, 0.0) + _circle(32, HEAD_R, HEAD_H), pin_m); A.make_collider(h, pp, .0003)
    A.prism(Pn + "/Ring", (0.0, 0.0, HEAD_H + 0.006), 0.009, 0.002, A.mat("PinRing", (.75, .1, .1), .4), 24, axis="X")
    return {"table": P, "plate": E, "pin": Pn}


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual); then the declared
    mechanism: the extension's slide = a D6 joint world -> plate along x 0..-105 mm, every other axis locked, a linear
    spring drive toward 0 (stiffness = the hidden force at 100 mm / 0.1 m, damping 30 N s/m)."""
    from robodiy_sim import bimanual as BIM
    info = dict(BIM.add_second_arm(H, spec, None))
    stage = H["stage"]; pl = spec["plate"]; ex, ey = pl["in_center_xy"]; top = spec["table"]["top_z"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.Joint.Define(stage, SLIDE_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["plate"])])
    kp = k.GetPrim()
    for ax in ("transY", "transZ", "rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    la = UsdPhysics.LimitAPI.Apply(kp, "transX"); la.CreateLowAttr(-OUT_MAX); la.CreateHighAttr(0.0)
    d = UsdPhysics.DriveAPI.Apply(kp, "transX")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(pl["stiffness_N_per_m"])); d.CreateDampingAttr(30.0); d.CreateTargetPositionAttr(0.0)
    d.CreateMaxForceAttr(200.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(ex), float(ey), float(top + RUN[1]))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    info["slide"] = SLIDE_J
    return info


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Table" in p: return "table"
    if "/PinHolder" in p: return "holder"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def plate_out(spec, st):
    return float(spec["plate"]["in_center_xy"][0] - float(np.asarray(st["pos"], float)[0]))


def pin_geom(spec, pin_st, plate_st):
    p = np.asarray(pin_st["pos"], float); R = _R(pin_st["quat_wxyz"]); t = spec["table"]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    plate_top = float(np.asarray(plate_st["pos"], float)[2]) + EXT[2]
    return {"p": p, "tilt": tilt, "hole_r": float(np.hypot(p[0] - t["hole_xy"][0], p[1] - t["hole_xy"][1])),
            "head_up": float(p[2] - plate_top), "lift": float(p[2] - spec["pin"]["head_under_z"])}


def extra_state(env):
    """30 Hz: plate_out_mm (how far the extension is pulled out), pin_hole_r_mm (the pin's axis from the table hole's),
    pin_head_up_mm (its head's underside above the plate's top), pin_tilt_deg, pin_lift_mm (above its place in the
    holder). Events: table_out (90 mm), pin_in."""
    st = getattr(env, "_pt", None)
    if st is None:
        st = env._pt = {"out": False, "in": False}
    sp = env.spec; ps = env.part_state("plate"); g = pin_geom(sp, env.part_state("pin"), ps); o = plate_out(sp, ps)
    if not st["out"] and o > 0.090:
        st["out"] = True
        env.event("table_out", label="the extension is out")
    if not st["in"] and g["hole_r"] < 0.003 and g["head_up"] < 0.002 and g["tilt"] < 10.0:
        st["in"] = True
        env.event("pin_in", label="the pin is in")
    return {"plate_out_mm": round(1000 * o, 2), "pin_hole_r_mm": round(1000 * g["hole_r"], 2), "pin_head_up_mm": round(1000 * g["head_up"], 2),
            "pin_tilt_deg": round(g["tilt"], 2), "pin_lift_mm": round(1000 * g["lift"], 2)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the extension's slide is a D6 joint world -> plate (along x 0..-105 mm) with a linear spring drive toward 0 "
                    "(the hidden force); nothing changes it at run time; the pin holds it out by contact only. No pose writes."}


def hud(env):
    try:
        sp = env.spec; ps = env.part_state("plate"); g = pin_geom(sp, env.part_state("pin"), ps)
        return f"Measured: extension {1000 * plate_out(sp, ps):.0f} mm out · pin {1000 * g['hole_r']:.0f} mm from the hole"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return np.asarray(env.part_state("pin")["pos"], float)


def privileged_observation(env):
    sp = env.spec; t = sp["table"]; pn = sp["pin"]
    ps = env.part_state("plate"); qs = env.part_state("pin"); o = plate_out(sp, ps)
    pp = np.asarray(ps["pos"], float)
    slot_x = pp[0] - EXT[0] / 2 + SLOT[2]
    objs = {"plate": {"pos": np.round(pp, 5).tolist(), "out_m": round(o, 5), "size_m": list(EXT), "mass_kg": EXT_MASS, "friction": EXT_MU,
                      "slot_center_xyz": [round(float(slot_x), 5), round(float(pp[1]), 5), round(float(pp[2]) + EXT[2] / 2, 5)], "slot_m": [SLOT[0], SLOT[1]],
                      "hole_xy": [round(float(pp[0] + HOLE_EXT[0]), 5), round(float(pp[1] + HOLE_EXT[1]), 5)], "hole_m": HOLE,
                      "note": "pos = the middle of its underside (it rides on two 1 mm runners under its long edges); it slides out toward -x (out_m from 0 to 0.105; the stop mark at 0.100, "
                              "where its hole lies over the table's); the slot (5 x 40 mm, through the plate) is its only handle; "
                              "how hard its spring pulls it in is not reported"},
            "pin": {"pos": np.round(qs["pos"], 5).tolist(), "quat_wxyz": np.round(qs["quat_wxyz"], 5).tolist(), "shaft_m": [PIN_R, PIN_L],
                    "head_m": [HEAD_R, HEAD_H], "mass_kg": PIN_MASS,
                    "note": "pos = the middle of its head's underside; the shaft hangs 40 mm below it"}}
    fx = {"table": {"center_xy": t["center_xy"], "size_m": list(TABLE), "top_z": t["top_z"], "hole_xy": t["hole_xy"], "hole_m": HOLE,
                    "rails_lip_m": RAIL[2]},
          "pin_holder": {"center_xy": pn["holder_xy"], "size_m": list(HOLDER), "hole_m": 0.010},
          "worktop_z": BT,
          "arms": {"right": {"base_xyz": sp["arms"]["right"]["base"], "tool_station_center_xy": sp["station"]["center_xy"]},
                   "left": {"base_xyz": sp["arms"]["left"]["base"], "tool_station_center_xy": sp["station_left"]["center_xy"]}},
          "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers), on BOTH arms",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 26, "fingertip_thickness": 9, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector of each arm at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at each arm's tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 3 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The bay's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist cameras on the hands are
    added by the platform (wrist, wrist_left)."""
    return {
        "overview": MAIN_CAM,
        "table": ((0.95, 0.30, BT + 0.40), (0.48, 0.0, BT + 0.06), 30.0),
        "front": ((0.20, -0.30, BT + 0.25), (0.42, 0.0, BT + 0.06), 30.0),
    }
