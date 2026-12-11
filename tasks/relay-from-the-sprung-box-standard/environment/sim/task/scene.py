"""Scene module of the RoboDIY Exam task relay-from-the-sprung-box (Isaac Sim 5.1, two arms).

Take the spare relay out of the steel box into the tray, and leave the box closed.

A maintenance bay in a warehouse (concrete floor, block wall, steel shelving). Two Franka arms stand side by side on a
steel fitter's bench (right arm /World/Franka at y = -0.32, left arm /World/Franka2 at y = +0.32, both facing +x;
robodiy_sim.bimanual), each with its own tool station. In front of them, between the arms, stands a steel box (160 x
220 x 50 mm, static) with a spare relay (20 x 20 x 28 mm, 40 g) loose on its floor. Its lid (6 mm thick) closes flush
inside the walls, 0.5 mm from them all round, hinged at the back (+x) and sprung shut: let go, it closes from any
angle. Nothing of it sticks out; the only way under its front edge is a pry notch 4 mm wide and 12 mm deep in the
front wall, far narrower than the stock fingertips (9 x 26 mm). How hard the spring pulls is hidden.

Coordinates: metres, Z up; bench top z = 0.80, the arms' bases on riser plates at z = 0.812. Everything a part can
touch is a real PhysX collider (the bench, the box's walls and floor round the notch, the tray; the lid and the relay are
rigid bodies); the bay around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the lid's hinge is a revolute joint world -> lid about the y
axis at the back wall's top inner edge (0 to 100 deg; opening lifts the front), with an angular spring drive (target 0
at the closed stop; stiffness = the hidden closing torque at 75 deg / 75 deg). The lid's collisions with the box are
filtered (the hinge guides it; it closes onto the stop, flush with the walls).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "relay-from-the-sprung-box"
TITLE = "Relay from the sprung box"
GOAL = "Take the spare relay out of the steel box into the tray, and leave the box closed."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 67000
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · the lid's spring = declared hinge drive (its torque is hidden)"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: how hard the lid's spring pulls."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.45, -0.70, 1.40), (0.45, 0.0, 0.88), 28.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
PARTS = {"lid": ROOT + "/Lid", "relay": ROOT + "/Relay"}
SEALABLE = {"lid": False, "relay": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HINGE_J = ROOT + "/Mech/LidHinge"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BOX = (0.160, 0.220, 0.050)                   # the box outside: x, y, height
WALL, FLOOR = 0.004, 0.004
GAP = 0.0005                                  # lid to wall, all round
LID_T, LID_MASS = 0.006, 0.25
NOTCH_Y, NOTCH_W, NOTCH_D = -0.080, 0.004, 0.012   # the pry notch in the front wall: place (box frame), width, depth
OPEN_MAX = 100.0
T75 = (1.0, 1.6)                              # the spring's closing torque at 75 deg (N m; hidden)
RELAY = (0.020, 0.020, 0.028)
RELAY_MASS = 0.040
TRAY = (0.090, 0.090, 0.020)
TRAY_WALL = 0.003


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.50 + j(0.015), 0.0 + j(0.015)
    rx, ry = -0.030 + j(0.008), 0.065 + j(0.008)                    # the relay on the box's floor (box frame)
    tx, ty = 0.36 + j(0.010), 0.25 + j(0.010)
    t75 = float(rng.uniform(*T75))           # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + BOX[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, -0.32, BT + 0.012],
        "clear_top_z": top + 0.20,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "box": {"center_xy": r5([bx, by]), "size": list(BOX), "wall": WALL, "floor_top_z": round(BT + FLOOR, 5), "top_z": round(top, 5),
                "inner_x": r5([bx - BOX[0] / 2 + WALL, bx + BOX[0] / 2 - WALL]), "inner_y": r5([by - BOX[1] / 2 + WALL, by + BOX[1] / 2 - WALL]),
                "notch": {"center_xyz": r5([bx - BOX[0] / 2 + WALL / 2, by + NOTCH_Y, top]), "width": NOTCH_W, "depth": NOTCH_D}},
        "lid": {"size": [round(BOX[0] - 2 * WALL - 2 * GAP, 5), round(BOX[1] - 2 * WALL - 2 * GAP, 5), LID_T], "mass": LID_MASS,
                "hinge_xyz": r5([bx + BOX[0] / 2 - WALL, by, top]), "open_max_deg": OPEN_MAX,
                "torque75_Nm": round(t75, 4), "stiffness_Nm_per_deg": round(t75 / 75.0, 6)},
        "relay": {"xy": r5([bx + rx, by + ry]), "size": list(RELAY), "mass": RELAY_MASS, "bottom_z": round(BT + FLOOR, 5)},
        "tray": {"center_xy": r5([tx, ty]), "size": list(TRAY), "wall": TRAY_WALL, "floor_top_z": round(BT + TRAY_WALL, 5),
                 "top_z": round(BT + TRAY[2], 5)},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["lid.torque75_Nm (how hard the lid's spring pulls it shut)"],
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
def add_task(A, spec):
    """The steel box (static walls and floor, a pry notch in the front wall), its lid (a rigid body on the declared
    sprung hinge, post_build), the relay (a free rigid body on the box's floor) and the parts tray (static)."""
    b = spec["box"]; bx, by = b["center_xy"]; X, Y, H = BOX; top = b["top_z"]
    steel = A.mat("BoxSteelBlue", (.16, .30, .46), .4, .6); lidm = A.mat("LidSteelBlue", (.20, .35, .52), .38, .6)
    inner = A.mat("BoxInnerGrey", (.55, .57, .58), .5, .3); warn = A.mat("WarnYellow", (.90, .72, .08), .5)
    black = A.mat("RelayBlack", (.04, .04, .05), .5); white = A.mat("LabelWhite", (.92, .92, .90), .6)
    pm = A.pmat("box_steel", .45, .4)
    P = ROOT + "/Box"
    x0, x1, y0, y1 = bx - X / 2, bx + X / 2, by - Y / 2, by + Y / 2
    ny = by + NOTCH_Y

    def wall(n, lo, hi, z0, z1, mat=steel):
        c = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, BT + (z0 + z1) / 2); sz = (hi[0] - lo[0], hi[1] - lo[1], z1 - z0)
        A.collider_box(P + f"/Col/{n}", c, sz, pm, .0003)
        A.box(P + f"/Vis/{n}", c, sz, mat, .0005)
    wall("Floor", (x0, y0), (x1, y1), 0.0, FLOOR, inner)
    wall("Back", (x1 - WALL, y0), (x1, y1), FLOOR, H)
    wall("SideN", (x0, y0), (x1 - WALL, y0 + WALL), FLOOR, H)
    wall("SideP", (x0, y1 - WALL), (x1 - WALL, y1), FLOOR, H)
    wall("FrontA", (x0, y0 + WALL), (x0 + WALL, ny - NOTCH_W / 2), FLOOR, H)
    wall("FrontB", (x0, ny + NOTCH_W / 2), (x0 + WALL, y1 - WALL), FLOOR, H)
    wall("FrontNotch", (x0, ny - NOTCH_W / 2), (x0 + WALL, ny + NOTCH_W / 2), FLOOR, H - NOTCH_D)
    A.box(P + "/Vis/Warn", (x0 - 0.0002, by + 0.030, BT + H * 0.55), (0.0004, 0.060, 0.016), warn, .0001)
    A.box(P + "/Vis/HingeBar", (x1 - WALL / 2, by, top + 0.002), (WALL + 0.002, Y - 0.03, 0.004), A.mat("HingeSteel", (.62, .64, .66), .3, .9), .001)
    # ---- the lid: a rigid body (origin = the middle of its top face), on the declared sprung hinge
    L = PARTS["lid"]; lx, ly, lz = spec["lid"]["size"]
    lp = S._rigid(A, L, (bx, by, top), 0.0, LID_MASS)
    A.collider_box(L + "/Col", (0.0, 0.0, -LID_T / 2), (lx, ly, LID_T), pm, .0003)
    A.box(L + "/Vis", (0.0, 0.0, -LID_T / 2), (lx, ly, LID_T), lidm, .0008)
    A.box(L + "/Sticker", (-0.020, 0.0, 0.0001), (0.060, 0.090, 0.0002), warn, .0001)
    A.box(L + "/StickerText", (-0.020, 0.0, 0.0002), (0.010, 0.060, 0.0002), black, .0001)
    UsdPhysics.FilteredPairsAPI.Apply(lp).CreateFilteredPairsRel().SetTargets([Sdf.Path(P)])       # the hinge guides it
    # ---- the relay: a free rigid body (origin = the middle of its underside) on the box's floor
    R = PARTS["relay"]; rx, ry = spec["relay"]["xy"]
    S._rigid(A, R, (rx, ry, spec["relay"]["bottom_z"]), 0.0, RELAY_MASS)
    A.collider_box(R + "/Col", (0.0, 0.0, RELAY[2] / 2), RELAY, A.pmat("relay_pbt", .5, .45), .0003)
    A.box(R + "/Vis", (0.0, 0.0, RELAY[2] / 2), RELAY, black, .0008)
    A.box(R + "/Label", (-RELAY[0] / 2 - 0.0001, 0.0, RELAY[2] * 0.6), (0.0002, 0.014, 0.010), white, .00005)
    # ---- the parts tray (static), in front of the left arm
    t = spec["tray"]; tx, ty = t["center_xy"]; TX, TY, TH = TRAY; w = TRAY_WALL
    T = ROOT + "/Tray"; tm = A.mat("TrayOrange", (.85, .40, .06), .5); pt = A.pmat("tray_pp", .5, .45)
    for n, c, sz in (("Floor", (tx, ty, BT + w / 2), (TX, TY, w)),
                     ("Xn", (tx - TX / 2 + w / 2, ty, BT + TH / 2), (w, TY, TH)), ("Xp", (tx + TX / 2 - w / 2, ty, BT + TH / 2), (w, TY, TH)),
                     ("Yn", (tx, ty - TY / 2 + w / 2, BT + TH / 2), (TX - 2 * w, w, TH)), ("Yp", (tx, ty + TY / 2 - w / 2, BT + TH / 2), (TX - 2 * w, w, TH))):
        A.collider_box(T + f"/Col{n}", c, sz, pt, .0003)
        A.box(T + f"/Vis{n}", c, sz, tm, .0008)
    return {"box": P, "lid": L, "relay": R, "tray": T}


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual); then the declared
    mechanism: the lid's hinge = a revolute joint world -> lid about y at the back wall's top inner edge (0 to 100 deg),
    with an angular spring drive toward 0 (the closed stop) of stiffness = hidden torque at 75 deg / 75."""
    from robodiy_sim import bimanual as BIM
    info = dict(BIM.add_second_arm(H, spec, None))
    stage = H["stage"]; ld = spec["lid"]; hx, hy, hz = ld["hinge_xyz"]; bx, by = spec["box"]["center_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    h = UsdPhysics.RevoluteJoint.Define(stage, HINGE_J)
    h.GetBody1Rel().SetTargets([Sdf.Path(PARTS["lid"])])
    h.CreateAxisAttr("Y"); h.CreateLowerLimitAttr(0.0); h.CreateUpperLimitAttr(OPEN_MAX)
    h.CreateLocalPos0Attr(Gf.Vec3f(float(hx), float(hy), float(hz))); h.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    h.CreateLocalPos1Attr(Gf.Vec3f(float(hx - bx), float(hy - by), 0.0)); h.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    d = UsdPhysics.DriveAPI.Apply(h.GetPrim(), "angular")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(ld["stiffness_Nm_per_deg"])); d.CreateDampingAttr(0.002)
    d.CreateTargetPositionAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(h.GetPrim())
    h.CreateCollisionEnabledAttr(False); h.CreateJointEnabledAttr(True)
    info["lid_hinge"] = HINGE_J
    return info


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Tray" in p: return "tray"
    if "/Box" in p: return "box"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def lid_angle(st):
    """How far the lid is open (deg): its front's direction above the -x axis, about the hinge."""
    d = _R(st["quat_wxyz"]) @ np.array([-1.0, 0.0, 0.0])
    return math.degrees(math.atan2(float(d[2]), float(-d[0])))


def relay_geom(spec, st):
    """The relay now: its bottom's middle, tilt (deg), inside the box's walls and below its top, distance from the tray's
    centre (m) and its bottom above the tray's floor (m)."""
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    c = p + R @ np.array([0.0, 0.0, RELAY[2] / 2])
    b = spec["box"]; t = spec["tray"]
    in_box = bool(b["inner_x"][0] < c[0] < b["inner_x"][1] and b["inner_y"][0] < c[1] < b["inner_y"][1] and c[2] < b["top_z"])
    d_tray = float(np.hypot(c[0] - t["center_xy"][0], c[1] - t["center_xy"][1]))
    return {"pos": p, "c": c, "tilt": tilt, "in_box": in_box, "d_tray": d_tray, "up_tray": float(p[2] - t["floor_top_z"]),
            "above_box": float(p[2] - b["top_z"])}


def extra_state(env):
    """30 Hz: lid_deg (how far the lid is open), relay_in_box, relay_out (latched: its bottom 5 mm above the box's top, or
    its middle outside the walls), relay_tray_r_mm (its middle from the tray's centre), relay_tray_up_mm (its bottom above
    the tray's floor), relay_tilt_deg; the events lid_opened (45 deg), relay_out."""
    st = getattr(env, "_rb", None)
    if st is None:
        st = env._rb = {"out": False, "opened": False}
    a = lid_angle(env.part_state("lid")); g = relay_geom(env.spec, env.part_state("relay"))
    if not st["opened"] and a > 45.0:
        st["opened"] = True
        env.event("lid_opened", deg=round(a, 1), label="the lid is open")
    if not st["out"] and (g["above_box"] > 0.005 or not g["in_box"]):
        st["out"] = True
        env.event("relay_out", label="the relay is out of the box")
    return {"lid_deg": round(a, 2), "relay_in_box": g["in_box"], "relay_out": bool(st["out"]),
            "relay_tray_r_mm": round(1000.0 * g["d_tray"], 2), "relay_tray_up_mm": round(1000.0 * g["up_tray"], 2),
            "relay_tilt_deg": round(g["tilt"], 2)}


def hud(env):
    try:
        a = lid_angle(env.part_state("lid")); g = relay_geom(env.spec, env.part_state("relay"))
        where = "in the box" if g["in_box"] else f"{1000 * g['d_tray']:.0f} mm from the tray's centre"
        return f"Measured: lid {a:.0f} deg open (sprung shut) · relay {where}"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    p = np.asarray(env.part_state("relay")["pos"], float)
    return p + np.array([0.0, 0.0, RELAY[2]])


def privileged_observation(env):
    sp = env.spec; b = sp["box"]; ld = sp["lid"]; t = sp["tray"]
    ls = env.part_state("lid"); rs = env.part_state("relay")
    a = lid_angle(ls); R = _R(ls["quat_wxyz"]); lp = np.asarray(ls["pos"], float)
    front = lp + R @ np.array([-ld["size"][0] / 2, 0.0, -LID_T])
    objs = {"lid": {"pos": np.round(lp, 5).tolist(), "quat_wxyz": np.round(ls["quat_wxyz"], 5).tolist(), "open_deg": round(a, 2),
                    "front_edge_underside_mid_xyz": np.round(front, 5).tolist(), "size_m": ld["size"], "mass_kg": LID_MASS,
                    "note": "pos = the middle of the lid's top face (flush with the box's top while closed); it turns about "
                            "hinge_xyz (axis y; opening lifts its front, -x); a spring pulls it shut from any angle; how hard "
                            "is not reported"},
            "relay": {"pos": np.round(rs["pos"], 5).tolist(), "quat_wxyz": np.round(rs["quat_wxyz"], 5).tolist(),
                      "size_m": list(RELAY), "mass_kg": RELAY_MASS,
                      "note": "pos = the middle of the relay's underside; a loose spare relay (PBT case, mu 0.5)"}}
    fx = {"box": {"center_xy": b["center_xy"], "outer_size_m": list(BOX), "wall_m": WALL, "floor_top_z": b["floor_top_z"],
                  "top_z": b["top_z"], "inner_x": b["inner_x"], "inner_y": b["inner_y"], "lid_gap_m": GAP,
                  "notch": b["notch"], "hinge_xyz": ld["hinge_xyz"], "open_max_deg": OPEN_MAX,
                  "note": "static steel box; the lid closes flush inside its walls; the only access under the lid's front edge "
                          "is the notch in the front wall (center_xyz = the middle of the notch's mouth in the top of the wall)"},
          "tray": {"center_xy": t["center_xy"], "outer_size_m": list(TRAY), "wall_m": TRAY_WALL, "floor_top_z": t["floor_top_z"],
                   "top_z": t["top_z"]},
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
    """The bay's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance cell would have them; they do not
    follow the seed. The wrist cameras on the hands are added by the platform (wrist, wrist_left)."""
    return {
        "overview": MAIN_CAM,
        "box": ((0.95, 0.10, BT + 0.45), (0.50, 0.0, BT + 0.05), 28.0),     # the box from the far side, above
        "tray": ((0.70, 0.45, BT + 0.30), (0.38, 0.22, BT + 0.02), 26.0),   # the tray and the space above it
    }
