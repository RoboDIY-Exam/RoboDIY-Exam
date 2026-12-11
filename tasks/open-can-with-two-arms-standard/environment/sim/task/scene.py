"""Scene module of the RoboDIY Exam task open-can-with-two-arms (Isaac Sim 5.1, two arms).

Open the drink can by its ring pull, without spilling it, and leave it standing on the counter.

A kitchen. Two Franka arms stand side by side on the counter (right arm /World/Franka at y = -0.32, left arm
/World/Franka2 at y = +0.32, both facing +x; robodiy_sim.bimanual), each with its own tool station. Between them, in
front, a full drink can (66 mm across, 118 mm tall, 0.36 kg) stands on the counter, its ring pull pointing away from
the arms (+x). The pull lies flat on the lid, below the can's rim; only the ring's far end is bent up, its underside
3 mm above the lid. Lifting the ring turns the pull about its rivet; the lid's score holds until the pull has turned
35 deg (how hard it holds is hidden), then gives way. Until then the ring's end needs 12 to 18 N to lift, far more than
the can weighs: lifted on its own, the can comes up with the ring and tips. The fingertips (9 mm thick) do not fit
under the ring's end, and the pull is slippery.

Coordinates: metres, Z up; counter top z = 0.80, the arms' bases on riser plates at z = 0.812. Everything the arms, the
tools, the can and the pull can touch is a real PhysX collider (the counter top; the can: its body and its rim; the pull:
its plate, the ring's side bars and its bent-up end); the kitchen around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the can and the pull are the two links of a floating-base
articulation (/World/Cell/Mech/CanArt: the can its root, standing loose on the counter); the pull turns on a revolute
joint at the rivet (/World/Cell/Mech/CanArt/PullHinge; 0 to 110 deg, ring end up) with a Coulomb friction torque (a
saturated velocity-0 drive): the score's hidden hold plus 0.02 N m until the pull has turned 35 deg; then the runtime
hook lowers it to 0.02 N m, once (the "pop").
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "open-can-with-two-arms"
TITLE = "Open the can with two arms"
GOAL = "Open the drink can by its ring pull without spilling it, and leave it standing on the counter."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 49000
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · ring pull = declared hinge (the score's hold hidden)"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: how hard the lid's score holds."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.00, -0.95, 1.42), (0.40, 0.0, 0.92), 24.0)
PIP_OFF = (0.12, -0.14, 0.08)
PIP_FOCAL = 45.0
ART = ROOT + "/Mech/CanArt"
PARTS = {"can": ART + "/Can", "pull": ART + "/Pull"}
SEALABLE = {"can": True, "pull": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HINGE_J = ART + "/PullHinge"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y (the tool stations stand beyond its y ends)
COUNTER_Y0, COUNTER_Y1 = -0.80, 0.80
CAN_R, CAN_H, RIM_H, RIM_IN = 0.033, 0.115, 0.003, 0.0035   # body radius, lid height, rim above the lid, rim width
CAN_MASS = 0.36
RIVET_OFF = 0.004                             # the rivet: this far from the can's axis, against the pull's direction
LIFT0 = 0.0002                                # the pull's frame (the rivet) this far above the lid
PULL_T = 0.0015                               # the pull's plate
NOSE = 0.010                                  # the plate reaches this far behind the rivet
RING = (0.010, 0.026, 0.007, 0.0045)          # the ring: from x0 to x1 (from the rivet), outer and inner half widths
BAR = 0.004                                   # the ring's end bar (along x)
END_T = 0.0025                                # the end bar's thickness
END_UP = 0.003                                # the end bar is bent up this far (its underside above the pull's frame)
POP_DEG, OPEN_DEG, MAX_DEG = 35.0, 80.0, 110.0
PULL_MASS, PULL_MU = 0.030, 0.08
HINGE_NM = 0.02


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    cx, cy = 0.50 + j(0.015), 0.0 + j(0.020)
    pyaw = 0.0 + j(15.0)                      # the pull's direction (its ring end): away from the arms, give or take
    torque = float(rng.uniform(0.25, 0.38))   # hidden: the score's hold (N m at the rivet)
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    rx, ry = _rot(pyaw, -RIVET_OFF, 0.0)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, -0.32, BT + 0.012],
        "clear_top_z": BT + CAN_H + RIM_H + 0.08,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "can": {"center_xy": r5([cx, cy]), "r": CAN_R, "lid_z": round(BT + CAN_H, 5), "rim_z": round(BT + CAN_H + RIM_H, 5),
                "mass": CAN_MASS},
        "pull": {"yaw_deg": round(pyaw, 3), "rivet_xy": r5([cx + rx, cy + ry]), "rivet_z": round(BT + CAN_H + LIFT0, 5),
                 "score_torque_Nm": round(torque, 4), "pop_deg": POP_DEG},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["pull.score_torque_Nm (how hard the lid's score holds)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.40, 0.95], "y": [-1.10, 1.10], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only kitchen: tiled floor, walls, a splashback behind the counter, wall cabinets, a window, a fridge, a
    kettle, a fruit bowl and a tumbler. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 3.0)
    XW = COUNTER_X1 + 0.06
    A.box(P + "/BackWall", (XW + 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("KitchenWall", (.90, .87, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), A.mat("KitchenWall2", (.86, .84, .78), .85), .002, 3.0)
    A.box(P + "/Splashback", (XW - 0.005, 0.0, BT + 0.30), (0.01, 1.6, 0.56), A.mat("SplashTiles", (.62, .72, .74), .3), .001, 6.0)
    cab = A.mat("KitchenCabinetSage", (.48, .56, .47), .5); handle = A.mat("CabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-0.55, 0.0, 0.55)):
        A.box(P + f"/WallCab{i}", (XW - 0.18, yy, 2.05), (0.34, 0.54, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}Handle", (XW - 0.355, yy + 0.20, 1.80), (0.012, 0.012, 0.12), handle, .002)
    A.box(P + "/Window", (0.2, 1.585, 1.55), (1.2, 0.01, 0.8), A.mat("WindowSky", (.75, .85, .95), .2, 0, emissive=(1.6, 1.8, 2.1)), .002)
    A.box(P + "/Fridge", (-0.90, 1.30, 0.95), (0.70, 0.66, 1.90), A.mat("FridgeSteel", (.78, .79, .80), .25, .8), .02)
    A.prism(P + "/Kettle", (0.88, 0.55, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (0.88, -0.55, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.88 + dx, -0.55 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
    glass = A.mat("TumblerGlass", (.86, .90, .92), .08, opacity=0.4)
    A.prism(P + "/Tumbler", (0.74, 0.22, BT + 0.05), 0.035, 0.10, glass, 32, r_top=0.04)
    lamp = A.mat("KitchenLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.0, 8.6))
    for i, x in enumerate((-0.2, 1.0)):
        A.box(P + f"/Lamp{i}", (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    return info


def add_counter(A, spec):
    """The counter: a 40 mm laminate top (collider) on sage cabinets, the arms' riser plates."""
    top = A.mat("CounterLaminate", (.82, .80, .76), .35)
    front = A.mat("CounterFronts", (.42, .50, .42), .5)
    x0, x1, y0, y1 = COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .45, .4))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), front, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for nm_, by in (("RiserR", -0.32), ("RiserL", 0.32)):
        A.box(ROOT + "/Bench/" + nm_, (0.0, by, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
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
    saved_root = S.ROOT
    try:   # second station (left arm): same builder under its own prim path
        S.ROOT = ROOT + "/Left"
        info["station_left"] = S.add_station(A, {"station": spec["station_left"]}, floor_z=0.0, base_color=(.78, .80, .82),
                                             stripe=(.95, .55, .10), cabinet=True)
    finally:
        S.ROOT = saved_root
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_pts(poly_xy, z0, z1):
    return [[x, y, z] for x, y in poly_xy for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0006):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def box_pts(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def pull_pieces():
    """The pull's convex pieces in its own frame (origin at the rivet, LIFT0 above the lid; x toward the ring's end, z
    up): the plate (from its nose to the ring's start), the ring's two side bars (rising to the bent-up end) and the end
    bar. The ring's hole: x0 .. x1 - BAR, |y| < the inner half width."""
    x0, x1, wo, wi = RING; t = PULL_T
    plate = box_pts([-NOSE, -wo, 0.0], [x0, wo, t])
    side = []
    for s in (-1, 1):
        y_in, y_out = s * wi, s * wo
        side.append([[x, y, z] for x, zb in ((x0, 0.0), (x1 - BAR, END_UP)) for y in (y_in, y_out) for z in (zb, zb + t)])
    end = box_pts([x1 - BAR, -wo, END_UP], [x1, wo, END_UP + END_T])
    return [("Plate", plate), ("SideA", side[0]), ("SideB", side[1]), ("End", end)]


def add_task(A, spec):
    c = spec["can"]; cx, cy = c["center_xy"]; z0 = BT
    red = A.mat("CanRed", (.72, .06, .08), .35, .6); alu = A.mat("CanAlu", (.80, .81, .83), .25, .95)
    white = A.mat("CanWhite", (.92, .92, .90), .4, .3); lid_mat = A.mat("CanLid", (.74, .75, .77), .3, .95)
    pm_can = A.pmat("can_paint", .4, .35)
    # ---- the can: the root link of a floating-base articulation (it stands loose on the counter; its frame at the
    # bottom's centre); the pull its child
    st = A.stage
    art = UsdGeom.Xform.Define(st, ART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    PC = PARTS["can"]
    cp = S._rigid(A, PC, (float(cx), float(cy), float(z0)), 0.0, CAN_MASS)
    UsdPhysics.MassAPI(cp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, 0.055))
    _hull(A, PC + "/BodyCol", _prism_pts(_poly(CAN_R, 32), 0.0, CAN_H), pm=pm_can)
    half = math.pi / 24
    for k in range(24):                                   # the rim: a ring of sectors above the lid
        a = 2 * math.pi * k / 24; pts = []
        for da in (-half, half):
            cs, sn = math.cos(a + da), math.sin(a + da)
            for rr in ((CAN_R - RIM_IN) / math.cos(half), CAN_R / math.cos(half)):
                for z in (CAN_H, CAN_H + RIM_H):
                    pts.append([rr * cs, rr * sn, z])
        _hull(A, PC + f"/Rim{k:02d}", pts, pm=pm_can)
        _hull(A, PC + f"/RimVis{k:02d}", pts, alu)
    _hull(A, PC + "/Body", _prism_pts(_poly(CAN_R, 64), 0.006, CAN_H - 0.008), red)
    _hull(A, PC + "/Base", _prism_pts(_poly(CAN_R * 0.82, 64), 0.0, 0.006) + _prism_pts(_poly(CAN_R, 64), 0.006, 0.0062), alu)
    _hull(A, PC + "/Neck", _prism_pts(_poly(CAN_R, 64), CAN_H - 0.008, CAN_H - 0.0079) + _prism_pts(_poly(CAN_R - RIM_IN * 0.5, 64), CAN_H, CAN_H + 0.0001), alu)
    _hull(A, PC + "/Lid", _prism_pts(_poly(CAN_R - RIM_IN, 64), CAN_H - 0.0002, CAN_H + 0.0001), lid_mat)
    for k in range(3):                                    # white bands round the can (visual)
        _hull(A, PC + f"/Band{k}", _prism_pts(_poly(CAN_R + 0.0002, 64), 0.050 + 0.012 * k, 0.054 + 0.012 * k), white)
    # the score (visual): a dark ring on the lid under the pull's nose; the opening (dark) shows when it pops
    p = spec["pull"]; yaw = p["yaw_deg"]
    ox, oy = _rot(yaw, -RIVET_OFF - 0.013, 0.0)
    A.prism(PC + "/Score", (ox, oy, CAN_H + 0.00012), 0.010, 0.0001, A.mat("ScoreDark", (.35, .35, .37), .4, .8), 32)
    A.prism(PC + "/ScoreInner", (ox, oy, CAN_H + 0.00020), 0.0094, 0.0001, lid_mat, 32)
    A.prism(PC + "/Opening", (ox, oy, CAN_H + 0.00028), 0.0095, 0.0001, A.mat("OpeningDark", (.02, .02, .02), .9), 32)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(PC + "/Opening")).MakeInvisible()
    # ---- the pull: a free rigid body on the declared hinge at the rivet
    PP = PARTS["pull"]; rx, ry = p["rivet_xy"]
    pp = S._rigid(A, PP, (float(rx), float(ry), float(BT + CAN_H + LIFT0)), yaw, PULL_MASS)
    UsdPhysics.MassAPI(pp).CreateDiagonalInertiaAttr(Gf.Vec3f(2.0e-5, 5.0e-5, 6.0e-5))
    pm_pull = A.pmat("pull_alu", PULL_MU, PULL_MU, "min")
    pull_look = A.mat("PullAlu", (.85, .86, .88), .2, 1.0)
    for name, pts in pull_pieces():
        _hull(A, PP + "/Col" + name, pts, pm=pm_pull, offset=0.001)
        _hull(A, PP + "/" + name, pts, pull_look)
    A.prism(PP + "/Rivet", (0.0, 0.0, PULL_T + 0.0003), 0.0022, 0.0006, A.mat("RivetAlu", (.70, .71, .73), .3, 1.0), 16)
    UsdPhysics.FilteredPairsAPI.Apply(pp).CreateFilteredPairsRel().SetTargets([Sdf.Path(PC)])
    # the hinge at the rivet (ring end up = a negative turn about the pull's y), friction = the score's hold + 0.02 N m
    c = spec["can"]
    jt = UsdPhysics.RevoluteJoint.Define(st, HINGE_J)
    jt.CreateBody0Rel().SetTargets([Sdf.Path(PC)]); jt.CreateBody1Rel().SetTargets([Sdf.Path(PP)])
    jt.CreateAxisAttr("Y"); jt.CreateCollisionEnabledAttr(False)
    lx, ly = p["rivet_xy"][0] - c["center_xy"][0], p["rivet_xy"][1] - c["center_xy"][1]
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(float(lx), float(ly), float(CAN_H + LIFT0))); jt.CreateLocalRot0Attr().Set(_q(yaw))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    jt.CreateLowerLimitAttr(-MAX_DEG); jt.CreateUpperLimitAttr(0.5)
    dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(20.0); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(p["score_torque_Nm"]) + HINGE_NM)
    PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    return {"can": PC, "pull": PP, "hinge": HINGE_J}


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual)."""
    from robodiy_sim import bimanual as BIM
    return BIM.add_second_arm(H, spec, None)


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.),
             ("TaskLamp", (0.50, 0.0, BT + 0.60), (0.30, 0.30), 220., 5000.)]
    return S.add_rect_lights(A, rects, (0.48, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Bench/" in p: return "counter"
    return None


def _R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def pull_deg(env):
    """How far the pull has turned up about its rivet (deg, 0 flat, 90 standing, up to 110): the angle of its x axis
    above the lid, measured in the can's frame from the pull's rest direction."""
    Rc = _R(env.part_state("can")["quat_wxyz"]); Rp = _R(env.part_state("pull")["quat_wxyz"])
    xp = Rp[:, 0]; zc = Rc[:, 2]
    a = math.radians(float(env.spec["pull"]["yaw_deg"]))
    uc = Rc @ np.array([math.cos(a), math.sin(a), 0.0])
    return math.degrees(math.atan2(float(xp @ zc), float(xp @ uc)))


def can_geom(env):
    """The can's tilt (deg) and its bottom's centre above the counter (mm)."""
    st = env.part_state("can"); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    return tilt, 1000.0 * (float(st["pos"][2]) - BT)


def extra_state(env):
    """30 Hz: pull_deg (how far the pull has turned up), popped (latched: past 35 deg the score gave way: the runtime hook
    lowered the hinge's friction to 0.02 N m), pull_max_deg, can_tilt_deg, can_lift_mm (its bottom's centre above the counter)."""
    st = getattr(env, "_cn", None)
    if st is None:
        st = env._cn = {"popped": False, "max": 0.0, "changes": []}
    a = pull_deg(env); tilt, lift = can_geom(env)
    st["max"] = max(st["max"], a)
    if not st["popped"] and a >= POP_DEG:
        UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(HINGE_J), "angular").GetMaxForceAttr().Set(HINGE_NM)
        try:
            UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS["can"] + "/Opening")).MakeVisible()
        except Exception:
            pass
        st["popped"] = True
        tnow = round(float(env.world.current_time), 4)
        st["changes"].append({"joint": HINGE_J, "change": f"drive maxForce -> {HINGE_NM} N m (the score gave way)", "t": tnow, "pull_deg": round(a, 2)})
        env.event("can_popped", pull_deg=round(a, 1), label="the score gives way: the can is open")
    return {"pull_deg": round(a, 2), "pull_max_deg": round(st["max"], 2), "popped": bool(st["popped"]),
            "can_tilt_deg": round(tilt, 2), "can_lift_mm": round(lift, 2)}


def audit_extra(env):
    st = getattr(env, "_cn", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the can and the pull are the links of a floating-base articulation; the pull turns on a revolute joint "
                    "at its rivet with a friction drive (the score's hidden hold + 0.02 N m), lowered once to 0.02 N m by the "
                    "runtime hook when the pull passes 35 deg. No pose writes to parts."}


def hud(env):
    try:
        a = pull_deg(env); tilt, lift = can_geom(env); st = getattr(env, "_cn", None) or {}
        return (f"Measured: ring pull {a:.0f} deg up ({'open' if st.get('popped') else 'sealed'}) · can tilted {tilt:.1f} deg, "
                f"{lift:+.1f} mm off the counter · active arm: {getattr(env, 'arm', 'right')}")
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    c = env.spec["can"]
    return np.array([c["center_xy"][0], c["center_xy"][1], c["rim_z"]])


def privileged_observation(env):
    sp = env.spec; st = getattr(env, "_cn", None) or {}
    sc = env.part_state("can"); spp = env.part_state("pull")
    Rp = _R(spp["quat_wxyz"]); pos = np.asarray(spp["pos"], float)
    x0, x1, wo, wi = RING
    edge = pos + Rp @ np.array([x1 - BAR, 0.0, END_UP])                    # the end bar's inner lower edge, its middle
    objs = {"can": {"pos": np.round(sc["pos"], 5).tolist(), "quat_wxyz": np.round(sc["quat_wxyz"], 5).tolist(), "r_m": CAN_R,
                    "lid_above_bottom_m": CAN_H, "rim_above_lid_m": RIM_H, "rim_width_m": RIM_IN, "mass_kg": CAN_MASS,
                    "tilt_deg": round(can_geom(env)[0], 3),
                    "note": "pos = the middle of the can's bottom; it stands free on the counter"},
            "pull": {"pos": np.round(pos, 5).tolist(), "quat_wxyz": np.round(spp["quat_wxyz"], 5).tolist(),
                     "turned_up_deg": round(pull_deg(env), 3), "end_bar_inner_lower_edge_xyz": np.round(edge, 5).tolist(),
                     "geometry_m": {"plate_from": -NOSE, "ring_from": x0, "ring_to": x1, "end_bar": BAR,
                                    "ring_outer_half_width": wo, "hole_half_width": wi, "thickness": PULL_T,
                                    "end_bar_thickness": END_T, "end_bar_underside_above_frame": END_UP, "frame_above_lid": LIFT0},
                     "open": bool(st.get("popped", False)),
                     "note": "pos = the rivet; local x toward the ring's end, local z up from the lid. The pull lies flat; the "
                             "ring's side bars rise from the plate to its end bar, whose underside is 3 mm above the frame; "
                             "the hole inside the ring runs from x = ring_from to ring_to - end_bar. It turns up about its "
                             "local y at the rivet (ring end up = a negative turn); the score holds until it has turned 35 "
                             "deg (how hard is not reported)"}}
    fx = {"counter_top_z": BT, "counter_x": [COUNTER_X0, COUNTER_X1], "counter_y": [COUNTER_Y0, COUNTER_Y1],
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
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist cameras on the hands
    are added by the platform (wrist, wrist_left)."""
    t = BT + CAN_H + RIM_H
    return {
        "overview": MAIN_CAM,
        "can_top": ((0.62, -0.06, t + 0.28), (0.51, 0.0, t), 26.0),          # from above and beyond, onto the lid
        "can_side": ((0.52, -0.40, t + 0.01), (0.52, 0.0, t + 0.005), 30.0),  # from the right arm's side, level with the lid
    }
