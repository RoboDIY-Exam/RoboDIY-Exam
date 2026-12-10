"""Scene module of the RoboDIY Exam task open-jar-with-two-arms (Isaac Sim 5.1, two arms): unscrew the lid of the
pickle jar and put the lid on the plate; the jar must stay upright on the counter.

Two Franka arms stand side by side at a kitchen counter (right arm /World/Franka at y = -0.32, left arm /World/Franka2
at y = +0.32, both facing +x; robodiy_sim.bimanual), each with its own tool station. Between them stands a glass jar of
pickles (body 95 mm across, 120 mm tall, 0.65 kg) with a steel screw lid (100 mm across, 16 mm tall): both are wider
than the stock fingers open (80 mm). The jar stands loose on the counter: turned on its own, the lid drags the whole
jar round with it. A plate for the lid stands on the right. Hidden: the lid's friction torque.

Declared mechanisms (floating-base articulation /World/Cell/Mech/JarArt, the jar its root link; articulation drives
have true torque limits):
  * lid thread: an invisible, collision-free thread link on the jar: revolute joint jar -> thread link about the jar's
    axis with a Coulomb friction torque (saturated velocity-0 drive, max torque = the scene's hidden 1.4-2.4 N.m) and a
    one-sided limit at the seat (right-hand thread: it loosens counter-clockwise seen from above; the tightening way the
    lid does not move relative to the jar). The lid (the graded part, a free rigid body from the start, 0.2 mm above
    the jar's shoulder) is held to the thread link by a fixed coupling joint (/World/Cell/Mech/LidCouple). When the lid
    has turned >= 360 deg (one turn) relative to the jar in the loosening direction, the thread disengages: the coupling
    joint is switched off (one declared joint state change, listed in audit.json) and the lid is free on the neck. The
    lid's axial travel on the thread is not modelled.
  The thread link's inertia is raised to 2e-5 kg m2 for solver stability.
"""
from __future__ import annotations
import math
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials

TASK_ID = "open-jar-with-two-arms"
TITLE = "Open the jar with two arms"
GOAL = "Unscrew the lid of the pickle jar and put the lid on the plate; the jar must stay upright on the counter."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · lid thread = declared joint (friction torque); after one turn the declared coupling lets go of the lid"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: the lid's friction torque."
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
BENCH_Z = 0.80                                # counter top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.45, -0.70, 1.45), (0.40, 0.0, 0.92), 26.0)
PIP_OFF = (0.20, -0.16, 0.12)
PIP_FOCAL = 34.0
ART = ROOT + "/Mech/JarArt"
PARTS = {"jar": ART + "/Jar", "lid": ROOT + "/Lid"}
SEALABLE = {"jar": False, "lid": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
THREAD_LINK = ART + "/ThreadLink"
COUPLE = ROOT + "/Mech/LidCouple"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

JAR_R, JAR_H = 0.0475, 0.120                  # glass body radius, height (bottom to shoulder)
NECK_R, NECK_H = 0.0440, 0.012                # threaded neck (inside the lid skirt)
LID_R, LID_H, SKIRT_RIN, LID_TOP_T = 0.0500, 0.016, 0.0455, 0.0030
JAR_BOT = BENCH_Z                             # the jar stands on the counter
SHOULDER = JAR_BOT + JAR_H                    # top of the body = bottom of the lid's skirt
LIFT_Z = 0.0002                               # the lid rides 0.2 mm above the shoulder while coupled
RELEASE_DEG = 360.0
I_LINK = 2e-5


def make_spec(seed, variant=None):
    """The scene of a seed (numpy default_rng(16000 + seed), drawn in this order). Varies: the jar's place and start yaw,
    the plate's place; hidden: the lid's friction torque."""
    rng = np.random.default_rng(16000 + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    jx, jy = 0.46 + j(0.010), 0.0 + j(0.010)
    start_yaw = j(60.0)
    torque = float(rng.uniform(1.4, 2.4))
    plate_xy = [0.40 + j(0.010), -0.24 + j(0.010)]
    spec = {
        "task": TASK_ID, "seed": int(seed),
        "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, -0.32, BENCH_Z + 0.012], "clear_top_z": SHOULDER + LID_H + 0.05,
        "arms": {"right": {"base": [0.0, -0.32, BENCH_Z + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BENCH_Z + 0.012], "station_key": "station_left"}},
        "jar": {"center_xy": [jx, jy], "r": JAR_R, "height": JAR_H, "bottom_z": JAR_BOT, "shoulder_z": SHOULDER, "neck_r": NECK_R,
                "neck_h": NECK_H, "mass": 0.65, "mu": 0.5, "start_yaw_deg": start_yaw},
        "lid": {"r": LID_R, "h": LID_H, "skirt_r_in": SKIRT_RIN, "mass": 0.04, "mu": 0.6,
                "friction_torque_Nm": torque, "release_deg": RELEASE_DEG, "thread_hand": "right"},
        "plate": {"center_xy": plate_xy, "r_inner": 0.080, "rim_r": 0.105, "floor_z": BENCH_Z + 0.004, "rim_h": 0.014},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["lid.friction_torque_Nm"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-1.10, 1.10], "z": [BENCH_Z, BENCH_Z + 0.70]}


def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_hull(A, path, poly_xy, z0, z1, mat=None, pm=None, offset=.0004, invisible=False):
    pts = [[x, y, z] for x, y in poly_xy for z in (z0, z1)]
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if invisible:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _ring_local(A, path, r_in, r_out, z0, z1, pm, n=24, offset=.0003):
    """Ring of n convex sectors in the parent body's frame (inner faces tangent to r_in), invisible colliders."""
    half = math.pi / n; out = []
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c, s = math.cos(a + da), math.sin(a + da)
            for rr in (r_in / math.cos(half), r_out / math.cos(half)):
                for z in (z0, z1):
                    pts.append([rr * c, rr * s, z])
        h = A.hull(f"{path}/Seg{k:02d}", pts, None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible(); out.append(h)
    return out


# ------------------------------------------------------------------------------------------------ backdrop
def add_backdrop(A, spec):
    """Visual-only kitchen: tiled floor, a tiled splashback, wall cabinets, a window, a fridge, a kettle and a fruit bowl
    on the far end of the counter. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 3.0)
    X0 = -1.10
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("KitchenWall", (.90, .87, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), A.mat("KitchenWall2", (.86, .84, .78), .85), .002, 3.0)
    A.box(P + "/Splashback", (X0 + 0.005, 0.0, BENCH_Z + 0.30), (0.01, 2.2, 0.56), A.mat("SplashTiles", (.62, .72, .74), .3), .001, 6.0)
    cab = A.mat("KitchenCabinetSage", (.48, .56, .47), .5); handle = A.mat("CabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-0.84, -0.28, 0.28, 0.84)):
        A.box(P + f"/WallCab{i}", (X0 + 0.18, yy, 2.05), (0.34, 0.54, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (X0 + 0.355, yy + 0.20, 1.80), (0.012, 0.012, 0.12), handle, .002)
    A.box(P + "/Window", (0.6, 1.585, 1.55), (1.2, 0.01, 0.8), A.mat("WindowSky", (.75, .85, .95), .2, 0, emissive=(1.6, 1.8, 2.1)), .002)
    A.box(P + "/Fridge", (1.30, 1.25, 0.95), (0.70, 0.66, 1.90), A.mat("FridgeSteel", (.78, .79, .80), .25, .8), .02)
    A.prism(P + "/Kettle", (-0.15, 0.70, BENCH_Z + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (-0.18, -0.68, BENCH_Z + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (-0.18 + dx, -0.68 + dy, BENCH_Z + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
    lamp = A.mat("KitchenLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.0, 8.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    top = A.mat("CounterLaminate", (.82, .80, .76), .35)
    front = A.mat("CounterFronts", (.42, .50, .42), .5)
    x0, x1, y0, y1 = -0.34, 0.80, -0.78, 0.78
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, 0, (BENCH_Z - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BENCH_Z - 0.16), front, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, 0, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for i, yy in enumerate((-0.52, -0.17, 0.17, 0.52)):
        A.box(ROOT + f"/Bench/Door{i}", (x1 - 0.018, yy, BENCH_Z - 0.40), (0.006, 0.32, 0.62), A.mat("DoorFront", (.46, .54, .45), .45), .003)
        A.box(ROOT + f"/Bench/Knob{i}", (x1 - 0.010, yy + 0.12, BENCH_Z - 0.16), (0.012, 0.012, 0.012), A.mat("Knob", (.55, .57, .60), .3, .9), .002)
    for nm, (bx, by) in (("R", (0.0, -0.32)), ("L", (0.0, 0.32))):
        A.box(ROOT + f"/Bench/Riser{nm}", (bx, by, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    saved_root = S.ROOT
    try:   # second station (left arm): same builder under its own prim path
        S.ROOT = ROOT + "/Left"
        info["station_left"] = S.add_station(A, {"station": spec["station_left"]}, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    finally:
        S.ROOT = saved_root
    info["jar"] = add_jar(A, spec)
    info["plate"] = add_plate(A, spec)
    return info


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual)."""
    from robodiy_sim import bimanual as BIM
    return BIM.add_second_arm(H, spec, None)


# ------------------------------------------------------------------------------------------------ jar, lid, plate
def add_jar(A, spec):
    jr = spec["jar"]; jx, jy = jr["center_xy"]; lid = spec["lid"]; st = A.stage
    glass = A.mat("JarGlass", (.80, .86, .82), .08, opacity=0.35)
    brine = A.mat("PickleBrine", (.55, .62, .22), .3)
    label = A.mat("JarLabel", (.93, .88, .70), .7); ink = A.mat("JarLabelInk", (.55, .12, .10), .6)
    pmj = A.pmat("jar_glass", jr["mu"], jr["mu"] - .05)
    # ---- floating-base articulation: the jar is its root link (it stands loose on the counter)
    art = UsdGeom.Xform.Define(st, ART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    jp = S._rigid(A, PARTS["jar"], (jx, jy, JAR_BOT), jr["start_yaw_deg"], jr["mass"])
    _prism_hull(A, PARTS["jar"] + "/Col/Body", _poly(JAR_R, 40), 0.0, JAR_H, None, pmj, .0004, invisible=True)
    _prism_hull(A, PARTS["jar"] + "/Col/Neck", _poly(NECK_R, 32), JAR_H, JAR_H + NECK_H, None, pmj, .0003, invisible=True)
    A.prism(PARTS["jar"] + "/Vis/Glass", (0, 0, JAR_H / 2), JAR_R, JAR_H, glass, 48)
    A.prism(PARTS["jar"] + "/Vis/Brine", (0, 0, JAR_H * 0.45), JAR_R - 0.003, JAR_H * 0.86, brine, 40)
    for k in range(9):                                   # pickles against the glass (visual)
        a = 2 * math.pi * k / 9
        A.prism(PARTS["jar"] + f"/Vis/Pickle{k}", ((JAR_R - 0.012) * math.cos(a), (JAR_R - 0.012) * math.sin(a), 0.055 + 0.012 * (k % 3)),
                0.010, 0.085, A.mat("Pickle", (.25, .38, .10), .6), 12)
    A.prism(PARTS["jar"] + "/Vis/Neck", (0, 0, JAR_H + NECK_H / 2), NECK_R, NECK_H, glass, 40)
    A.box(PARTS["jar"] + "/Vis/Label", (-JAR_R - 0.0003, 0, 0.060), (0.0006, 0.060, 0.050), label, .0002)
    A.box(PARTS["jar"] + "/Vis/LabelBand", (-JAR_R - 0.0006, 0, 0.068), (0.0004, 0.050, 0.010), ink, .0001)
    # thread link (invisible, collision-free): revolute about the jar's axis, Coulomb friction, seat limit
    tl = S._rigid(A, THREAD_LINK, (jx, jy, SHOULDER), jr["start_yaw_deg"], 0.01)
    UsdPhysics.MassAPI(tl).CreateDiagonalInertiaAttr(Gf.Vec3f(I_LINK, I_LINK, I_LINK))
    jt = UsdPhysics.RevoluteJoint.Define(st, ART + "/LidThread")
    jt.CreateBody0Rel().SetTargets([PARTS["jar"]]); jt.CreateBody1Rel().SetTargets([THREAD_LINK])
    jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, float(JAR_H))); jt.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(20.0); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(lid["friction_torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    jt.CreateLowerLimitAttr(-0.3); jt.CreateUpperLimitAttr(7200.0)          # right-hand thread: seated, it only loosens (+)
    # the lid (the part): a free rigid body 0.2 mm above the shoulder, held to the thread link by a fixed coupling joint
    pml = A.pmat("lid_steel", lid["mu"], lid["mu"] - .1)
    _lid_body(A, PARTS["lid"], (jx, jy, SHOULDER + LIFT_Z), jr["start_yaw_deg"], lid, pml)
    UsdPhysics.FilteredPairsAPI.Apply(st.GetPrimAtPath(PARTS["lid"])).CreateFilteredPairsRel().SetTargets([THREAD_LINK])
    cj = UsdPhysics.FixedJoint.Define(st, COUPLE)
    cj.CreateBody0Rel().SetTargets([THREAD_LINK]); cj.CreateBody1Rel().SetTargets([PARTS["lid"]])
    cj.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(LIFT_Z))); cj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    cj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); cj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    cj.CreateCollisionEnabledAttr(False); cj.CreateExcludeFromArticulationAttr(True); cj.CreateJointEnabledAttr(True)
    return {"jar": PARTS["jar"], "lid": PARTS["lid"], "thread": ART + "/LidThread", "coupling": COUPLE}


def _lid_body(A, path, pos, yaw, lid, pml):
    """Lid (frame origin at the bottom of its skirt): a top disc and a skirt ring round the neck; knurled steel visual."""
    cp = S._rigid(A, path, pos, yaw, lid["mass"])
    PhysxSchema.PhysxRigidBodyAPI(cp).CreateEnableSpeculativeCCDAttr(True)
    _prism_hull(A, path + "/Col/Top", _poly(LID_R, 40), LID_H - LID_TOP_T, LID_H, None, pml, .0003, invisible=True)
    _ring_local(A, path + "/Col/Skirt", SKIRT_RIN, LID_R, 0.0, LID_H - LID_TOP_T, pml, n=32)
    gold = A.mat("LidGoldSteel", (.78, .62, .25), .3, .9)
    A.prism(path + "/Vis/Body", (0, 0, LID_H / 2), LID_R, LID_H, gold, 64)
    for kk in range(60):     # knurl ribs round the skirt (visual)
        a = 2 * math.pi * kk / 60
        A.box(path + f"/Vis/Rib{kk:02d}", (LID_R * math.cos(a), LID_R * math.sin(a), LID_H / 2 - 0.001), (0.0012, 0.0016, LID_H - 0.005), gold, .0002)
    A.prism(path + "/Vis/TopPrint", (0, 0, LID_H + 0.0002), LID_R - 0.008, 0.0004, A.mat("LidPrint", (.62, .10, .08), .5), 48)
    return cp


def add_plate(A, spec):
    """A white plate for the lid (collider: a flat floor and a low ring rim)."""
    b = spec["plate"]; bx, by = b["center_xy"]
    white = A.mat("PlateWhite", (.94, .94, .92), .25); pm = A.pmat("plate", .5, .45)
    _prism_hull(A, ROOT + "/Plate/Floor", [(bx + x, by + y) for x, y in _poly(b["rim_r"], 48)], BENCH_Z, BENCH_Z + 0.004, white, pm, .0004)
    S.ring_colliders(A, ROOT + "/Plate/Rim", (bx, by), b["r_inner"], b["rim_r"], BENCH_Z + 0.004, BENCH_Z + 0.004 + b["rim_h"] * 0.6, pm, n=32, visual_mat=white)
    return {"plate": ROOT + "/Plate"}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.6, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Plate/" in p: return "plate"
    if "/Bench/" in p: return "counter"
    return None


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _state(env):
    st = getattr(env, "_jar", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        link = SingleRigidPrim(prim_path=THREAD_LINK, name="jar_thread_link"); link.initialize()
        env._jar_link = link
        y0 = _rel_yaw(env)
        st = env._jar = {"prev": y0, "acc": 0.0, "max": 0.0, "engaged": True, "jar_prev": _yaw(env.part_state("jar")["quat_wxyz"]), "jar_acc": 0.0}
    return st


def _lid_angle_pose(env):
    """The thread link's pose while the lid is screwed on (the lid's turn on the thread), the lid's own afterwards."""
    st = getattr(env, "_jar", None)
    if st is not None and not st["engaged"]:
        s = env.part_state("lid"); return np.asarray(s["pos"], float), np.asarray(s["quat_wxyz"], float)
    link = getattr(env, "_jar_link", None)
    if link is None:
        from isaacsim.core.prims import SingleRigidPrim
        link = SingleRigidPrim(prim_path=THREAD_LINK, name="jar_thread_link"); link.initialize(); env._jar_link = link
    p, q = link.get_world_pose(); return np.asarray(p, float), np.asarray(q, float)


def _rel_yaw(env):
    return _yaw(_lid_angle_pose(env)[1]) - _yaw(env.part_state("jar")["quat_wxyz"])


def extra_state(env):
    """30 Hz: the lid's angle on the jar (loosening = +, counter-clockwise from above), the jar's own turn on the
    counter, and the declared thread release at >= 360 deg."""
    st = _state(env)
    if st["engaged"]:
        y = _rel_yaw(env)
        st["acc"] += (y - st["prev"] + 180.0) % 360.0 - 180.0; st["prev"] = y
        st["max"] = max(st["max"], st["acc"])
        if st["acc"] >= RELEASE_DEG:
            _release(env, st)
            st["engaged"] = False
            env.event("lid_thread_released", lid_turned_deg=round(st["acc"], 1), jar_turned_deg=round(st["jar_acc"], 1),
                      label="declared: lid unscrewed one turn (thread disengaged)")
    jy = _yaw(env.part_state("jar")["quat_wxyz"])
    st["jar_acc"] += (jy - st["jar_prev"] + 180.0) % 360.0 - 180.0; st["jar_prev"] = jy
    return {"lid_turned_deg": round(st["acc"], 2), "lid_max_deg": round(st["max"], 2), "thread_engaged": bool(st["engaged"]),
            "jar_turned_deg": round(st["jar_acc"], 2)}


def _release(env, st):
    """Declared thread release: the coupling joint between the thread link and the lid is switched off."""
    UsdPhysics.Joint(env.stage.GetPrimAtPath(COUPLE)).GetJointEnabledAttr().Set(False)
    p, _ = _lid_angle_pose(env)
    st["release"] = {"t": round(float(env.world.current_time), 4), "lid_pos": np.round(p, 5).tolist()}


def audit_extra(env):
    st = getattr(env, "_jar", None) or {}
    return {"declared_joint_changes": [{"joint": COUPLE, "change": "jointEnabled -> False (thread released)", **(st.get("release") or {})}] if st.get("release") else [],
            "note": "the lid is a free rigid body held to the articulated thread link by a fixed coupling joint until the thread "
                    "releases; then the joint is switched off. No pose writes to parts."}


def hud(env):
    try:
        st = getattr(env, "_jar", None)
        if st is None: return ""
        return (f"Measured: lid turned {st['acc']:+.0f}° on the jar (free at +360°) · jar turned {st['jar_acc']:+.0f}° on the counter · "
                f"thread {'engaged' if st['engaged'] else 'released'} · active arm: {getattr(env, 'arm', 'right')}")
    except Exception:
        return ""


def pip_focus(env):
    jx, jy = env.spec["jar"]["center_xy"]
    return np.array([jx, jy, SHOULDER])


def privileged_observation(env):
    sp = env.spec; o = {"objects": {}, "fixtures": {}}
    for k in PARTS:
        s = env.part_state(k)
        o["objects"][k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist()}
    o["objects"]["jar"].update(size_m={"body_diameter": 2 * JAR_R, "body_height": JAR_H, "neck_diameter": 2 * NECK_R, "neck_height": NECK_H},
                               mass_kg=sp["jar"]["mass"], note="pos = centre of the jar's bottom; local z = its axis; glass (mu 0.5); it stands loose on the counter")
    o["objects"]["lid"].update(size_m={"diameter": 2 * LID_R, "height": LID_H}, note="pos = centre of the lid's bottom (the skirt's lower edge, on the shoulder); knurled steel (mu 0.6)")
    st = getattr(env, "_jar", None)
    o["fixtures"] = {
        "lid_thread": {"turned_deg": round((st["acc"] if st else 0.0), 1), "thread": ("engaged" if (st is None or st["engaged"]) else "released"),
                       "release_after_deg": RELEASE_DEG, "jar_turned_deg": round((st["jar_acc"] if st else 0.0), 1),
                       "note": "turned_deg = the lid's rotation relative to the jar, counter-clockwise seen from above = positive (right-hand "
                               "thread: that is the loosening way); the thread lets go after 360 deg; the tightening way the lid is at its "
                               "seat (no rotation relative to the jar); the friction torque is not reported"},
        "jar_shoulder_z": round(SHOULDER, 5), "counter_top_z": BENCH_Z,
        "plate": {"center_xy": [round(x, 5) for x in sp["plate"]["center_xy"]], "inner_radius_m": sp["plate"]["r_inner"], "floor_z": sp["plate"]["floor_z"],
                  "rim_radius_m": sp["plate"]["rim_r"], "rim_height_m": round(sp["plate"]["rim_h"] * 0.6, 4)},
        "arms": {"right": {"base_xyz": sp["arms"]["right"]["base"], "tool_station_center_xy": sp["station"]["center_xy"]},
                 "left": {"base_xyz": sp["arms"]["left"]["base"], "tool_station_center_xy": sp["station_left"]["center_xy"]}},
        "tool_station_top_z": sp["station"]["top_z"]}
    return o


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers), on BOTH arms",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 26, "fingertip_thickness": 9, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector of each arm at episode start; the jaw drive pushes with up to its force limit in either direction"},
        {"id": "printer", "form": "3D printer at each arm's tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 3 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist cameras on the hands
    are added by the platform (wrist, wrist_left)."""
    return {
        "overview": MAIN_CAM,
        "jar": ((0.78, -0.16, BENCH_Z + 0.22), (0.46, 0.0, BENCH_Z + 0.08), 30.0),
        "jar_top": ((0.52, -0.04, SHOULDER + 0.34), (0.46, 0.0, SHOULDER), 30.0),
        "plate": ((0.62, -0.42, BENCH_Z + 0.24), (0.40, -0.24, BENCH_Z + 0.01), 32.0),
    }
