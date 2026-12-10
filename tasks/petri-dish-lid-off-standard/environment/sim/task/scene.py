"""Scene module of the RoboDIY Exam task petri-dish-lid-off.

Take the lid off the petri dish and put it down on the bench beside it; the dish stays where it is, on the bench.

A microbiology lab. On a silicone mat on the bench in front of the robot stands a glass petri dish with agar (90 mm
across, 14 mm tall, 0.15 kg), its lid on (95 mm across, a 10 mm skirt round the dish's wall; 25 g). The lid is wider
than the stock jaws open (80 mm) and its top is flat and smooth: nothing to pinch. It sticks to the dish
(condensation): pulled straight up, it holds on far harder than the dish weighs, so the dish comes up with it; turned
on the dish, it lets go at a small torque, less than the dish's grip on the mat resists. How hard it holds either way
is hidden.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything the dish, the lid
and the tools can touch is a real PhysX collider (the bench top; the mat, 3 mm, mu 1.2; the dish: a base disc and a
ring of 24 wall sectors; the lid: a top disc and a ring of 24 skirt sectors); the room around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/): the stuck lid hangs 1.5 mm above the dish's rim in two D6
joints dish -> lid:
  * the seal (/World/Cell/Mech/LidSeal): every axis locked but the turn about the dish's axis; PhysX breaks it when its
    force exceeds the lid's weight plus the hidden pull (8-14 N; the dish weighs 1.5 N, so a straight pull lifts it);
  * the twist (/World/Cell/Mech/LidTwist): only the turn locked; PhysX breaks it when its torque exceeds the hidden twist
    (35-55 mN m; the dish's grip on the mat resists about 80 mN m).
  Once the lid has turned 2 deg on the dish (or left its seat by 0.5 mm), the runtime hook switches the seal off (one
  joint state change): turned, the lid has let go.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "petri-dish-lid-off"
TITLE = "Take the lid off the petri dish"
GOAL = "Take the lid off the petri dish and put it down on the bench beside it; the dish stays on the bench."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 43000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the stuck lid = declared breakable joint (pull and twist hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the lid sticks to the dish, pulled or turned."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.05, -0.62, 1.25), (0.46, 0.04, 0.84), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
PARTS = {"dish": ROOT + "/Dish", "lid": ROOT + "/Lid"}
SEALABLE = {"dish": False, "lid": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SEAL_J = ROOT + "/Mech/LidSeal"
TWIST_J = ROOT + "/Mech/LidTwist"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

DISH_R, DISH_WALL, DISH_H, DISH_BASE = 0.045, 0.0015, 0.014, 0.002
DISH_MASS = 0.15                              # glass and agar
LID_R, LID_SKIRT_T, LID_TOP_T, LID_SKIRT = 0.0475, 0.001, 0.0015, 0.010
LID_MASS = 0.025
HANG = 0.0015                                 # the lid hangs this far above the dish's rim while it sticks
MAT_T = 0.003                                 # the silicone mat under the dish
TURN_FREE = 2.0                               # turned this far on the dish (deg), the lid has let go


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    dx, dy = 0.46 + j(0.015), 0.02 + j(0.030)
    pull = float(rng.uniform(8.0, 14.0))      # hidden
    twist = float(rng.uniform(0.035, 0.055))  # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + MAT_T + DISH_H + HANG + LID_TOP_T + 0.06,
        "dish": {"center_xy": r5([dx, dy]), "r": DISH_R, "height": DISH_H, "mass": DISH_MASS},
        "lid": {"r": LID_R, "skirt": LID_SKIRT, "top_z": round(BT + MAT_T + DISH_H + HANG + LID_TOP_T, 5), "mass": LID_MASS,
                "pull_N": round(pull, 4), "twist_Nm": round(twist, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["lid.pull_N (how hard the lid holds on, pulled)", "lid.twist_Nm (how hard it holds on, turned)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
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


def _prism_hull(A, path, poly_xy, z0, z1, mat=None, pm=None, offset=.0004, invisible=False):
    pts = [[x, y, z] for x, y in poly_xy for z in (z0, z1)]
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if invisible:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _ring(A, path, r_in, r_out, z0, z1, pm, mat=None, n=24, offset=.0003):
    """A ring of n convex sectors about the local z axis (in the parent's frame), inner faces tangent to r_in."""
    half = math.pi / n
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c, s = math.cos(a + da), math.sin(a + da)
            for rr in (r_in / math.cos(half), r_out / math.cos(half)):
                for z in (z0, z1):
                    pts.append([rr * c, rr * s, z])
        h = A.hull(f"{path}/Seg{k:02d}", pts, None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
    A.prism(path + "/Vis", (0, 0, (z0 + z1) / 2), r_out, z1 - z0, mat, 48)


def add_task(A, spec):
    d = spec["dish"]; dx, dy = d["center_xy"]; lz = spec["lid"]["top_z"] - LID_TOP_T
    glass = A.mat("DishGlass", (.86, .92, .94), .05, opacity=0.35)
    lidglass = A.mat("LidGlass", (.88, .93, .95), .05, opacity=0.28)
    agar = A.mat("Agar", (.86, .62, .22), .25, opacity=0.85)
    pm_glass = A.pmat("dish_glass", .5, .45); pm_foot = A.pmat("dish_on_silicone", 1.2, 1.1)
    # a silicone mat on the bench under the dish (static)
    mat = A.mat("SiliconeMat", (.30, .55, .62), .8)
    A.box(ROOT + "/Mat/Pad", (float(dx), float(dy), BT + MAT_T / 2), (0.16, 0.16, MAT_T), mat, .004)
    A.collider_box(ROOT + "/Mat/PadCol", (float(dx), float(dy), BT + MAT_T / 2), (0.16, 0.16, MAT_T), A.pmat("silicone", 1.2, 1.1), .0003)
    # the dish: a free rigid body standing on the mat
    PD = PARTS["dish"]
    S._rigid(A, PD, (float(dx), float(dy), BT + MAT_T), 0.0, DISH_MASS)
    _prism_hull(A, PD + "/BaseCol", _poly(DISH_R, 32), 0.0, DISH_BASE, None, pm_foot, .0003, invisible=True)
    A.prism(PD + "/Base", (0, 0, DISH_BASE / 2), DISH_R, DISH_BASE, glass, 48)
    _ring(A, PD + "/Wall", DISH_R - DISH_WALL, DISH_R, DISH_BASE, DISH_H, pm_glass, glass)
    A.prism(PD + "/Agar", (0, 0, DISH_BASE + 0.003), DISH_R - DISH_WALL - 0.0002, 0.006, agar, 48)
    for k, (cx, cy, rr) in enumerate([(-0.012, 0.010, 0.004), (0.015, -0.006, 0.003), (0.004, 0.018, 0.0025), (-0.006, -0.016, 0.0035)]):
        A.prism(PD + f"/Colony{k}", (cx, cy, DISH_BASE + 0.0062), rr, 0.0006, A.mat("Colony", (.95, .93, .85), .4), 16)
    # the lid: a free rigid body, hanging in the declared joint 1.5 mm above the dish's rim
    PL = PARTS["lid"]
    S._rigid(A, PL, (float(dx), float(dy), float(lz)), 0.0, LID_MASS)
    _prism_hull(A, PL + "/TopCol", _poly(LID_R, 32), 0.0, LID_TOP_T, None, A.pmat("lid_glass", .5, .45), .0003, invisible=True)
    A.prism(PL + "/Top", (0, 0, LID_TOP_T / 2), LID_R, LID_TOP_T, lidglass, 48)
    _ring(A, PL + "/Skirt", LID_R - LID_SKIRT_T, LID_R, LID_TOP_T - LID_SKIRT, 0.0, A.pmat("lid_glass", .5, .45), lidglass)
    A.box(PL + "/Label", (0.022, 0.0, LID_TOP_T + 0.0001), (0.018, 0.012, 0.0002), A.mat("PlateLabel", (.97, .97, .95), .6), .0001)
    # a stack of spare dishes and a marker pen (visual)
    for k in range(3):
        A.prism(ROOT + f"/Spares/Dish{k}", (0.30, 0.40, BT + 0.0085 + 0.0165 * k), LID_R, 0.016, glass, 40)
    A.prism(ROOT + "/Spares/Marker", (0.36, 0.30, BT + 0.006), 0.006, 0.13, A.mat("MarkerBlack", (.05, .05, .06), .4), 16, axis="X")
    return {"dish": PD, "lid": PL}


def post_build(H, spec):
    """Declared mechanisms: the stuck lid = two D6 joints dish -> lid, the lid hanging in them 1.5 mm above the rim: the
    seal (every axis locked but the turn about the dish's axis; breaks when its force exceeds the lid's weight plus the
    hidden pull) and the twist (only the turn locked; breaks when its torque exceeds the hidden twist). Once the lid has
    turned 2 deg on the dish, the runtime hook switches the seal off: turned, the lid has let go."""
    stage = H["stage"]; li = spec["lid"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    for path, axes_t, axes_r, force, torque in ((SEAL_J, ("transX", "transY", "transZ"), ("rotX", "rotY"), LID_MASS * 9.81 + float(li["pull_N"]), 1.0e4),
                                                (TWIST_J, (), ("rotZ",), 1.0e4, float(li["twist_Nm"]))):
        k = UsdPhysics.Joint.Define(stage, path)
        k.GetBody0Rel().SetTargets([Sdf.Path(PARTS["dish"])]); k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["lid"])])
        kp = k.GetPrim()
        for ax in axes_t:
            la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(0.0); la.CreateHighAttr(0.0)
        for ax in axes_r:                                             # low > high: the axis is locked
            la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
        PhysxSchema.PhysxJointAPI.Apply(kp)
        k.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, float(DISH_H + HANG))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        k.CreateBreakForceAttr(float(force)); k.CreateBreakTorqueAttr(float(torque))
        k.CreateCollisionEnabledAttr(True); k.CreateJointEnabledAttr(True)
    return {"lid_seal": SEAL_J, "lid_twist": TWIST_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Spares" in p: return "spare dishes"
    if "/Mat/" in p: return "mat"
    if "/Bench/" in p: return "bench"
    return None


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def geom(spec, sd, sl):
    """The dish's lift (its lowest point above the bench, mm), its tilt (deg), how far it has moved (mm); the lid's centre
    from the dish's centre (mm, horizontal), its lowest point above the bench (mm), its offset from its stuck pose on the
    dish (mm) and its turn on the dish (deg)."""
    pd = np.asarray(sd["pos"], float); Rd = _rotm(sd["quat_wxyz"])
    pl = np.asarray(sl["pos"], float); Rl = _rotm(sl["quat_wxyz"])
    ring = [np.array([math.cos(a), math.sin(a), 0.0]) for a in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
    dlow = min(float((pd + Rd @ (DISH_R * u))[2]) for u in ring)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(Rd[2, 2])))))
    moved = 1000.0 * math.hypot(pd[0] - spec["dish"]["center_xy"][0], pd[1] - spec["dish"]["center_xy"][1])
    llow = min(float((pl + Rl @ (LID_R * u + np.array([0.0, 0.0, z])))[2]) for u in ring for z in (LID_TOP_T - LID_SKIRT, LID_TOP_T))
    off = 1000.0 * math.hypot(pl[0] - pd[0], pl[1] - pd[1])
    rel = Rd.T @ (pl - pd) - np.array([0.0, 0.0, DISH_H + HANG])
    Rr = Rd.T @ Rl; turn = math.degrees(math.acos(max(-1.0, min(1.0, (float(np.trace(Rr)) - 1) / 2))))
    return 1000.0 * (dlow - BT - MAT_T), tilt, moved, off, 1000.0 * (llow - BT), 1000.0 * float(np.linalg.norm(rel)), turn


def extra_state(env):
    """30 Hz: dish_lift_mm (its lowest point above the bench), dish_tilt_deg, dish_moved_mm, lid_off_mm (the lid's centre
    from the dish's, horizontally), lid_low_mm (its lowest point above the bench), lid_freed (it has left its stuck pose:
    more than 0.5 mm or 1 deg); events lid_freed, dish_lifted (the dish 2 mm up)."""
    st = getattr(env, "_pd", None)
    if st is None:
        st = env._pd = {"freed": False, "lifted": False}
    lift, tilt, moved, off, llow, rel, turn = geom(env.spec, env.part_state("dish"), env.part_state("lid"))
    if not st["freed"] and (rel > 0.5 or turn > TURN_FREE):
        st["freed"] = True
        UsdPhysics.Joint(env.stage.GetPrimAtPath(SEAL_J)).GetJointEnabledAttr().Set(False)
        st["change"] = {"joint": SEAL_J, "change": "jointEnabled -> False (the lid turned or came off its seat)",
                        "t": round(float(env.world.current_time), 4), "turn_deg": round(turn, 2), "offset_mm": round(rel, 2)}
        env.event("lid_freed", offset_mm=round(rel, 2), turn_deg=round(turn, 2), label="declared: turned on the dish, the lid let go")
    if not st["lifted"] and lift > 2.0:
        st["lifted"] = True
        env.event("dish_lifted", lift_mm=round(lift, 2), label="the dish came up off the bench")
    return {"dish_lift_mm": round(lift, 2), "dish_tilt_deg": round(tilt, 3), "dish_moved_mm": round(moved, 2),
            "lid_off_mm": round(off, 2), "lid_low_mm": round(llow, 2), "lid_freed": bool(st["freed"])}


def audit_extra(env):
    st = getattr(env, "_pd", None) or {}
    return {"declared_joint_changes": [st["change"]] if st.get("change") else [],
            "note": "the lid's seal and twist are D6 joints dish -> lid; the seal is switched off once, when the lid has turned "
                    "2 deg on the dish (or left its seat). No pose writes to parts."}


def hud(env):
    try:
        lift, tilt, moved, off, llow, rel, turn = geom(env.spec, env.part_state("dish"), env.part_state("lid"))
        return (f"Measured: lid {off:.0f} mm off the dish, its edge {llow:.0f} mm up · dish {lift:+.1f} mm off the bench, "
                f"moved {moved:.0f} mm")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec
    sd = env.part_state("dish"); sl = env.part_state("lid"); ss = getattr(env, "_pd", None) or {}
    lift, tilt, moved, off, llow, rel, turn = geom(sp, sd, sl)
    objs = {"dish": {"pos": np.round(sd["pos"], 5).tolist(), "quat_wxyz": np.round(sd["quat_wxyz"], 5).tolist(), "r_m": DISH_R,
                     "height_m": DISH_H, "mass_kg": DISH_MASS, "lift_m": round(lift / 1000, 5),
                     "note": "pos = the middle of the dish's underside; a glass dish with agar, standing loose on the bench"},
            "lid": {"pos": np.round(sl["pos"], 5).tolist(), "quat_wxyz": np.round(sl["quat_wxyz"], 5).tolist(), "r_m": LID_R,
                    "top_t_m": LID_TOP_T, "skirt_m": LID_SKIRT, "mass_kg": LID_MASS, "freed": bool(ss.get("freed", False)),
                    "note": "pos = the middle of the underside of the lid's top (its top face is 1.5 mm above it, flat and "
                            "smooth); the skirt reaches 8.5 mm below it, round the dish's wall; how hard it sticks to the "
                            "dish, pulled or turned, is not reported"}}
    fx = {"worktop_z": BT, "mat": {"center_xy": sp["dish"]["center_xy"], "size_m": [0.16, 0.16], "top_z": round(BT + MAT_T, 5),
                                   "note": "a silicone mat under the dish (static): the dish grips it (mu 1.2)"},
          "robot_base_xyz": sp["robot_base"],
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
        "dish_top": ((0.30, 0.02, BT + 0.45), (0.46, 0.02, BT + 0.01), 30.0),     # the dish from above
        "dish_side": ((0.46, -0.40, BT + 0.06), (0.46, 0.02, BT + 0.01), 30.0),   # low from the side: the dish on the bench
    }
