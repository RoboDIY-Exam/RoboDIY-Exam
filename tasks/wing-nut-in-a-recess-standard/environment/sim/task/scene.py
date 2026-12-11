"""Scene module of the RoboDIY Exam task wing-nut-in-a-recess.

Undo the wing nut at the bottom of the recess in the fixture block by two full turns.

A maintenance bay. On the fitter's bench in front of the robot stands a steel fixture block (120 x 120 x 50 mm, fixed)
with a round recess 36 mm across and 40 mm deep in its top. At its bottom a zinc wing nut sits on a washer on an 8 mm
stud: a hub 12 mm across and 9 mm tall with two wings, one flat plate 32 mm across and 2.5 mm thick. Opened round the
hub the stock fingers do not fit the recess; closed they fit but stand on the wings' top edges (the oily zinc, mu 0.15,
does not turn by friction under them); a single fingertip beside a wing does not reach down while the other finger
stands on the block's top. Which way the nut undoes (its thread hand) and how hard it turns (0.8-1.2 N m) are hidden.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything the nut and the
tools can touch is a real PhysX collider (the bench top, the block: its base, its walls round a square hole and a
24-sector ring for the recess; the nut: its hub and its wing plate); the stud and the washer are visual; the bay around
is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the nut is the link of a fixed-base articulation /World/Cell/Mech/NutArt, on a revolute joint about the stud's axis
    with a Coulomb friction torque (a saturated velocity-0 drive, its maximum torque = the hidden 0.8-1.2 N m) and
    limits that let it turn only the undoing way, up to three turns (which way is hidden). The nut does not rise on the
    thread (not modelled).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "wing-nut-in-a-recess"
TITLE = "Wing nut in a recess"
GOAL = "Undo the wing nut at the bottom of the recess by two full turns."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 58000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · wing nut = declared revolute joint (friction torque and thread hand hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: which way the wing nut undoes and how hard it turns."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.45), (0.44, 0.0, 0.86), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 50.0
ART = ROOT + "/Mech/NutArt"
PARTS = {"nut": ART + "/Nut"}
SEALABLE = {"nut": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
NUT_J = ART + "/NutTurn"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BLOCK = (0.120, 0.120, 0.050)                 # the fixture block: x, y, height
BASE_H = 0.010                                # its solid base under the counterbore (the counterbore's floor)
CB_R = 0.018                                  # the recess: 36 mm across, 40 mm deep
HOLE = 0.042                                  # the square hole the walls leave (the recess ring fills its corners)
WASHER_T = 0.0016
HUB_R, HUB_H = 0.006, 0.009                   # the wing nut's hub: radius, height
WING = (0.016, 0.00125, 0.001, 0.013)         # its wing plate: half-length, half-thickness, from z, to z (above its underside)
NUT_LIFT = 0.0002                             # the nut rides this far above the washer
NUT_MASS, I_NUT = 0.012, 3e-6
LOOSE_DEG = 720.0                             # success: turned this far the loosening way
LIMIT_DEG = 1080.0


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.46 + j(0.015), 0.0 + j(0.030)
    rest = float(rng.uniform(0.0, 180.0))
    sign = 1 if rng.random() < 0.5 else -1    # hidden
    torque = float(rng.uniform(0.8, 1.2))     # hidden
    floor = BT + BASE_H
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + BLOCK[2] + 0.06,
        "block": {"center_xy": [round(bx, 5), round(by, 5)], "size": list(BLOCK), "top_z": round(BT + BLOCK[2], 5)},
        "counterbore": {"center_xy": [round(bx, 5), round(by, 5)], "r": CB_R, "floor_z": round(floor, 5), "depth": BLOCK[2] - BASE_H},
        "nut": {"hub_r": HUB_R, "hub_h": HUB_H, "wing": list(WING), "bottom_z": round(floor + WASHER_T + NUT_LIFT, 5), "rest_deg": round(rest, 3),
                "loosen_sign": sign, "friction_torque_Nm": round(torque, 4)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["nut.loosen_sign (which way it undoes)", "nut.friction_torque_Nm (how hard it turns)"],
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


def add_task(A, spec):
    st = A.stage
    b = spec["block"]; bx, by = b["center_xy"]; X, Y, H = BLOCK
    steel = A.mat("FixtureSteel", (.42, .44, .46), .35, .9); dark = A.mat("BoreDark", (.05, .05, .06), .6)
    zinc = A.mat("NutZinc", (.78, .78, .72), .3, .9); black = A.mat("StudBlack", (.10, .10, .11), .4, .7)
    pm = A.pmat("fixture_steel", .4, .35)
    P = ROOT + "/Block"
    A.box(P + "/Base", (bx, by, BT + BASE_H / 2), (X, Y, BASE_H), steel, .002)
    A.collider_box(P + "/BaseCol", (bx, by, BT + BASE_H / 2), (X, Y, BASE_H), pm, .0003)
    h = HOLE / 2; zc = BT + (BASE_H + H) / 2; hz = H - BASE_H
    walls = [("L", (bx - (X / 2 + h) / 2, by), ((X / 2 - h), Y)), ("R", (bx + (X / 2 + h) / 2, by), ((X / 2 - h), Y)),
             ("F", (bx, by - (Y / 2 + h) / 2), (HOLE, (Y / 2 - h))), ("B", (bx, by + (Y / 2 + h) / 2), (HOLE, (Y / 2 - h)))]
    for k, c, sz in walls:
        A.box(f"{P}/Wall{k}", (c[0], c[1], zc), (sz[0], sz[1], hz), steel, .002)
        A.collider_box(f"{P}/Wall{k}Col", (c[0], c[1], zc), (sz[0], sz[1], hz), pm, .0003)
    S.ring_colliders(A, P + "/Bore", (bx, by), CB_R, h * math.sqrt(2) + 0.001, BT + BASE_H, BT + H, pm, n=24, visual_mat=steel)
    A.prism(P + "/Floor", (bx, by, BT + BASE_H + 0.0002), CB_R, 0.0004, dark, 32)
    A.prism(P + "/Washer", (bx, by, BT + BASE_H + WASHER_T / 2), 0.008, WASHER_T, zinc, 32)
    A.prism(P + "/Stud", (bx, by, BT + BASE_H + 0.011), 0.004, 0.022, black, 20)
    for k, (dx, dy) in enumerate([(-0.045, -0.045), (0.045, -0.045), (-0.045, 0.045), (0.045, 0.045)]):   # bolt heads (visual)
        A.prism(P + f"/Bolt{k}", (bx + dx, by + dy, BT + H + 0.0015), 0.0065, 0.003, black, 6)
    # ---- the nut: a fixed-base articulation (base at the stud), the nut on a revolute joint (friction drive, one-way limits)
    n = spec["nut"]; z0 = n["bottom_z"]
    art = UsdGeom.Xform.Define(st, ART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(ART + "/Base", (float(bx), float(by), float(z0)), 0.0).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.2); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, ART + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([ART + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(bx), float(by), float(z0))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    PN = PARTS["nut"]
    np_ = S._rigid(A, PN, (float(bx), float(by), float(z0)), n["rest_deg"], NUT_MASS)
    UsdPhysics.MassAPI(np_).CreateDiagonalInertiaAttr(Gf.Vec3f(I_NUT, I_NUT, I_NUT))
    pm_n = A.pmat("nut_zinc", .15, .15, "min")                          # oily zinc: friction does not turn it
    _prism_hull(A, PN + "/HubCol", _poly(HUB_R, 16), 0.0, HUB_H, None, pm_n, .0003, invisible=True)
    _prism_hull(A, PN + "/Hub", _poly(HUB_R, 32), 0.0, HUB_H, zinc)
    hl, ht, w0, w1 = WING
    wing = [[-hl, -ht], [hl, -ht], [hl, ht], [-hl, ht]]
    _prism_hull(A, PN + "/WingCol", wing, w0, w1, None, pm_n, .0003, invisible=True)
    for sgn in (-1, 1):                                                   # the wings: rounded tips (visual)
        _prism_hull(A, PN + f"/Wing{'P' if sgn > 0 else 'M'}", [[sgn * 0.004, -ht], [sgn * (hl - 0.003), -ht], [sgn * (hl - 0.003), ht], [sgn * 0.004, ht]], w0, w1, zinc)
        _prism_hull(A, PN + f"/Tip{'P' if sgn > 0 else 'M'}", [[sgn * (hl - 0.003), -ht], [sgn * hl, -ht], [sgn * hl, ht], [sgn * (hl - 0.003), ht]], w0 + 0.002, w1 - 0.001, zinc)
    UsdPhysics.FilteredPairsAPI.Apply(np_).CreateFilteredPairsRel().SetTargets([Sdf.Path(P + "/BaseCol")])
    jt = UsdPhysics.RevoluteJoint.Define(st, NUT_J)
    jt.CreateBody0Rel().SetTargets([Sdf.Path(ART + "/Base")]); jt.CreateBody1Rel().SetTargets([Sdf.Path(PN)])
    jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
    a = math.radians(n["rest_deg"]) / 2
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot0Attr().Set(Gf.Quatf(float(math.cos(a)), 0.0, 0.0, float(math.sin(a))))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(0.02); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(n["friction_torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    if n["loosen_sign"] > 0:
        jt.CreateLowerLimitAttr(-0.5); jt.CreateUpperLimitAttr(LIMIT_DEG)
    else:
        jt.CreateLowerLimitAttr(-LIMIT_DEG); jt.CreateUpperLimitAttr(0.5)
    return {"block": P, "nut": PN, "nut_joint": NUT_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Block" in p: return "block"
    if "/Bench/" in p: return "bench"
    return None


def _art(env):
    a = getattr(env, "_nt_art", None)
    if a is None:
        from isaacsim.core.prims import SingleArticulation
        a = SingleArticulation(prim_path=ART, name="nut_art"); a.initialize(); env._nt_art = a
        env._nt_dof = a.get_dof_index("NutTurn")
    return a


def nut_deg(env):
    """The nut's turn from its rest (deg; + = the loosening way)."""
    a = _art(env)
    return env.spec["nut"]["loosen_sign"] * math.degrees(float(np.asarray(a.get_joint_positions())[env._nt_dof]))


def extra_state(env):
    """30 Hz: nut_turned_deg (+ = loosening), nut_max_deg (the most it has been turned the loosening way); the first
    time it reaches 720 deg, the event nut_loose."""
    st = getattr(env, "_nt", None)
    if st is None:
        st = env._nt = {"max": 0.0, "loose": False}
    d = nut_deg(env)
    st["max"] = max(st["max"], d)
    if not st["loose"] and d >= LOOSE_DEG:
        st["loose"] = True
        env.event("nut_loose", turned_deg=round(d, 1), label="the wing nut has turned two full turns the undoing way")
    return {"nut_turned_deg": round(d, 2), "nut_max_deg": round(st["max"], 2)}


def hud(env):
    try:
        return f"Measured: wing nut turned {nut_deg(env):.0f} deg the undoing way (720 to undo it)"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec
    s = env.part_state("nut"); a = _art(env)
    q = math.degrees(float(np.asarray(a.get_joint_positions())[env._nt_dof]))
    w, x, y, z = s["quat_wxyz"]
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    objs = {"nut": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "yaw_deg": round(yaw, 3),
                    "joint_deg": round(q, 3), "hub_r_m": HUB_R, "hub_h_m": HUB_H, "wing_half_length_m": WING[0],
                    "wing_thickness_m": 2 * WING[1], "wing_z_m": [WING[2], WING[3]],
                    "note": "pos = the middle of the nut's underside; yaw_deg = its turn about z (the wings lie along it); "
                            "joint_deg = its turn from rest, counter-clockwise positive; which way undoes it and how hard it "
                            "turns are not reported"}}
    fx = {"block": {"center_xy": sp["block"]["center_xy"], "size_m": list(BLOCK), "top_z": sp["block"]["top_z"],
                    "note": "static; the recess is in the middle of its top"},
          "counterbore": {"center_xy": sp["counterbore"]["center_xy"], "r_m": CB_R, "floor_z": sp["counterbore"]["floor_z"],
                          "note": "the round recess"},
          "stud": {"r_m": 0.004, "top_z": round(sp["counterbore"]["floor_z"] + 0.022, 5)},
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
    """The bay's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance cell would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    t = BT + BLOCK[2]
    return {
        "overview": MAIN_CAM,
        "block_top": ((0.52, -0.06, t + 0.32), (0.46, 0.0, t), 24.0),       # from above, into the counterbore
        "block_side": ((0.62, -0.40, BT + 0.25), (0.46, 0.0, BT + 0.03), 28.0),
    }
