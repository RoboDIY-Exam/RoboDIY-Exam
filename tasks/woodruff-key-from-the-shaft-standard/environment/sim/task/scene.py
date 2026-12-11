"""Scene module of the RoboDIY Exam task woodruff-key-from-the-shaft.

Take the Woodruff key out of the gearbox shaft and put it in the parts tray.

The maintenance bay of the pulley task. A gearbox output shaft (30 mm across, 220 mm long, its pulley already off and
lying beside it) is clamped in two V-blocks on the fitter's bench, its axis along x. Its keyseat is turned up: a
Woodruff key (a half-moon of steel 22 mm long, 7.5 mm tall, 4 mm thick; its curved edge an arc 11.8 mm in radius) sits
in it with its flat top 3 mm below the shaft's top, in a keyway 4.4 mm wide and 24.6 mm long. Nothing of it stands out
to be gripped, and a fingertip (9 x 26 mm) pressed onto it lands on the shaft round it. A Woodruff key comes out by
rocking it in its seat: an end pushed down tips the other end up out of the keyway, and the key then lifts out by that
end; it stays where it is rocked. How hard it pulls out once rocked (hidden: 2-4 N) is not reported; dry steel (mu
0.3). A parts tray stands on the bench in front of the shaft.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the key
can touch is a real PhysX collider (the bench top, the shaft round its keyway, the V-blocks and their clamps, the
tray: static; the key: a rigid body); the bay around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the key's seat, a revolute joint world -> key about world y
through the centre of the key's arc (4.3 mm above the shaft's top), -35..+35 deg, break force 1e4 N; the key's centre
of mass is set on the seat's axis (a declared mass property, in place of the seat's friction), so it stays where it is
rocked. Once the key has rocked 25 deg either way and nothing of the robot touches it, the runtime hook lowers the
seat's break force to the hidden pull-out force: pulled up by its raised end, it comes out.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "woodruff-key-from-the-shaft"
TITLE = "Woodruff key from the shaft"
GOAL = "Take the Woodruff key out of the gearbox shaft and put it in the parts tray."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 81000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · key seat = declared joint (pull-out force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the rocked key pulls out of its seat."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.40), (0.46, -0.02, 0.86), 30.0)
PIP_OFF = (0.10, -0.12, 0.07)
PIP_FOCAL = 60.0
PARTS = {"key": ROOT + "/Key"}
SEALABLE = {"key": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SEAT_J = ROOT + "/Mech/KeySeat"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

SHAFT_R, SHAFT_L = 0.015, 0.220               # the shaft (axis along x)
SHAFT_ZC = BT + 0.050                         # its axis height (top at BT + 0.065)
VB_X = 0.085                                  # the V-blocks at the shaft's middle +- this
KEY_X = 0.025                                 # the key from the shaft's middle, along x
KL, KW, KH = 0.022, 0.004, 0.0075             # the key: length, thickness, height
KR = ((KL / 2) ** 2 + KH ** 2) / (2 * KH)     # its arc's radius (11.8 mm)
KC = KR - KH                                  # the arc's centre above its flat top (4.3 mm)
RECESS = 0.003                                # the key's top below the shaft's top (a sunk key)
PL, PW, PD = KL + 0.0026, 0.0044, RECESS + KH + 0.0005  # the keyway: long (room for the rising corner), wide, deep
KEY_MASS = 0.040                              # (heavier than a real 4 g key: steadier in the solver)
KEY_MU = 0.30                                 # dry steel ("min" combine)
ROCK_MAX, FREE_DEG = 35.0, 25.0               # the seat's turning range; rocked this far, the key can be pulled out
LOCK_N = 1.0e4
ANG_DAMP = 5.0                                # the key's angular damping (1/s): the seat's drag
PULL = (2.0, 4.0)                             # how hard it pulls out once rocked (N; hidden)
TRAY_IN, TRAY_WALL, TRAY_H, TRAY_FLOOR = (0.100, 0.080), 0.004, 0.020, 0.003


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    sx, sy = 0.47 + j(0.015), 0.06 + j(0.020)
    tx, ty = 0.38 + j(0.012), -0.22 + j(0.012)
    pull = float(rng.uniform(*PULL))                                   # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = SHAFT_ZC + SHAFT_R
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": top + 0.06,
        "shaft": {"center_xyz": r5([sx, sy, SHAFT_ZC]), "r": SHAFT_R, "length": SHAFT_L, "top_z": round(top, 5)},
        "keyway": {"center_xy": r5([sx + KEY_X, sy]), "size": [PL, PW], "depth": PD},
        "key": {"top_mid_xyz": r5([sx + KEY_X, sy, top - RECESS]), "size": [KL, KW, KH], "arc_r": round(KR, 6), "mass": KEY_MASS, "mu": KEY_MU,
                "rock_max_deg": ROCK_MAX, "free_deg": FREE_DEG, "pull_N": round(pull, 3)},
        "tray": {"center_xy": r5([tx, ty]), "inner": list(TRAY_IN), "floor_z": round(BT + TRAY_FLOOR, 5), "rim_z": round(BT + TRAY_H, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["key.pull_N (how hard it pulls out once rocked)"],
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
    V = P + "/Vice"; vx, vy = 0.62, 0.58
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- the task parts
def _yz_circle(n, r, x, cy, cz, keep=None):
    pts = []
    for k in range(n):
        a = 2 * math.pi * k / n; y, z = r * math.cos(a), r * math.sin(a)
        if keep is None or keep(y, z):
            pts.append([x, cy + y, cz + z])
    return pts


def _key_profile(n=14):
    """The key's outline in its own frame (x along it, z up, origin = the middle of its flat top): the top chord's ends
    and n points of its arc (centre (0, KC), radius KR) between them."""
    a0 = math.atan2(-KC, -KL / 2); a1 = math.atan2(-KC, KL / 2)          # about -158.6 and -21.4 deg
    pts = [[-KL / 2, 0.0], [KL / 2, 0.0]]
    for k in range(1, n):
        a = a0 + (a1 - a0) * k / n
        pts.append([KR * math.cos(a), KC + KR * math.sin(a)])
    return pts


def add_task(A, spec):
    """The shaft (static: a round section either side of the keyway, the two sides of the keyway and the floor under it;
    16-gon hulls), its keyway's dark floor, the V-blocks and their strap clamps (static), the pulley taken off it
    (visual), the key (a rigid body, origin = the middle of its flat top), the parts tray."""
    sh = spec["shaft"]; sx, sy, zc = sh["center_xyz"]; top = sh["top_z"]
    kx, ky = spec["keyway"]["center_xy"]
    bright = A.mat("ShaftGround", (.72, .73, .75), .22, .95); pm = A.pmat("shaft_steel", .4, .35)
    P = ROOT + "/Shaft"; n = 32; x0, x1 = sx - SHAFT_L / 2, sx + SHAFT_L / 2; a, b = kx - PL / 2, kx + PL / 2
    for name, xa, xb in (("Left", x0, a), ("Right", b, x1)):
        h = A.hull(P + "/" + name, _yz_circle(n, SHAFT_R, xa, sy, zc) + _yz_circle(n, SHAFT_R, xb, sy, zc), bright)
        A.make_collider(h, pm, .0004)
    hw = PW / 2; zc_ = math.sqrt(SHAFT_R ** 2 - hw ** 2)
    for name, s_ in (("SideN", 1), ("SideS", -1)):
        pts = []
        for x in (a, b):
            pts += _yz_circle(n, SHAFT_R, x, sy, zc, keep=lambda y, z: s_ * y >= hw)
            pts += [[x, sy + s_ * hw, zc + zc_], [x, sy + s_ * hw, zc - zc_]]
        h = A.hull(P + "/" + name, pts, bright); A.make_collider(h, pm, .0004)
    zf = top - PD                                                       # the keyway's floor
    pts = []
    for x in (a, b):
        pts += [[x, sy - hw, zf], [x, sy + hw, zf], [x, sy - hw, zc - zc_], [x, sy + hw, zc - zc_], [x, sy, zc - SHAFT_R]]
    h = A.hull(P + "/UnderKey", pts, bright); A.make_collider(h, pm, .0004)
    A.box(P + "/KeywayShade", (kx, ky, zf + 0.0002), (PL - 0.0002, PW - 0.0002, 0.0004), A.mat("KeywayDark", (.04, .04, .045), .7), .0001)
    for k, s_ in enumerate((-1, 1)):                                    # chamfered ends (visual)
        A.prism(P + f"/End{k}", (sx + s_ * (SHAFT_L / 2 + 0.001), sy, zc), SHAFT_R - 0.001, 0.002, bright, 32, axis="X")
    # V-blocks and strap clamps (static)
    vb = A.mat("VBlockBlack", (.08, .08, .09), .45, .5); clamp = A.mat("ClampBlue", (.10, .24, .48), .45, .4)
    pv = A.pmat("vblock", .5, .45)
    for k, s_ in enumerate((-1, 1)):
        vx = sx + s_ * VB_X; V = ROOT + f"/VBlock{k}"
        zb = zc - SHAFT_R * math.sqrt(2.0)                              # the V's bottom (90 deg V)
        A.box(V + "/Base", (vx, sy, (BT + zb) / 2), (0.040, 0.070, zb - BT), vb, .002)
        A.collider_box(V + "/BaseCol", (vx, sy, (BT + zb) / 2), (0.040, 0.070, zb - BT), pv, .0004)
        for m, t_ in enumerate((-1, 1)):                                # the V's two cheeks: 45 deg faces tangent to the shaft
            pts = []
            for xx in (vx - 0.020, vx + 0.020):
                pts += [[xx, sy + t_ * 0.0005, zb + 0.0005], [xx, sy + t_ * 0.030, zb + 0.0005], [xx, sy + t_ * 0.030, zb + 0.0300]]
            h = A.hull(V + f"/Cheek{m}", pts, vb); A.make_collider(h, pv, .0004)
        C = ROOT + f"/Clamp{k}"
        A.box(C + "/Strap", (vx, sy, top + 0.004), (0.014, 0.090, 0.008), clamp, .002)
        A.collider_box(C + "/StrapCol", (vx, sy, top + 0.004), (0.014, 0.090, 0.008), pv, .0004)
        for m, t_ in enumerate((-1, 1)):
            A.box(C + f"/Post{m}", (vx, sy + t_ * 0.040, (BT + top) / 2 + 0.004), (0.010, 0.010, top - BT + 0.008), clamp, .002)
            A.collider_box(C + f"/PostCol{m}", (vx, sy + t_ * 0.040, (BT + top) / 2 + 0.004), (0.010, 0.010, top - BT + 0.008), pv, .0004)
            A.prism(C + f"/Nut{m}", (vx, sy + t_ * 0.040, top + 0.011), 0.008, 0.006, A.mat("NutZinc", (.70, .70, .66), .35, .8), 6)
    # the pulley that came off it (visual), on the bench behind the shaft
    px, py = sx + 0.06, sy + 0.17
    A.prism(ROOT + "/OldPulley/Rim", (px, py, BT + 0.012), 0.032, 0.024, A.mat("PulleyRim", (.66, .67, .69), .22, .95), 64)
    A.prism(ROOT + "/OldPulley/Bore", (px, py, BT + 0.0242), 0.0152, 0.0004, A.mat("BoreDark", (.05, .05, .06), .6), 32)
    A.box(ROOT + "/OldPulley/KeySlot", (px + 0.0152, py, BT + 0.0243), (0.004, 0.0045, 0.0004), A.mat("BoreDark2", (.05, .05, .06), .6), .0001)
    # the key
    k_ = spec["key"]; K = PARTS["key"]; kt = k_["top_mid_xyz"]
    S._rigid(A, K, (float(kt[0]), float(kt[1]), float(kt[2])), 0.0, KEY_MASS)
    prof = _key_profile()
    pts = [[x, y, z] for x, z in prof for y in (-KW / 2, KW / 2)]
    h = A.hull(K + "/Body", pts, A.mat("KeySteel", (.42, .43, .45), .3, .9))
    A.make_collider(h, A.pmat("key_oiled", KEY_MU, KEY_MU, combine="min"), .0003)
    A.box(K + "/TopFace", (0.0, 0.0, -0.0002), (KL - 0.0004, KW - 0.0002, 0.0004), A.mat("KeyTopBright", (.78, .79, .80), .2, .95), .0001)
    # the parts tray (static): a floor and four walls
    t = spec["tray"]; T = ROOT + "/Tray"; IX, IY = TRAY_IN; W = TRAY_WALL
    blue = A.mat("TrayBlue", (.10, .30, .62), .45); pmt = A.pmat("tray_pp", .5, .4)
    A.xform(T, (t["center_xy"][0], t["center_xy"][1], BT), 0.0)
    for nm_, c, sz in (("Floor", (0, 0, TRAY_FLOOR / 2), (IX + 2 * W, IY + 2 * W, TRAY_FLOOR)),
                       ("WallXm", (-(IX + W) / 2, 0, TRAY_H / 2), (W, IY + 2 * W, TRAY_H)),
                       ("WallXp", ((IX + W) / 2, 0, TRAY_H / 2), (W, IY + 2 * W, TRAY_H)),
                       ("WallYm", (0, -(IY + W) / 2, TRAY_H / 2), (IX, W, TRAY_H)),
                       ("WallYp", (0, (IY + W) / 2, TRAY_H / 2), (IX, W, TRAY_H))):
        A.box(T + "/" + nm_, c, sz, blue, .001)
        A.collider_box(T + "/Col" + nm_, c, sz, pmt, .001)
    return {"shaft": P, "key": K, "tray": T}


def post_build(H, spec):
    """Declared mechanism: the key's seat = a revolute joint world -> key about world y through the centre of the key's
    arc, -35..+35 deg, break force 1e4 N (the runtime hook lowers it to the hidden pull-out force once the key has rocked
    25 deg and nothing of the robot touches it). The key's centre of mass is set on the seat's axis (a declared mass
    property, in place of the seat's friction), so it stays where it is rocked; its angular damping (5/s) stands for the
    seat's drag, so it turns only while pushed; 16 solver position iterations."""
    stage = H["stage"]; k_ = spec["key"]; kt = k_["top_mid_xyz"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    c0 = Gf.Vec3f(float(kt[0]), float(kt[1]), float(kt[2] + KC)); c1 = Gf.Vec3f(0.0, 0.0, float(KC)); q1 = Gf.Quatf(1.0, 0.0, 0.0, 0.0)
    kp = stage.GetPrimAtPath(PARTS["key"])
    UsdPhysics.MassAPI.Apply(kp).CreateCenterOfMassAttr(c1)
    rb = PhysxSchema.PhysxRigidBodyAPI.Apply(kp); rb.CreateSolverPositionIterationCountAttr(16); rb.CreateSolverVelocityIterationCountAttr(4)
    rb.CreateAngularDampingAttr(ANG_DAMP)                              # the seat's drag: it turns only while pushed
    k = UsdPhysics.RevoluteJoint.Define(stage, SEAT_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["key"])])
    k.CreateAxisAttr("Y"); k.CreateLowerLimitAttr(-ROCK_MAX); k.CreateUpperLimitAttr(ROCK_MAX)
    k.CreateLocalPos0Attr(c0); k.CreateLocalRot0Attr(q1); k.CreateLocalPos1Attr(c1); k.CreateLocalRot1Attr(q1)
    PhysxSchema.PhysxJointAPI.Apply(k.GetPrim())
    k.CreateBreakForceAttr(LOCK_N); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"key_seat": SEAT_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.02, 1.45), (0.30, 0.20), 320., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Tray" in p: return "tray"
    if "/Shaft" in p: return "shaft"
    if "/VBlock" in p or "/Clamp" in p: return "fixture"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def key_geom(spec, st):
    """The key's rock (deg about world y: + = its +x end down), its top's middle above its seated place (m), its middle
    (half its height under its top's middle) from the tray's middle and above the tray's floor (m)."""
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); t = spec["tray"]; k_ = spec["key"]
    rock = math.degrees(math.atan2(float(R[0, 2]), float(R[2, 2])))
    mid = p + R @ np.array([0.0, 0.0, -KH / 2])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    return {"p": p, "rock": rock, "tilt": tilt, "up": float(p[2] - k_["top_mid_xyz"][2]), "mid": mid,
            "tray_dx": float(mid[0] - t["center_xy"][0]), "tray_dy": float(mid[1] - t["center_xy"][1]), "tray_up": float(mid[2] - t["floor_z"])}


def _robot_on_key(env):
    """Does anything of the robot or its tool touch the key (over the last 1/30 s)?"""
    for k, v in (getattr(env, "contact_tick_prev", None) or {}).items():
        n = k.split("|")
        if "key" in n and ("tool:" in k or "robot:" in k) and float(v.get("force_max_N", 0.0)) > 0.05:
            return True
    return False


def extra_state(env):
    """30 Hz: key_rock_deg (rocked in its seat about world y; + = its +x end down), key_up_mm (the middle of its top
    above its seated place), key_tray_dx_mm, key_tray_dy_mm (its middle from the tray's middle), key_tray_up_mm (its
    middle above the tray's floor), key_tilt_deg. Once the key has rocked 25 deg either way and nothing of the robot
    touches it, the runtime hook lowers the seat's break force from 1e4 N to the hidden pull-out force. Events:
    key_rocked (25 deg), key_loose (the break force lowered), key_out (12 mm up)."""
    st = getattr(env, "_wk", None)
    if st is None:
        st = env._wk = {"rocked": False, "loose": False, "out": False, "changes": []}
    sp = env.spec; g = key_geom(sp, env.part_state("key")); tnow = round(float(env.world.current_time), 4)
    if not st["rocked"] and abs(g["rock"]) >= FREE_DEG:
        st["rocked"] = True
        env.event("key_rocked", rock_deg=round(g["rock"], 2), label="the key is rocked up out of its keyway")
    if st["rocked"] and not st["loose"] and abs(g["rock"]) >= FREE_DEG and not _robot_on_key(env):
        st["loose"] = True
        UsdPhysics.Joint(env.stage.GetPrimAtPath(SEAT_J)).GetBreakForceAttr().Set(float(sp["key"]["pull_N"]))
        st["changes"].append({"joint": SEAT_J, "change": "breakForce -> the hidden pull-out force (rocked 25 deg, untouched)", "t": tnow})
        env.event("key_loose", label="the rocked key can be pulled out")
    if not st["out"] and g["up"] > 0.012:
        st["out"] = True
        env.event("key_out", label="the key is out of the shaft")
    return {"key_rock_deg": round(g["rock"], 2), "key_up_mm": round(1000 * g["up"], 3), "key_tray_dx_mm": round(1000 * g["tray_dx"], 2),
            "key_tray_dy_mm": round(1000 * g["tray_dy"], 2), "key_tray_up_mm": round(1000 * g["tray_up"], 2), "key_tilt_deg": round(g["tilt"], 2)}


def audit_extra(env):
    st = getattr(env, "_wk", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the key's seat is a revolute joint world -> key (about world y, -35..+35 deg, through the centre of the key's arc); "
                    "the key's centre of mass is set on the seat's axis; once the key has rocked 25 deg and nothing of the robot touches it, "
                    "the hook lowers the seat's break force to the hidden pull-out force. No pose writes."}


def hud(env):
    try:
        g = key_geom(env.spec, env.part_state("key"))
        return f"Measured: key rocked {abs(g['rock']):.0f} deg, {1000 * g['up']:+.1f} mm"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; sh = sp["shaft"]; kw = sp["keyway"]; t = sp["tray"]
    ks = env.part_state("key"); g = key_geom(sp, ks)
    objs = {"key": {"pos": np.round(ks["pos"], 5).tolist(), "quat_wxyz": np.round(ks["quat_wxyz"], 5).tolist(),
                    "rock_deg": round(g["rock"], 3), "size_m": [KL, KW, KH], "arc_r_m": round(KR, 5),
                    "arc_centre_above_top_m": round(KC, 5), "mass_kg": KEY_MASS, "friction": KEY_MU,
                    "note": "pos = the middle of its flat top (3 mm below the shaft's top when seated); it lies along x; it rocks "
                            "in its seat about the centre of its arc (4.3 mm above its top), up to 35 deg either way (rock_deg + = "
                            "its +x end down); it stays where it is rocked; rocked 25 deg and let go, it can be pulled out by "
                            "its raised end; how hard it pulls out is not reported"}}
    fx = {"shaft": {"center_xyz": sh["center_xyz"], "r_m": SHAFT_R, "length_m": SHAFT_L, "axis": "x", "top_z": sh["top_z"]},
          "keyway": {"center_xy": kw["center_xy"], "size_m": [PL, PW], "depth_m": PD, "top_z": sh["top_z"]},
          "v_blocks_x": [round(sh["center_xyz"][0] - VB_X, 5), round(sh["center_xyz"][0] + VB_X, 5)],
          "tray": {"center_xy": t["center_xy"], "inner_m": list(TRAY_IN), "floor_z": t["floor_z"], "rim_z": t["rim_z"]},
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
    return np.asarray(env.part_state("key")["pos"], float)


def CAMERAS(spec):
    """The bay's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance cell would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    t = SHAFT_ZC + SHAFT_R
    return {
        "overview": MAIN_CAM,
        "shaft_side": ((0.50, -0.26, t + 0.06), (0.50, 0.06, t), 30.0),      # low from the front: the key's ends
        "shaft_top": ((0.56, -0.06, t + 0.30), (0.50, 0.06, t), 28.0),
        "tray": ((0.24, -0.42, BT + 0.30), (0.38, -0.22, BT + 0.01), 30.0),
    }
