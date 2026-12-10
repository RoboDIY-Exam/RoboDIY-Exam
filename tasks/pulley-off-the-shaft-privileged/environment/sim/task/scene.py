"""Scene module of the RoboDIY Exam task pulley-off-the-shaft.

Pull the flat pulley off its shaft and put it in the parts tray.

A maintenance bay. On the fitter's bench in front of the robot a steel base block (100 x 100 x 20 mm, fixed) carries a
vertical shaft 20 mm across and 45 mm tall, with a collar 32 mm across and 7 mm tall at its foot. A flat steel pulley
(64 mm across, 24 mm tall, 0.45 kg, its rim smooth and oily) is pressed onto the shaft, down on the collar. It comes off
only once the pull up exceeds a hidden force (50-75 N) on top of its weight: far more than the stock fingers' squeeze can
hold on its oily rim (about 21 N at the jaws' 70 N limit). Under the pulley's rim, round the collar, there is a 7 mm gap
down to the block.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything the pulley and the
tools can touch is a real PhysX collider (the bench top, the block, the collar and the shaft; the pulley: a ring of 24
convex sectors round its bore; the parts tray); the bay around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the press fit: a breakable D6 joint world -> pulley (/World/Cell/Mech/PressFit) that keeps it square on the shaft
    (rotX, rotY, rotZ locked) and stops it rising (transZ limited to [-10, 0] mm: the collar carries its weight; the shaft
    holds it sideways, its bore oiled); PhysX breaks it when its force (only a pull up loads it) exceeds the hidden force.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "pulley-off-the-shaft"
TITLE = "Pull the pulley off the shaft"
GOAL = "Pull the flat pulley off its shaft and put it in the parts tray."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 44000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · press fit = declared breakable joint (pull-off force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the pulley is pressed on."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.40), (0.44, -0.05, 0.86), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 50.0
PARTS = {"pulley": ROOT + "/Pulley"}
SEALABLE = {"pulley": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
FIT_J = ROOT + "/Mech/PressFit"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BLOCK = (0.100, 0.100, 0.020)                 # the base block
SHAFT_R, SHAFT_H = 0.010, 0.045               # the shaft above the block
COLLAR_R, COLLAR_H = 0.016, 0.007
PUL_R, PUL_H, BORE_R = 0.032, 0.024, 0.0102   # the pulley: rim radius, height, bore
PUL_MASS = 0.45
TRAY_IN, TRAY_WALL, TRAY_H, TRAY_FLOOR = (0.130, 0.100), 0.004, 0.025, 0.003


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.46 + j(0.015), 0.04 + j(0.030)
    tx, ty = 0.40 + j(0.015), -0.20 + j(0.015)
    pull = float(rng.uniform(50.0, 75.0))     # hidden
    btop = BT + BLOCK[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": btop + SHAFT_H + 0.06,
        "block": {"center_xy": [round(bx, 5), round(by, 5)], "size": list(BLOCK), "top_z": round(btop, 5)},
        "shaft": {"r": SHAFT_R, "top_z": round(btop + SHAFT_H, 5), "collar_r": COLLAR_R, "collar_top_z": round(btop + COLLAR_H, 5)},
        "pulley": {"r": PUL_R, "h": PUL_H, "bore_r": BORE_R, "bottom_z": round(btop + COLLAR_H, 5), "mass": PUL_MASS,
                   "pull_N": round(pull, 3)},
        "tray": {"center_xy": [round(tx, 5), round(ty, 5)], "inner": list(TRAY_IN), "floor_z": round(BT + TRAY_FLOOR, 5),
                 "rim_z": round(BT + TRAY_H, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["pulley.pull_N (how hard the pulley is pressed onto the shaft)"],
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


def _ring(A, path, r_in, r_out, z0, z1, pm, n=24, offset=.0003):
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


def add_task(A, spec):
    b = spec["block"]; bx, by = b["center_xy"]; btop = b["top_z"]
    steel = A.mat("BlockSteel", (.34, .36, .38), .4, .85); bright = A.mat("ShaftBright", (.74, .75, .76), .2, .95)
    pm = A.pmat("block_steel", .4, .35)
    P = ROOT + "/Fixture"
    A.box(P + "/Block", (bx, by, BT + BLOCK[2] / 2), BLOCK, steel, .002)
    A.collider_box(P + "/BlockCol", (bx, by, BT + BLOCK[2] / 2), BLOCK, pm, .0003)
    for k, (dx, dy) in enumerate([(-0.038, -0.038), (0.038, -0.038), (-0.038, 0.038), (0.038, 0.038)]):   # bolt heads (visual)
        A.prism(P + f"/Bolt{k}", (bx + dx, by + dy, btop + 0.0025), 0.0065, 0.005, A.mat("BoltBlack", (.10, .10, .11), .4, .7), 6)
    _prism_hull(A, P + "/Collar", [[bx + x, by + y] for x, y in _poly(COLLAR_R, 32)], btop, btop + COLLAR_H, steel, pm, .0003)
    _prism_hull(A, P + "/Shaft", [[bx + x, by + y] for x, y in _poly(SHAFT_R, 32)], btop, btop + SHAFT_H, bright,
                A.pmat("shaft_oiled", .05, .05), .0003)
    A.prism(P + "/Key", (bx + SHAFT_R - 0.001, by, btop + SHAFT_H / 2), 0.0015, SHAFT_H - 0.004, A.mat("KeyDark", (.2, .2, .22), .5, .6), 8)
    # the pulley: a free rigid body round the shaft, down on the collar, held there by the declared press fit
    p = spec["pulley"]; PP = PARTS["pulley"]
    S._rigid(A, PP, (float(bx), float(by), float(p["bottom_z"])), 0.0, PUL_MASS)
    _ring(A, PP + "/Col", BORE_R, PUL_R, 0.0, PUL_H, A.pmat("pulley_oily", .15, .12))
    face = A.mat("PulleyCast", (.30, .32, .36), .45, .7); rim = A.mat("PulleyRim", (.66, .67, .69), .22, .95)
    A.prism(PP + "/Rim", (0, 0, PUL_H / 2), PUL_R, PUL_H, rim, 64)
    A.prism(PP + "/WebTop", (0, 0, PUL_H + 0.0002), PUL_R - 0.003, 0.0004, face, 48)
    A.prism(PP + "/Hub", (0, 0, PUL_H + 0.0008), 0.017, 0.0012, rim, 40)
    A.prism(PP + "/Bore", (0, 0, PUL_H + 0.0016), BORE_R, 0.0004, A.mat("BoreDark", (.05, .05, .06), .6), 32)
    for k in range(4):                                                  # spoke windows on the web (visual)
        a = math.pi / 4 + k * math.pi / 2
        A.prism(PP + f"/Window{k}", (0.022 * math.cos(a), 0.022 * math.sin(a), PUL_H + 0.0005), 0.005, 0.0004, A.mat("WindowDark", (.08, .08, .09), .6), 20)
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
    return {"fixture": P, "pulley": PP, "tray": T}


def post_build(H, spec):
    """Declared mechanism: the press fit = a breakable D6 joint world -> pulley (the rotations locked, transZ limited to
    [-10, 0] mm so that only a pull up loads it; the collar carries the weight, the shaft holds it sideways); PhysX breaks
    it when its force exceeds the hidden force."""
    stage = H["stage"]; p = spec["pulley"]; bx, by = spec["block"]["center_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.Joint.Define(stage, FIT_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["pulley"])])
    kp = k.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(kp, "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(0.0)
    for ax in ("rotX", "rotY", "rotZ"):                               # low > high: the axis is locked
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(bx), float(by), float(p["bottom_z"]))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(p["pull_N"])); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"press_fit": FIT_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Tray" in p: return "tray"
    if "/Fixture" in p: return "fixture"
    if "/Bench/" in p: return "bench"
    return None


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def pulley_geom(spec, st):
    """The pulley's lift (mm above where it hung), its tilt (deg), its centre from the tray's middle (mm, x and y) and its
    lowest point above the tray's floor (mm)."""
    p = np.asarray(st["pos"], float); R = _rotm(st["quat_wxyz"])
    lift = 1000.0 * (p[2] - spec["pulley"]["bottom_z"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    c = p + R @ np.array([0.0, 0.0, PUL_H / 2])
    ring = [np.array([PUL_R * math.cos(a), PUL_R * math.sin(a), z]) for a in np.linspace(0, 2 * math.pi, 16, endpoint=False) for z in (0.0, PUL_H)]
    low = min(float((p + R @ v)[2]) for v in ring)
    t = spec["tray"]
    return lift, tilt, 1000.0 * (c[0] - t["center_xy"][0]), 1000.0 * (c[1] - t["center_xy"][1]), 1000.0 * (low - t["floor_z"])


def off_shaft(spec, st):
    """The pulley is off the shaft: its bore's lowest point above the shaft's top, or its axis 45 mm or more from the
    shaft's."""
    p = np.asarray(st["pos"], float); R = _rotm(st["quat_wxyz"])
    bore_low = min(float((p + R @ np.array([BORE_R * math.cos(a), BORE_R * math.sin(a), 0.0]))[2]) for a in np.linspace(0, 2 * math.pi, 12, endpoint=False))
    c = p + R @ np.array([0.0, 0.0, PUL_H / 2]); sx, sy = spec["block"]["center_xy"]
    return bool(bore_low > spec["shaft"]["top_z"] or math.hypot(c[0] - sx, c[1] - sy) >= 0.045)


def extra_state(env):
    """30 Hz: pulley_lift_mm, pulley_tilt_deg, tray_dx_mm / tray_dy_mm (its centre from the tray's middle), tray_low_mm
    (its lowest point above the tray's floor), pulley_freed (latched: it has risen 1 mm, the press fit let go),
    pulley_off (latched: it has come off the top of the shaft); the events pulley_freed and pulley_off."""
    st = getattr(env, "_pu", None)
    if st is None:
        st = env._pu = {"freed": False, "off": False}
    ps = env.part_state("pulley")
    lift, tilt, dx, dy, low = pulley_geom(env.spec, ps)
    if not st["freed"] and lift > 1.0:
        st["freed"] = True
        env.event("pulley_freed", lift_mm=round(lift, 2), label="declared: the press fit let go")
    if st["freed"] and not st["off"] and off_shaft(env.spec, ps):
        st["off"] = True
        env.event("pulley_off", lift_mm=round(lift, 2), label="the pulley is off the shaft")
    return {"pulley_lift_mm": round(lift, 2), "pulley_tilt_deg": round(tilt, 3), "tray_dx_mm": round(dx, 2),
            "tray_dy_mm": round(dy, 2), "tray_low_mm": round(low, 2), "pulley_freed": bool(st["freed"]), "pulley_off": bool(st["off"])}


def hud(env):
    try:
        lift = pulley_geom(env.spec, env.part_state("pulley"))[0]
        return f"Measured: pulley {max(0.0, lift):.0f} mm up the shaft (38 mm to come off)"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec
    s = env.part_state("pulley")
    lift = pulley_geom(sp, s)[0]
    objs = {"pulley": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "r_m": PUL_R,
                       "h_m": PUL_H, "bore_r_m": BORE_R, "mass_kg": PUL_MASS, "lift_m": round(lift / 1000, 5),
                       "note": "pos = the middle of the pulley's underside (its axis vertical); its rim is smooth and oily (mu "
                               "0.15); how hard it is pressed onto the shaft is not reported"}}
    fx = {"block": {"center_xy": sp["block"]["center_xy"], "size_m": list(BLOCK), "top_z": sp["block"]["top_z"]},
          "shaft": {"center_xy": sp["block"]["center_xy"], "r_m": SHAFT_R, "top_z": sp["shaft"]["top_z"],
                    "collar_r_m": COLLAR_R, "collar_top_z": sp["shaft"]["collar_top_z"]},
          "tray": {"center_xy": sp["tray"]["center_xy"], "inner_m": list(TRAY_IN), "floor_z": sp["tray"]["floor_z"], "rim_z": sp["tray"]["rim_z"]},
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
    return {
        "overview": MAIN_CAM,
        "fixture_side": ((0.62, -0.32, BT + 0.14), (0.46, 0.04, BT + 0.04), 28.0),   # low from the side: the gap under the rim
        "fixture_top": ((0.52, -0.08, BT + 0.40), (0.46, 0.02, BT + 0.04), 26.0),
    }
