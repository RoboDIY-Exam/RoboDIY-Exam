"""Scene module of the RoboDIY Exam task flush-dowel-pin-out.

Drive the dowel pin out of the jig plate into the catch tray under it.

A maintenance bay in a warehouse (concrete floor, block wall, steel shelving). On a steel fitter's bench a steel jig
plate (140 x 90 x 25 mm) stands on two parallels 40 mm high, bolted down; under it, between the parallels, a small
catch tray. Through the plate runs a reamed hole 6 mm across; a hardened dowel pin (6 mm, 14-17 mm long) is pressed
into it, its top 4-7 mm down the hole and its bottom 4 mm up from the plate's underside. Nothing sticks out to grip,
and the 6 mm hole is far narrower than the stock fingertips (9 x 26 mm): they cannot reach either end. How far down the
pin sits and how hard the press fit holds it are hidden. Pushed down hard enough with something thin, it lets go and
drops through the hole into the tray.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a part can touch is
a real PhysX collider (bench, the parallels, the plate: a frame of boxes round a ring of convex sectors for the hole,
the catch tray, the pin: a 16-sided prism); the bay around is visual only. The plate, the parallels and the tray are
static; the pin is a free rigid body.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Retention/): the press fit is a breakable D6 joint between the world
(the plate is static) and the pin at its pressed-in pose that resists only being pushed down (transZ limits 0 .. +0.5
mm; the hole holds it sideways); PhysX breaks it when the push exceeds the hidden force (30-50 N); then the pin is free
and falls through the hole.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "flush-dowel-pin-out"
TITLE = "Flush dowel pin out"
GOAL = "Drive the dowel pin out of the jig plate into the catch tray under it."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 55000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · press fit = declared breakable joint (push-out force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how deep the pin sits and how hard it is pressed in."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.25, -0.80, 1.35), (0.46, 0.02, 0.86), 30.0)
PIP_OFF = (0.12, -0.16, 0.08)
PIP_FOCAL = 50.0
PARTS = {"pin": ROOT + "/Pin"}
SEALABLE = {"pin": False}
DECLARED_JOINTS = [ROOT + "/Retention/"]
FIT_J = ROOT + "/Retention/press_fit"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

PLATE = (0.140, 0.090, 0.025)                 # the jig plate: x, y, thickness
PAR_H, PAR_W = 0.040, 0.018                   # the parallels: height, width (under the plate's long edges)
HOLE_R = 0.0030                               # the reamed hole (6 mm)
PIN_R = 0.00297                               # the pin's collider (5.94 mm: 0.03 mm clear of the hole)
PIN_UP = 0.004                                # the pin's bottom above the plate's underside
RECESS = (0.004, 0.007)                       # the pin's top below the plate's top face (hidden)
PUSH_N = (30.0, 50.0)                         # the press fit lets go of a push above this (hidden)
PIN_MASS = 0.015                              # kg (a real 6 x 15 mm steel pin is 3.3 g; heavier for solver stability)
TRAY = (0.070, 0.044, 0.012)                  # the catch tray outside: x, y, height (between the parallels)
TRAY_WALL, TRAY_FLOOR = 0.003, 0.003
SQ = 0.008                                    # half-size of the square block round the hole (colliders: a ring inside it)


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    px, py, pyaw = 0.48 + j(0.020), 0.06 + j(0.030), j(15.0)
    hoff = j(0.025)                           # the hole's place along the plate
    recess = float(rng.uniform(*RECESS))      # hidden
    push = float(rng.uniform(*PUSH_N))        # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    bot = BT + PAR_H; top = bot + PLATE[2]
    ox, oy = _rot(pyaw, hoff, 0.0)
    length = PLATE[2] - recess - PIN_UP
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": top + 0.05,
        "plate": {"center_xy": r5([px, py]), "yaw_deg": round(pyaw, 3), "size": list(PLATE), "top_z": round(top, 5),
                  "bottom_z": round(bot, 5)},
        "hole": {"center_xy": r5([px + ox, py + oy]), "radius": HOLE_R, "offset_m": round(hoff, 5)},
        "pin": {"r": PIN_R, "length": round(length, 5), "mass": PIN_MASS, "mu": 0.3, "center_xy": r5([px + ox, py + oy]),
                "bottom_z": round(bot + PIN_UP, 5), "recess_m": round(recess, 5), "push_out_force_N": round(push, 4)},
        "tray": {"center_xy": r5([px + ox, py + oy]), "yaw_deg": round(pyaw, 3), "size": list(TRAY),
                 "floor_z": round(BT + TRAY_FLOOR, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["pin.recess_m (how far down the hole the pin's top sits)",
                   "pin.push_out_force_N (how hard the press fit holds the pin)"],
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


def _tube(A, path, ro, ri, z0, z1, mat, n=48, outer=True, inner=True, ends=True):
    """Visual tube (or bore wall) mesh about the local z axis: outer and inner walls and the two annular ends."""
    pts, faces = [], []
    for r in (ro, ri):
        for z in (z0, z1):
            for k in range(n):
                a = 2 * math.pi * k / n
                pts.append([r * math.cos(a), r * math.sin(a), z])
    o0, o1, i0, i1 = 0, n, 2 * n, 3 * n
    for k in range(n):
        q = (k + 1) % n
        if outer: faces.append([o0 + k, o0 + q, o1 + q, o1 + k])
        if inner: faces.append([i0 + q, i0 + k, i1 + k, i1 + q])
        if ends:
            faces.append([o1 + k, o1 + q, i1 + q, i1 + k])
            faces.append([o0 + q, o0 + k, i0 + k, i0 + q])
    return A.mesh(path, pts, faces, mat)


def _plate_with_hole(A, path, cx, half, r, z, mat, n=64):
    """Visual top face: the square |x - cx|, |y| <= half at height z with a round hole of radius r at (cx, 0)."""
    pts, faces = [], []
    for k in range(n):
        a = 2 * math.pi * k / n; c, s = math.cos(a), math.sin(a)
        m = half / max(abs(c), abs(s))
        pts.append([cx + r * c, r * s, z]); pts.append([cx + m * c, m * s, z])
    for k in range(n):
        q = (k + 1) % n
        faces.append([2 * k, 2 * k + 1, 2 * q + 1, 2 * q])
    return A.mesh(path, pts, faces, mat)


def add_task(A, spec):
    p = spec["plate"]; px, py = p["center_xy"]; yaw = p["yaw_deg"]; PX, PY, PZ = PLATE
    hx = spec["hole"]["offset_m"]; pn = spec["pin"]; L = pn["length"]
    steel = A.mat("JigSteel", (.42, .44, .46), .32, .9)
    ground = A.mat("GroundSteel", (.62, .64, .66), .22, .95)
    blued = A.mat("BluedSteel", (.10, .13, .18), .35, .8)
    bolt = A.mat("BoltBlack", (.05, .05, .055), .4, .7)
    pm_s = A.pmat("jig_steel", .3, .25)
    PJ = ROOT + "/Jig"
    A.xform(PJ, (px, py, BT), yaw)
    z0 = PAR_H; z1 = PAR_H + PZ
    # the parallels (static, colliders)
    yp = PY / 2 - PAR_W / 2
    for nm_, y in (("ParN", -yp), ("ParP", yp)):
        A.box(PJ + "/" + nm_, (0, y, PAR_H / 2), (PX, PAR_W, PAR_H), blued, .0008)
        A.collider_box(PJ + "/Col/" + nm_, (0, y, PAR_H / 2), (PX, PAR_W, PAR_H), pm_s)
    # the plate: four blocks round a square round the hole, the square's top and bottom faces with the hole, the hole wall
    blocks = [("L", ((-PX / 2 + hx - SQ) / 2, 0), (hx - SQ + PX / 2, PY)), ("R", ((PX / 2 + hx + SQ) / 2, 0), (PX / 2 - hx - SQ, PY)),
              ("F", (hx, (-PY / 2 - SQ) / 2), (2 * SQ, PY / 2 - SQ)), ("B", (hx, (PY / 2 + SQ) / 2), (2 * SQ, PY / 2 - SQ))]
    for nm_, c, sz in blocks:
        A.box(PJ + "/Plate" + nm_, (c[0], c[1], (z0 + z1) / 2), (sz[0], sz[1], PZ), steel, .0005)
        A.collider_box(PJ + "/Col/Plate" + nm_, (c[0], c[1], (z0 + z1) / 2), (sz[0], sz[1], PZ), pm_s)
    _plate_with_hole(A, PJ + "/HoleTop", hx, SQ, HOLE_R, z1, ground)
    _plate_with_hole(A, PJ + "/HoleBottom", hx, SQ, HOLE_R, z0, ground)
    _tube(A, PJ + "/HoleWall", HOLE_R + 0.002, HOLE_R, z0, z1, ground, outer=False, ends=False)
    S.ring_colliders(A, PJ + "/Col/Hole", (hx, 0.0), HOLE_R, SQ * 1.45, z0, z1, pm_s, n=24)
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.prism(PJ + f"/Bolt{sx + 1}{sy + 1}", (sx * (PX / 2 - 0.010), sy * yp, z1 + 0.003), 0.005, 0.006, bolt, 6)
    # the catch tray between the parallels, under the hole (static)
    t = spec["tray"]; TX, TY, TZ = TRAY; w = TRAY_WALL
    tray = A.mat("TrayOrange", (.85, .40, .06), .55)
    pm_t = A.pmat("tray_steel", .4, .35)
    PT = PJ + "/Tray"
    A.xform(PT, (hx, 0.0, 0.0), 0.0)
    parts = [("Floor", (0, 0, TRAY_FLOOR / 2), (TX, TY, TRAY_FLOOR)),
             ("WallN", (0, -TY / 2 + w / 2, TZ / 2), (TX, w, TZ)), ("WallP", (0, TY / 2 - w / 2, TZ / 2), (TX, w, TZ)),
             ("WallL", (-TX / 2 + w / 2, 0, TZ / 2), (w, TY - 2 * w, TZ)), ("WallR", (TX / 2 - w / 2, 0, TZ / 2), (w, TY - 2 * w, TZ))]
    for nm_, c, sz in parts:
        A.box(PT + "/" + nm_, c, sz, tray, .0010)
        A.collider_box(PT + "/Col" + nm_, c, sz, pm_t)
    # the pin: a free hardened-steel body in the hole (pressed in: post_build), its frame at its bottom's centre
    cx, cy = pn["center_xy"]
    prim = S.rigid(A, PARTS["pin"], (cx, cy, pn["bottom_z"]), 0.0, pn["mass"])
    I = 2.0e-6                                                              # raised for solver stability
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(I, I, I))
    pts = [[PIN_R * math.cos(2 * math.pi * k / 16), PIN_R * math.sin(2 * math.pi * k / 16), z] for k in range(16) for z in (0.0, L)]
    h = A.hull(PARTS["pin"] + "/Col", np.asarray(pts, float), None)
    A.make_collider(h, A.pmat("pin_steel", pn["mu"], pn["mu"] - .05), 0.0003); UsdGeom.Imageable(h).MakeInvisible()
    A.prism(PARTS["pin"] + "/Body", (0.0, 0.0, L / 2), 0.00299, L - 0.0006, A.mat("PinSteel", (.78, .79, .80), .18, .95), 32)
    A.prism(PARTS["pin"] + "/TopFace", (0.0, 0.0, L - 0.00015), 0.0027, 0.0003, A.mat("PinEnd", (.90, .90, .92), .12, .95), 32)
    return {"jig": PJ, "pin": PARTS["pin"], "tray": PT}


def post_build(H, spec):
    """Declared mechanism: the press fit = a breakable D6 joint between the world (the plate is static) and the pin at its
    pressed-in pose: it resists only being pushed down (transZ 0 .. +0.5 mm); the hole holds the pin sideways; PhysX
    breaks it when its constraint force exceeds the hidden push-out force."""
    stage = H["stage"]; pn = spec["pin"]; cx, cy = pn["center_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Retention")
    j = UsdPhysics.Joint.Define(stage, FIT_J)
    j.GetBody1Rel().SetTargets([Sdf.Path(PARTS["pin"])])
    prim = j.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(prim, "transZ"); la.CreateLowAttr(0.0); la.CreateHighAttr(0.0005)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    j.CreateLocalPos0Attr(Gf.Vec3f(float(cx), float(cy), float(pn["bottom_z"]))); j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateBreakForceAttr(float(pn["push_out_force_N"])); j.CreateBreakTorqueAttr(1.0e4)
    j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
    return {"press_fit": FIT_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Jig/Tray" in p: return "tray"
    if "/Jig" in p: return "jig"
    if "/Bench/" in p: return "bench"
    return None


def _down_mm(env):
    """How far the pin's bottom is below its pressed-in place (mm)."""
    return 1000.0 * (env.spec["pin"]["bottom_z"] - float(env.part_state("pin")["pos"][2]))


def extra_state(env):
    """30 Hz: how far the pin has gone down from its seat (pin_down_mm); the first drop > 0.5 mm means the declared press
    fit let go (event press_fit_released)."""
    st = getattr(env, "_dp", None)
    if st is None:
        st = env._dp = {"freed": False}
    d = _down_mm(env)
    if not st["freed"] and d > 0.5:
        st["freed"] = True
        env.event("press_fit_released", down_mm=round(d, 2), label="declared: the press fit let go of the pin")
    return {"pin_down_mm": round(d, 2), "pin_freed": bool(st["freed"])}


def hud(env):
    try:
        return f"Measured: pin {_down_mm(env):+.1f} mm down from its seat (out of the plate at +{(env.spec['pin']['bottom_z'] - env.spec['plate']['bottom_z']) * 1000 + env.spec['pin']['length'] * 1000:.0f} mm)"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; pn = sp["pin"]; p = sp["plate"]; t = sp["tray"]
    st = env.part_state("pin")
    objs = {"pin": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                    "diameter_m": 2 * PIN_R, "length_m": pn["length"], "mass_kg": pn["mass"],
                    "note": "pos = the centre of the pin's bottom end (its axis vertical); a hardened steel dowel pressed into "
                            "the plate's through hole, its top below the plate's top face and its bottom 4 mm up from the "
                            "plate's underside"}}
    fx = {"plate": {"center_xy": p["center_xy"], "yaw_deg": p["yaw_deg"], "size_m": list(PLATE), "top_z": p["top_z"],
                    "bottom_z": p["bottom_z"], "note": "steel, on two parallels, bolted to the bench (it does not move)"},
          "hole": {"center_xy": sp["hole"]["center_xy"], "diameter_m": 2 * HOLE_R, "note": "a reamed through hole"},
          "press_fit": {"note": "the pin is pressed into the hole: pushed down it lets go above a force that is not "
                                "reported, then it drops through"},
          "tray": {"center_xy": t["center_xy"], "yaw_deg": t["yaw_deg"], "outer_size_m": list(TRAY), "wall_m": TRAY_WALL,
                   "floor_top_z": t["floor_z"], "note": "between the parallels, under the plate"},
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
    t = BT + PAR_H + PLATE[2]
    return {
        "overview": MAIN_CAM,
        "plate": ((0.62, -0.16, t + 0.30), (0.48, 0.06, t), 26.0),          # from above, onto the plate's top face
        "underside": ((0.75, 0.06, BT + 0.03), (0.48, 0.06, BT + 0.02), 40.0),   # along the gap under the plate, at the tray
    }
