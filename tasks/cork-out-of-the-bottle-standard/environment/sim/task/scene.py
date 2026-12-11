"""Scene module of the RoboDIY Exam task cork-out-of-the-bottle.

Pull the cork out of the wine bottle and put it on the saucer.

A home kitchen (the counter of the capsule task). On the counter stands a full magnum of red wine (a 1.5 l bottle, 105
mm across, 330 mm tall, 3.1 kg), its foil already cut away. Its cork (18 mm across, 44 mm long) sits in the neck's
bore (24 mm across, 2 mm deeper than the cork) with its top flush with the bottle's lip; it is stuck fast: it gives
only once pulled (or pushed) harder than its grip on the glass (hidden: 12-20 N), then slides freely. Nothing of it
stands out of the neck and cork does not seal for a suction cup; between it and the glass there is a 3 mm gap all
round. A saucer stands on the counter in front of the bottle.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool, the
bottle or the cork can touch is a real PhysX collider (the counter, the saucer: static; the bottle: a rigid body of
convex pieces round its bore; the cork: a rigid body); the kitchen around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the cork's grip on the glass, a fixed joint bottle -> cork
that breaks once the cork is pulled (or pushed) harder than the hidden grip (its break force); the cork then slides
freely in the bore, which is 2 mm deeper than the cork.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "cork-out-of-the-bottle"
TITLE = "Cork out of the bottle"
GOAL = "Pull the cork out of the wine bottle and put it on the saucer."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 82000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the cork's seat = declared joint (its grip hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the cork grips the glass."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.95, -0.85, 1.45), (0.46, 0.02, 1.00), 28.0)
PIP_OFF = (0.10, -0.12, 0.05)
PIP_FOCAL = 45.0
PARTS = {"bottle": ROOT + "/Bottle", "cork": ROOT + "/Cork"}
SEALABLE = {"bottle": False, "cork": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SEAT_J = ROOT + "/Mech/CorkGrip"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
BODY_R, BODY_H = 0.0525, 0.200                # the magnum's body: radius, height
SHOULDER_H = 0.060                            # its shoulder (a cone up to the neck)
NECK_R, LIP_R, LIP_H = 0.016, 0.0175, 0.012   # its neck, the lip (bead) at its top
BOT_H = 0.330                                 # the bottle's height
BORE_R, BORE_D = 0.0120, 0.046                # the neck's bore: radius, depth from the lip
BOTTLE_MASS, BOTTLE_MU = 3.1, 0.6
CORK_R, CORK_L, CORK_MASS, CORK_MU = 0.009, 0.044, 0.008, 0.7
PULL = (12.0, 20.0)                           # the cork's grip on the glass (N; hidden)
OUT_MAX, FREE_UP, LOOSE_N = 0.060, 0.046, 0.5 # the seat's range; this far up the cork comes free (break force)
SAUCER_R, SAUCER_H, SAUCER_RIM = 0.060, 0.004, 0.010   # the saucer: radius, floor, rim height above the floor


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.50 + j(0.015), 0.06 + j(0.020)
    sx, sy = 0.38 + j(0.012), -0.20 + j(0.012)
    pull = float(rng.uniform(*PULL))                                   # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + BOT_H
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": top + 0.10,
        "bottle": {"center_xy": r5([bx, by]), "height": BOT_H, "top_z": round(top, 5), "body_r": BODY_R, "neck_r": NECK_R, "lip_r": LIP_R,
                   "bore_r": BORE_R, "mass": BOTTLE_MASS},
        "cork": {"top_xyz": r5([bx, by, top]), "r": CORK_R, "length": CORK_L, "mass": CORK_MASS, "pull_N": round(pull, 3)},
        "saucer": {"center_xy": r5([sx, sy]), "r": SAUCER_R, "floor_z": round(BT + SAUCER_H, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cork.pull_N (how hard the cork grips the glass)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------- the kitchen
def add_backdrop(A, spec):
    """Visual-only kitchen: tiled floor, walls, a splashback behind the counter, wall cabinets, a window, a fridge, a
    kettle and a fruit bowl. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 3.0)
    XW = COUNTER_X1 + 0.06
    A.box(P + "/BackWall", (XW + 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("KitchenWall", (.90, .87, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), A.mat("KitchenWall2", (.86, .84, .78), .85), .002, 3.0)
    A.box(P + "/Splashback", (XW - 0.005, 0.15, BT + 0.30), (0.01, 1.4, 0.56), A.mat("SplashTiles", (.62, .72, .74), .3), .001, 6.0)
    cab = A.mat("KitchenCabinetSage", (.48, .56, .47), .5); handle = A.mat("CabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-0.30, 0.25, 0.80)):
        A.box(P + f"/WallCab{i}", (XW - 0.18, yy, 2.05), (0.34, 0.54, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (XW - 0.355, yy + 0.20, 1.80), (0.012, 0.012, 0.12), handle, .002)
    A.box(P + "/Window", (0.2, 1.585, 1.55), (1.2, 0.01, 0.8), A.mat("WindowSky", (.75, .85, .95), .2, 0, emissive=(1.6, 1.8, 2.1)), .002)
    A.box(P + "/Fridge", (-0.80, 1.25, 0.95), (0.70, 0.66, 1.90), A.mat("FridgeSteel", (.78, .79, .80), .25, .8), .02)
    A.prism(P + "/Kettle", (0.62, 0.58, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (0.20, 0.55, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.20 + dx, 0.55 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
    lamp = A.mat("KitchenLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.0, 8.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    return info


def add_counter(A, spec):
    """The counter: a 40 mm laminate top (collider) on sage cabinets, the robot's riser plate."""
    top = A.mat("CounterLaminate", (.82, .80, .76), .35)
    front = A.mat("CounterFronts", (.42, .50, .42), .5)
    x0, x1, y0, y1 = COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .6, .55))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), front, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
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
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _circle(n, r, z, x=0.0, y=0.0):
    return [[x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n), z] for k in range(n)]


def _ring(A, P, x, y, ri, ro, z0, z1, pm, n=24, mat=None, invisible=True):
    """n convex segments of a ring (inner faces at ri, outer at ro)."""
    half = math.pi / n
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c_, s_ = math.cos(a + da), math.sin(a + da)
            for rr in (ri / math.cos(half), ro / math.cos(half)):
                for z in (z0, z1):
                    pts.append([x + rr * c_, y + rr * s_, z])
        h = A.hull(f"{P}/Seg{k:02d}", pts, mat); A.make_collider(h, pm, .0004)
        if invisible:
            UsdGeom.Imageable(h).MakeInvisible()


def add_task(A, spec):
    """The magnum (a rigid body, origin = the middle of its base: its body, shoulder and the neck under the bore as hulls,
    the neck and its lip as rings of 24 convex sectors round the bore; its label visual), the cork (a rigid body, origin
    = the middle of its top face), the saucer (static), a wine glass (visual)."""
    b = spec["bottle"]; bx, by = b["center_xy"]; B = PARTS["bottle"]
    glass = A.mat("MagnumGlass", (.05, .16, .08), .08, 0.0); pb = A.pmat("bottle_glass", BOTTLE_MU, BOTTLE_MU * 0.9)
    S._rigid(A, B, (bx, by, BT), 0.0, BOTTLE_MASS)
    h = A.hull(B + "/Body", _circle(40, BODY_R, 0.0) + _circle(40, BODY_R, BODY_H), glass); A.make_collider(h, pb, .0005)
    h = A.hull(B + "/Shoulder", _circle(40, BODY_R, BODY_H) + _circle(40, NECK_R, BODY_H + SHOULDER_H), glass); A.make_collider(h, pb, .0005)
    zb = BOT_H - BORE_D                                                # the bore's floor
    h = A.hull(B + "/NeckFoot", _circle(24, NECK_R, BODY_H + SHOULDER_H) + _circle(24, NECK_R, zb), glass); A.make_collider(h, pb, .0004)
    _ring(A, B + "/Neck", 0.0, 0.0, BORE_R, NECK_R, zb, BOT_H - LIP_H, pb, n=24, mat=glass, invisible=False)
    _ring(A, B + "/Lip", 0.0, 0.0, BORE_R, LIP_R, BOT_H - LIP_H, BOT_H, pb, n=24, mat=glass, invisible=False)
    A.prism(B + "/BoreShade", (0.0, 0.0, zb + 0.0003), BORE_R, 0.0004, A.mat("WineDark", (.12, .02, .04), .3), 24)
    paper = A.mat("LabelCream", (.90, .86, .74), .7); ink = A.mat("LabelInk", (.45, .06, .08), .5)
    A.prism(B + "/Label", (0.0, 0.0, 0.095), BODY_R + 0.0004, 0.090, paper, 48)
    A.prism(B + "/LabelBand", (0.0, 0.0, 0.125), BODY_R + 0.0007, 0.012, ink, 48)
    A.prism(B + "/NeckLabel", (0.0, 0.0, 0.250), NECK_R + 0.0035, 0.012, ink, 32, r_top=NECK_R + 0.0005)
    # the cork
    c = spec["cork"]; C = PARTS["cork"]; ct = c["top_xyz"]
    S._rigid(A, C, (float(ct[0]), float(ct[1]), float(ct[2])), 0.0, CORK_MASS)
    corkm = A.mat("Cork", (.62, .45, .28), .85)
    h = A.hull(C + "/Body", _circle(28, CORK_R, -CORK_L) + _circle(28, CORK_R, 0.0), corkm)
    A.make_collider(h, A.pmat("cork", CORK_MU, CORK_MU), .0003)
    A.prism(C + "/Stamp", (0.0, 0.0, -0.0002), CORK_R - 0.002, 0.0004, A.mat("CorkStamp", (.40, .12, .12), .8), 24)
    A.prism(C + "/WineEnd", (0.0, 0.0, -CORK_L + 0.0003), CORK_R - 0.0003, 0.0006, A.mat("CorkWine", (.35, .05, .08), .7), 24)
    # the saucer
    sc = spec["saucer"]; sx, sy = sc["center_xy"]; Sd = ROOT + "/Saucer"
    china = A.mat("SaucerChina", (.94, .94, .92), .25); ps = A.pmat("china", .5, .45)
    h = A.hull(Sd + "/Floor", _circle(40, SAUCER_R, BT, sx, sy) + _circle(40, SAUCER_R, BT + SAUCER_H, sx, sy), china); A.make_collider(h, ps, .0004)
    _ring(A, Sd + "/Rim", sx, sy, SAUCER_R - 0.006, SAUCER_R, BT + SAUCER_H, BT + SAUCER_H + SAUCER_RIM, ps, n=28, mat=china, invisible=False)
    # a wine glass (visual), behind the bottle
    gx, gy = bx + 0.06, by + 0.17; gl = A.mat("WineGlass", (.85, .88, .90), .05, 0.0, opacity=0.35)
    A.prism(ROOT + "/WineGlass/Foot", (gx, gy, BT + 0.002), 0.035, 0.004, gl, 32)
    A.prism(ROOT + "/WineGlass/Stem", (gx, gy, BT + 0.050), 0.004, 0.092, gl, 16)
    A.prism(ROOT + "/WineGlass/Bowl", (gx, gy, BT + 0.140), 0.030, 0.090, gl, 32, r_top=0.040)
    return {"bottle": B, "cork": C, "saucer": Sd}


def post_build(H, spec):
    """Declared mechanism: the cork's grip on the glass = a fixed joint bottle -> cork that breaks once loaded harder than
    the hidden grip (its break force): the cork then slides freely in the bore (2 mm deeper than it)."""
    stage = H["stage"]; c = spec["cork"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, SEAT_J)
    k.GetBody0Rel().SetTargets([Sdf.Path(PARTS["bottle"])]); k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["cork"])])
    k.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, float(BOT_H))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    PhysxSchema.PhysxJointAPI.Apply(k.GetPrim())
    k.CreateBreakForceAttr(float(c["pull_N"])); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"cork_grip": SEAT_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))




# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Saucer" in p: return "saucer"
    if "/Bench/" in p: return "counter"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def geom(spec, cs, bs):
    """The cork's top above the bottle's lip along the bottle's axis (m), its middle from the saucer's middle (radial, m)
    and above the saucer's floor (m), its tilt; the bottle's tilt (deg) and how far its base has moved (m)."""
    pc = np.asarray(cs["pos"], float); Rc = _R(cs["quat_wxyz"]); pb = np.asarray(bs["pos"], float); Rb = _R(bs["quat_wxyz"])
    up = float((Rb.T @ (pc - pb))[2] - BOT_H)
    mid = pc + Rc @ np.array([0.0, 0.0, -CORK_L / 2]); sc = spec["saucer"]
    b0 = spec["bottle"]["center_xy"]
    return {"up": up, "mid": mid, "saucer_r": float(math.hypot(mid[0] - sc["center_xy"][0], mid[1] - sc["center_xy"][1])),
            "saucer_up": float(mid[2] - sc["floor_z"]), "cork_tilt": math.degrees(math.acos(max(-1.0, min(1.0, float(Rc[2, 2]))))),
            "bottle_tilt": math.degrees(math.acos(max(-1.0, min(1.0, float(Rb[2, 2]))))),
            "bottle_moved": float(math.hypot(pb[0] - b0[0], pb[1] - b0[1]))}


def extra_state(env):
    """30 Hz: cork_up_mm (its top above the bottle's lip, along the bottle's axis), cork_saucer_r_mm (its middle from the
    saucer's middle, across), cork_saucer_up_mm (its middle above the saucer's floor), cork_tilt_deg, bottle_tilt_deg,
    bottle_moved_mm (its base from where it stood). Events: cork_moving (5 mm up), cork_out (46 mm: out of the neck)."""
    st = getattr(env, "_ck", None)
    if st is None:
        st = env._ck = {"moving": False, "out": False}
    g = geom(env.spec, env.part_state("cork"), env.part_state("bottle"))
    if not st["moving"] and g["up"] > 0.005:
        st["moving"] = True
        env.event("cork_moving", label="the cork is coming up")
    if not st["out"] and g["up"] >= FREE_UP:
        st["out"] = True
        env.event("cork_out", label="the cork is out of the neck")
    return {"cork_up_mm": round(1000 * g["up"], 2), "cork_saucer_r_mm": round(1000 * g["saucer_r"], 2), "cork_saucer_up_mm": round(1000 * g["saucer_up"], 2),
            "cork_tilt_deg": round(g["cork_tilt"], 2), "bottle_tilt_deg": round(g["bottle_tilt"], 2), "bottle_moved_mm": round(1000 * g["bottle_moved"], 2)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the cork's grip on the glass is a fixed joint bottle -> cork breaking at the hidden grip force; no run-time changes. "
                    "No pose writes."}


def hud(env):
    try:
        g = geom(env.spec, env.part_state("cork"), env.part_state("bottle"))
        return f"Measured: cork {1000 * g['up']:.0f} mm up (44 mm long)"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return np.asarray(env.part_state("cork")["pos"], float)


def privileged_observation(env):
    sp = env.spec; sc = sp["saucer"]
    cs = env.part_state("cork"); bs = env.part_state("bottle"); g = geom(sp, cs, bs)
    objs = {"cork": {"pos": np.round(cs["pos"], 5).tolist(), "quat_wxyz": np.round(cs["quat_wxyz"], 5).tolist(), "up_m": round(g["up"], 5),
                     "r_m": CORK_R, "length_m": CORK_L, "mass_kg": CORK_MASS, "friction": CORK_MU,
                     "note": "pos = the middle of its top face (flush with the lip when seated); up_m = above the lip along the "
                             "bottle's axis; it gives only once pulled (or pushed) harder than its grip on the glass (not reported), "
                             "then slides freely; the bore is 2 mm deeper than it; out of the neck at 44 mm"},
            "bottle": {"pos": np.round(bs["pos"], 5).tolist(), "quat_wxyz": np.round(bs["quat_wxyz"], 5).tolist(), "height_m": BOT_H,
                       "body_r_m": BODY_R, "neck_r_m": NECK_R, "lip_r_m": LIP_R, "bore_r_m": BORE_R, "mass_kg": BOTTLE_MASS,
                       "note": "pos = the middle of its base; a full magnum standing free on the counter"}}
    fx = {"saucer": {"center_xy": sc["center_xy"], "r_m": SAUCER_R, "floor_z": sc["floor_z"], "rim_h_m": SAUCER_RIM},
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


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    t = BT + BOT_H
    return {
        "overview": MAIN_CAM,
        "bottle": ((0.30, -0.12, t + 0.06), (0.50, 0.06, t - 0.02), 32.0),
        "neck_top": ((0.56, -0.02, t + 0.25), (0.50, 0.06, t), 26.0),
        "saucer": ((0.55, -0.45, BT + 0.35), (0.38, -0.20, BT + 0.02), 26.0),
    }
