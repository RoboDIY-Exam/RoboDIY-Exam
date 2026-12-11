"""Scene module of the RoboDIY Exam task cap-off-the-bottle.

Get the crown cap off the bottle.

A kitchen. On the counter in front of the robot a glass bottle stands in a bottle holder (it does not move): a body
60 mm across, a shoulder up to a neck 25 mm across, and on its mouth, 230 mm up, a crown cap: a steel disc 32 mm across
whose skirt is crimped round the mouth's bead and flares out at its lower edge (32.6 mm across), 6.5 mm below the cap's
top. 6 mm below the flare a glass collar (a neck ring 40 mm across) rings the neck: under the cap's edge a slot 6 mm high.
The cap's paint is glossy (mu 0.15): pinched by the stock fingers (70 N per jaw) it holds at most about 21 N, and the
crimp lets go only of a pull up above a hidden force (40-60 N). The fingers (9 mm thick) do not fit the slot, and the
collar keeps their corners out from under the flare: the cap has to be caught under its edge with something thin.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything the cap and the
tools can touch is a real PhysX collider (the counter top, the holder, the bottle: its body, shoulder, neck, collar and a
band at its mouth; the cap: its top disc, a ring of skirt sectors and a ring of flare sectors, 2.5 mm thick); the room around is visual only.
The holder and the bottle are static.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the crimp: a breakable D6 joint world -> cap
(/World/Cell/Mech/Crimp) that keeps the cap square on the mouth (rotX, rotY, rotZ locked) and stops it rising (transZ
limited to [-10, 0] mm: the mouth carries its weight), x and y free (the band holds it sideways); PhysX breaks it when
its force exceeds the hidden pull-off force; then the cap is free. (Breaking on a torque instead, a pry, did not work:
the stock jaws merely closing on the cap broke a torque limit of 1.0-1.5 and of 10-15 alike.)
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "cap-off-the-bottle"
TITLE = "Cap off the bottle"
GOAL = "Get the crown cap off the bottle."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 54000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · crimp = declared breakable joint (pull-off force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the crimp holds the cap."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.95, -0.85, 1.40), (0.46, -0.02, 0.95), 28.0)
PIP_OFF = (0.10, -0.12, 0.06)
PIP_FOCAL = 45.0
PARTS = {"cap": ROOT + "/Cap"}
SEALABLE = {"cap": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
CRIMP_J = ROOT + "/Mech/Crimp"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
BODY_R, BODY_H = 0.030, 0.150                 # the bottle: body radius, its top (the shoulder's start)
NECK_R, NECK_Z0 = 0.0125, 0.195               # the neck: radius, from this height (the shoulder's end)
MOUTH_Z = 0.230                               # the glass's top
BEAD_R, BEAD_H = 0.0135, 0.005                # the mouth's bead
CAP_R, CAP_T = 0.0160, 0.0010                 # the cap: top disc radius and thickness
SKIRT_IN, SKIRT_OUT, SKIRT_H = 0.0140, 0.0156, 0.0055   # the skirt (from the cap's top down)
FLARE_R, FLARE_H = 0.0163, 0.0010             # the flare at the skirt's lower edge: radius, height
FLARE_COL_UP = 0.0015                         # its collider reaches 1.5 mm higher (2.5 mm thick: a lip does not pass through it)
CAP_MASS, CAP_MU = 0.012, 0.15              # (heavier than a real 3 g cap: a 3 g body let the tool's lip pass through it)
PULL_N = (40.0, 60.0)                         # the crimp lets go of a pull up above this (hidden)
COLLAR_R, COLLAR_GAP, COLLAR_H = 0.020, 0.006, 0.004   # the neck's collar: radius, below the flare's bottom, height
HOLDER_R, HOLDER_H = 0.040, 0.060             # the bottle holder (a cup round the bottle's foot)
OFF_R_MM = 25.0                               # success: the cap's centre this far from the bottle's axis (or fallen)


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.47 + j(0.015), 0.04 + j(0.030)
    pull = float(rng.uniform(*PULL_N))        # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + MOUTH_Z + 0.06,
        "counter": {"top_z": BT, "x": [COUNTER_X0, COUNTER_X1], "y": [COUNTER_Y0, COUNTER_Y1]},
        "bottle": {"center_xy": r5([bx, by]), "body_r": BODY_R, "neck_r": NECK_R, "mouth_z": round(BT + MOUTH_Z, 5)},
        "cap": {"r": CAP_R, "top_z": round(BT + MOUTH_Z + CAP_T, 5), "flare_bottom_z": round(BT + MOUTH_Z + CAP_T - SKIRT_H - FLARE_H, 5),
                "flare_r": FLARE_R, "mass": CAP_MASS, "pull_N": round(pull, 3)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cap.pull_N (the pull that the crimp lets go of)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 1.05], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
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
    A.prism(P + "/Kettle", (0.55, 0.58, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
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
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .45, .4))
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
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _ring(A, path, r_in, r_out, z0, z1, pm=None, look=None, n=24, cx=0.0, cy=0.0, offset=0.0003):
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        pts = [[cx + r * math.cos(a), cy + r * math.sin(a), z] for a in (a0, a1) for r in (r_in, r_out) for z in (z0, z1)]
        _hull(A, path + f"{k:02d}", pts, look=look, pm=pm, offset=offset)


def add_task(A, spec):
    b = spec["bottle"]; bx, by = b["center_xy"]; z0 = BT
    glass = A.mat("BottleGlass", (.22, .36, .16), .08, opacity=0.8); label = A.mat("BottleLabel", (.92, .86, .62), .6)
    pm_glass = A.pmat("bottle_glass", .4, .35)
    P = ROOT + "/Bottle"
    body = _prism(_poly(BODY_R, 32), z0, z0 + BODY_H, bx, by)
    _hull(A, P + "/BodyCol", body, pm=pm_glass); _hull(A, P + "/Body", body, glass)
    sh = []
    for k in range(7):
        t = k / 6.0; r = BODY_R + (NECK_R - BODY_R) * (1 - math.cos(t * math.pi / 2)); z = z0 + BODY_H + (NECK_Z0 - BODY_H) * math.sin(t * math.pi / 2)
        sh += [[bx + x, by + y, z] for x, y in _poly(r, 32)]
    _hull(A, P + "/ShoulderCol", sh, pm=pm_glass); _hull(A, P + "/Shoulder", sh, glass)
    neck = _prism(_poly(NECK_R, 32), z0 + NECK_Z0 - 0.002, z0 + MOUTH_Z, bx, by)
    _hull(A, P + "/NeckCol", neck, pm=pm_glass); _hull(A, P + "/Neck", neck, glass)
    _ring(A, P + "/BandCol", NECK_R - 0.002, BEAD_R, z0 + MOUTH_Z - 0.001, z0 + MOUTH_Z, pm=pm_glass, cx=bx, cy=by)
    _hull(A, P + "/Bead", _prism(_poly(BEAD_R, 32), z0 + MOUTH_Z - BEAD_H, z0 + MOUTH_Z - 0.0002, bx, by), glass)
    cz1 = z0 + MOUTH_Z + CAP_T - SKIRT_H - FLARE_H - COLLAR_GAP                 # the collar's top: 6 mm below the flare
    _ring(A, P + "/CollarCol", NECK_R - 0.002, COLLAR_R, cz1 - COLLAR_H, cz1, pm=pm_glass, cx=bx, cy=by, n=32)
    _ring(A, P + "/Collar", NECK_R - 0.002, COLLAR_R, cz1 - COLLAR_H, cz1, look=glass, cx=bx, cy=by, n=48)
    _hull(A, P + "/Label", _prism(_poly(BODY_R + 0.0004, 32), z0 + 0.045, z0 + 0.120, bx, by), label)
    # the holder: a cup round the bottle's foot (static)
    H = ROOT + "/Holder"; wood = A.mat("HolderWood", (.55, .38, .22), .6); pm_wood = A.pmat("holder_wood", .5, .45)
    A.prism(H + "/Base", (bx, by, z0 + 0.004), HOLDER_R + 0.02, 0.008, wood, 32)
    _ring(A, H + "/WallCol", BODY_R + 0.0005, HOLDER_R, z0 + 0.008, z0 + HOLDER_H, pm=pm_wood, cx=bx, cy=by, n=16)
    _ring(A, H + "/Wall", BODY_R + 0.0005, HOLDER_R, z0 + 0.008, z0 + HOLDER_H, look=wood, cx=bx, cy=by, n=16)
    # the cap: a free body on the mouth (its frame at the top disc's underside, on the glass's top)
    CP = PARTS["cap"]; c = spec["cap"]
    cp = S._rigid(A, CP, (float(bx), float(by), float(z0 + MOUTH_Z)), 0.0, CAP_MASS)
    UsdPhysics.MassAPI(cp).CreateDiagonalInertiaAttr(Gf.Vec3f(4e-6, 4e-6, 6e-6))
    pm_cap = A.pmat("cap_paint", CAP_MU, CAP_MU, "min")
    red = A.mat("CapRed", (.72, .08, .07), .25, .6); steel = A.mat("CapSteel", (.70, .71, .72), .3, .9)
    _hull(A, CP + "/TopCol", _prism(_poly(CAP_R, 32), 0.0, CAP_T), pm=pm_cap)
    _hull(A, CP + "/Top", _prism(_poly(CAP_R, 48), 0.0, CAP_T), red)
    _ring(A, CP + "/SkirtCol", SKIRT_IN, SKIRT_OUT, CAP_T - SKIRT_H, 0.0, pm=pm_cap, offset=0.0002)
    _ring(A, CP + "/Skirt", SKIRT_IN, SKIRT_OUT, CAP_T - SKIRT_H, 0.0, look=red)
    _ring(A, CP + "/FlareCol", SKIRT_IN, FLARE_R, CAP_T - SKIRT_H - FLARE_H, CAP_T - SKIRT_H + FLARE_COL_UP, pm=pm_cap, offset=0.0002)
    _ring(A, CP + "/Flare", SKIRT_IN, FLARE_R, CAP_T - SKIRT_H - FLARE_H, CAP_T - SKIRT_H, look=steel, n=21)
    A.prism(CP + "/Logo", (0.0, 0.0, CAP_T + 0.00005), 0.009, 0.0001, A.mat("CapLogo", (.95, .85, .30), .4, .3), 32)
    return {"bottle": P, "holder": H, "cap": CP}


def post_build(H, spec):
    """Declared mechanism: the crimp = a breakable D6 joint world -> cap (rotations locked; transZ limited to [-10, 0] mm
    so that only a pull up loads it; x and y free: the band at the mouth holds it sideways); PhysX breaks it when its
    force exceeds the hidden pull-off force."""
    stage = H["stage"]; c = spec["cap"]; bx, by = spec["bottle"]["center_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.Joint.Define(stage, CRIMP_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["cap"])])
    kp = k.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(kp, "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(0.0)
    for ax in ("rotX", "rotY", "rotZ"):                               # low > high: the axis is locked
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(bx), float(by), float(BT + MOUTH_Z))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(c["pull_N"])); k.CreateBreakTorqueAttr(1.0e6)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"crimp": CRIMP_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Bottle/" in p: return "bottle"
    if "/Holder/" in p: return "holder"
    if "/Bench/" in p: return "counter"
    return None


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def cap_geom(spec, st):
    """The cap's centre (world), its distance from the bottle's axis (mm), its height above its seat (mm), its tilt."""
    p = np.asarray(st["pos"], float); R = _rotm(st["quat_wxyz"])
    c = p + R @ np.array([0.0, 0.0, (CAP_T - SKIRT_H) / 2])
    bx, by = spec["bottle"]["center_xy"]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    return {"center": c, "off_mm": 1000.0 * math.hypot(c[0] - bx, c[1] - by), "up_mm": 1000.0 * (float(p[2]) - (BT + MOUTH_Z)),
            "tilt_deg": tilt}


def is_off(g):
    """Off the bottle: its centre 25 mm or more from the bottle's axis, or 20 mm or more below the mouth (fallen)."""
    return g["off_mm"] >= OFF_R_MM or g["up_mm"] <= -20.0


def extra_state(env):
    """30 Hz: cap_off_mm (its centre from the bottle's axis), cap_up_mm (its frame above its seat on the mouth),
    cap_tilt_deg, unseated (latched: the cap has moved 1.5 mm or tilted 5 deg from its seat: the crimp let go), off (the
    cap is off the bottle now); the event cap_off."""
    st = getattr(env, "_bo", None)
    if st is None:
        st = env._bo = {"unseated": False, "off": False}
    g = cap_geom(env.spec, env.part_state("cap"))
    if not st["unseated"] and (abs(g["up_mm"]) > 1.5 or g["tilt_deg"] > 5.0 or g["off_mm"] > 1.5):
        st["unseated"] = True
        env.event("cap_unseated", label="the crimp lets go")
    off = is_off(g)
    if off and not st["off"]:
        env.event("cap_off", off_mm=round(g["off_mm"], 1), label="the cap is off the bottle")
    st["off"] = off
    return {"cap_off_mm": round(g["off_mm"], 2), "cap_up_mm": round(g["up_mm"], 2), "cap_tilt_deg": round(g["tilt_deg"], 2),
            "unseated": bool(st["unseated"]), "off": bool(off)}


def hud(env):
    try:
        g = cap_geom(env.spec, env.part_state("cap"))
        return f"Measured: cap {g['off_mm']:.1f} mm off the axis · {g['up_mm']:.1f} mm up · tilted {g['tilt_deg']:.0f} deg"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; b = sp["bottle"]; c = sp["cap"]; s = env.part_state("cap")
    objs = {"cap": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "r_m": CAP_R,
                    "flare_r_m": FLARE_R, "height_m": CAP_T + SKIRT_H + FLARE_H, "mass_kg": CAP_MASS,
                    "note": "pos = the middle of its top disc's underside (on the glass's top while seated); its top is 1 mm "
                            "above that; its skirt's flared lower edge 6.5 mm below its top; glossy paint (mu 0.15)"}}
    fx = {"bottle": {"center_xy": b["center_xy"], "mouth_z": b["mouth_z"], "neck_r_m": NECK_R, "bead_r_m": BEAD_R,
                     "body_r_m": BODY_R, "collar_r_m": COLLAR_R,
                     "collar_top_z": round(b["mouth_z"] + CAP_T - SKIRT_H - FLARE_H - COLLAR_GAP, 5)},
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
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "cap_side": ((0.62, -0.30, BT + 0.23), (0.47, 0.04, BT + 0.226), 30.0),     # the cap's edge from the side
        "cap_top": ((0.55, -0.06, BT + 0.52), (0.47, 0.03, BT + 0.23), 26.0),
    }
