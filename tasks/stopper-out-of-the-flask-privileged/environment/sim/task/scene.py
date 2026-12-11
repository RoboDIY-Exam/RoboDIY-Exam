"""Scene module of the RoboDIY Exam task stopper-out-of-the-flask.

Take the glass stopper out of the volumetric flask and lay it on the watch glass.

A biology lab (the lab of the test-tube tasks). On the epoxy bench in front of the robot a 100 mL volumetric flask stands
in a clamp (bolted down): a glass bulb, a long neck 16 mm across and, in its ground-glass mouth 200 mm up, a glass
stopper with a round head (22 mm across, 8 mm tall; two square sockets, 4 mm wide and 3 mm deep, 12 mm apart in its
top) on a collar that rests on the mouth's rim. The
stopper is stuck: it has to be turned (15 deg, either way) before it comes out, and how hard it sticks is hidden
(0.6-0.9 N m). Pulled hard (30 N) while it is still stuck, the flask's neck cracks. The head is round and smooth
(mu 0.1): the stock jaws (70 N each) hold at most about 0.15 N m and 14 N on it, and their tips do not fit its sockets. A
watch glass (a shallow dish 80 mm across) lies on the bench beside the flask.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything the stopper and the
tools can touch is a real PhysX collider (the bench top, the flask: its bulb, neck and rim; the clamp's jaws; the
stopper: its head, stem, collar and plug; the watch glass: its floor and rim); the lab around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the ground-glass seat: a breakable D6 joint world -> stopper
(/World/Cell/Mech/Seat) that keeps it upright in the mouth (rotX, rotY locked) and stops it rising (transZ limited to
[-10, 0] mm: the rim carries its weight; the neck round its plug holds it sideways); its turn about the neck's axis
(rotZ) is resisted by a friction drive: the hidden sticking torque + 0.02 N m, lowered to 0.02 N m by the runtime hook
once it has turned 15 deg either way. PhysX breaks the joint when a pull up exceeds 30 N while it is stuck, and 1 N once
it is loose (the runtime hook lowers the break force too): the stopper is free. Broken while the stopper is still
stuck, the record marks the neck cracked. (A 3 N break force from the start did not work: the stock jaws closing on
the head broke it.)
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "stopper-out-of-the-flask"
TITLE = "Stopper out of the flask"
GOAL = "Take the glass stopper out of the volumetric flask and lay it on the watch glass."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 53000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · stuck stopper = declared joints in the flask's mouth (sticking torque hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the stopper sticks."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.10, -0.70, 1.35), (0.45, 0.0, 0.95), 30.0)
PIP_OFF = (0.10, -0.12, 0.06)
PIP_FOCAL = 50.0
FLASK = ROOT + "/Flask"
PARTS = {"stopper": ROOT + "/Stopper"}
SEALABLE = {"stopper": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SEAT_J = ROOT + "/Mech/Seat"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

BULB_R, BULB_Z = 0.034, 0.036                 # the flask's bulb: radius, its centre above the bench
FOOT_R = 0.024                                # its flat foot
NECK_RO, NECK_RI, NECK_Z0 = 0.0080, 0.0062, 0.062   # the neck: outer, inner radius, from this height up
MOUTH_Z = 0.200                               # the mouth's rim (its top) above the bench
RIM_R, RIM_H = 0.0100, 0.003                  # the rim: radius, height
HEAD_R, HEAD_H = 0.011, 0.008                 # the stopper's round head: radius, height
SOCK_X, SOCK_W, SOCK_D = 0.006, 0.004, 0.003  # its two square sockets: centres at +-x, width, depth
COLLAR_R, COLLAR_H, STEM_R, STEM_H = 0.0090, 0.002, 0.0050, 0.003
PLUG_R, PLUG_L = 0.0058, 0.018                # its ground plug, in the neck
STOP_MASS, STOP_MU = 0.030, 0.10
TWIST_DEG, TWIST_MAX = 15.0, 90.0             # it turns loose after 15 deg either way; the carrier's range
TWIST_FREE_NM = 0.02
TWIST_DAMP = 1.0e4                             # the twist drive's damping (N m s/rad): below its cap it creeps < 0.01 deg/s
BREAK_N, LOOSE_BREAK_N = 30.0, 1.0            # the seat lets go of a pull up above this: stuck, loose
STICK_NM = (0.6, 0.9)                         # how hard it sticks (hidden)
GLASS_R, GLASS_H, GLASS_T = 0.040, 0.008, 0.002   # the watch glass: radius, rim height, floor


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    fx, fy = 0.47 + j(0.015), 0.04 + j(0.025)
    gx, gy = 0.40 + j(0.015), -0.20 + j(0.015)
    head_deg = float(rng.uniform(0.0, 180.0)) # the line of the head's sockets (visible)
    stick = float(rng.uniform(*STICK_NM))     # hidden
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + MOUTH_Z + 0.08,
        "flask": {"center_xy": [round(fx, 5), round(fy, 5)], "bulb_r": BULB_R, "neck_r": NECK_RO, "mouth_z": round(BT + MOUTH_Z, 5)},
        "stopper": {"head_deg": round(head_deg, 3), "head_r": HEAD_R, "head_h": HEAD_H,
                    "collar_z": round(BT + MOUTH_Z, 5), "head_top_z": round(BT + MOUTH_Z + COLLAR_H + STEM_H + HEAD_H, 5),
                    "stick_Nm": round(stick, 4), "mass": STOP_MASS},
        "glass": {"center_xy": [round(gx, 5), round(gy, 5)], "r": GLASS_R, "floor_z": round(BT + GLASS_T, 5)},
        "station": {"center_xy": [-0.05, -0.60], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["stopper.stick_Nm (how hard the stopper sticks)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only biology lab: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles, a benchtop
    centrifuge and a pipette stand. No task collision."""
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
    grey = A.mat("CentrifugeGrey", (.78, .80, .82), .4, .2)
    A.box(P + "/Centrifuge/Body", (-0.18, 0.60, BENCH_Z + 0.11), (0.30, 0.34, 0.22), grey, .02)
    A.prism(P + "/Centrifuge/Lid", (-0.18, 0.60, BENCH_Z + 0.225), 0.13, 0.012, A.mat("CentrifugeLid", (.25, .45, .70), .3), 32)
    A.box(P + "/Pipettes/Base", (0.60, 0.62, BENCH_Z + 0.01), (0.16, 0.10, 0.02), A.mat("PipStand", (.15, .15, .17), .5), .004)
    for i in range(3):
        A.prism(P + f"/Pipettes/P{i}", (0.56 + 0.04 * i, 0.62, BENCH_Z + 0.16), 0.008, 0.26, A.mat("PipetteBody", (.88, .88, .86), .4), 12)
    # a wash bottle and a rack of clean tubes beside the stand (visual)
    A.prism(P + "/WashBottle", (0.66, -0.20, BENCH_Z + 0.09), 0.035, 0.18, A.mat("WashBottle", (.92, .92, .88), .3, opacity=0.8), 24)
    A.prism(P + "/WashBottleCap", (0.66, -0.20, BENCH_Z + 0.19), 0.012, 0.02, A.mat("WashCapRed", (.75, .12, .10), .4), 16)
    rk = A.mat("TubeRackWhite", (.92, .92, .90), .45); glass = A.mat("CleanGlass", (.86, .90, .92), .1, opacity=0.45)
    A.box(P + "/CleanRack/Base", (0.30, 0.42, BENCH_Z + 0.004), (0.14, 0.05, 0.008), rk, .002)
    A.box(P + "/CleanRack/Top", (0.30, 0.42, BENCH_Z + 0.064), (0.14, 0.05, 0.006), rk, .002)
    for k in range(5):
        A.prism(P + f"/CleanRack/Tube{k}", (0.25 + 0.025 * k, 0.42, BENCH_Z + 0.068), 0.009, 0.12, glass, 20)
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


def _prism(poly, z0, z1):
    return [[x, y, z] for x, y in poly for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _ring(A, path, r_in, r_out, z0, z1, pm=None, look=None, n=16, cx=0.0, cy=0.0):
    """A ring of n convex sectors (colliders with pm, visuals with look)."""
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        pts = [[cx + r * math.cos(a), cy + r * math.sin(a), z] for a in (a0, a1) for r in (r_in, r_out) for z in (z0, z1)]
        _hull(A, path + f"{k:02d}", pts, look=look, pm=pm)


def _q_z(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))


def _circle_part(r, keep, extra):
    """The points of a 48-gon of radius r that satisfy keep(x, y), plus extra points: one convex piece of a disc."""
    pts = [[x, y] for x, y in _poly(r, 48) if keep(x, y)] + extra
    return pts


def head_pieces():
    """The head's top layer (SOCK_D deep), cut by the two square sockets (|x| from SOCK_X - SOCK_W/2 to SOCK_X + SOCK_W/2,
    |y| < SOCK_W/2), as convex pieces in the plane: a middle bar, two end caps and four side pieces."""
    r = HEAD_R; a, b, h = SOCK_X - SOCK_W / 2, SOCK_X + SOCK_W / 2, SOCK_W / 2
    ya, yb = math.sqrt(r * r - a * a), math.sqrt(r * r - b * b)
    out = [("Mid", _circle_part(r, lambda x, y: abs(x) < a, [[a, ya], [a, -ya], [-a, ya], [-a, -ya]]))]
    for sx, nm in ((1, "P"), (-1, "M")):
        out.append(("End" + nm, _circle_part(r, lambda x, y, sx=sx: sx * x > b, [[sx * b, yb], [sx * b, -yb]])))
        for sy, nn in ((1, "P"), (-1, "M")):
            pts = [[sx * a, sy * h], [sx * b, sy * h], [sx * b, sy * yb], [sx * a, sy * ya]]
            pts += [[x, y] for x, y in _poly(r, 48) if a < sx * x < b and sy * y > 0]
            out.append(("Side" + nm + nn, pts))
    return out


def stopper_shape():
    """The stopper's pieces in its own frame (z = 0 at its collar's underside, on the mouth's rim): plug, collar, stem,
    the head's solid lower part and its top layer round the two sockets (along x)."""
    z1 = COLLAR_H; z2 = z1 + STEM_H; z3 = z2 + HEAD_H
    out = [("Plug", _prism(_poly(PLUG_R, 16), -PLUG_L, 0.0)), ("Collar", _prism(_poly(COLLAR_R, 24), 0.0, z1)),
           ("Stem", _prism(_poly(STEM_R, 16), z1, z2)), ("Head", _prism(_poly(HEAD_R, 48), z2, z3 - SOCK_D))]
    out += [("Top" + nm, _prism(pts, z3 - SOCK_D, z3)) for nm, pts in head_pieces()]
    return out


def add_task(A, spec):
    st = A.stage; f = spec["flask"]; fx, fy = f["center_xy"]; sp = spec["stopper"]
    glass_look = A.mat("FlaskGlass", (.84, .90, .93), .05, opacity=0.35)
    water = A.mat("FlaskWater", (.55, .72, .86), .1, opacity=0.45)
    stop_look = A.mat("StopperGlass", (.80, .88, .90), .08, opacity=0.75)
    frost = A.mat("GroundGlass", (.88, .90, .90), .7, opacity=0.85)
    mark = A.mat("FlaskMark", (.08, .08, .10), .5)
    pm_glass = A.pmat("glass", .4, .35); pm_stop = A.pmat("stopper_glass", STOP_MU, STOP_MU, "min")
    # ---- the flask (static): bulb, neck and rim
    bulb = []
    for lat in np.linspace(-0.72, 1.0, 9):
        z = BULB_Z + BULB_R * math.sin(lat * math.pi / 2)
        r = BULB_R * math.cos(lat * math.pi / 2)
        if z < 0.0:
            continue
        bulb += [[fx + x, fy + y, BT + z] for x, y in _poly(max(r, 0.004), 24)]
    bulb += [[fx + x, fy + y, BT] for x, y in _poly(FOOT_R, 24)]
    _hull(A, FLASK + "/BulbCol", bulb, pm=pm_glass)
    _hull(A, FLASK + "/Bulb", bulb, glass_look)
    _hull(A, FLASK + "/Water", [[fx + 0.94 * (x - fx), fy + 0.94 * (y - fy), max(BT + 0.002, BT + 0.94 * (z - BT - BULB_Z) + BULB_Z)] for x, y, z in bulb], water)
    _ring(A, FLASK + "/NeckCol", NECK_RI, NECK_RO, BT + NECK_Z0, BT + MOUTH_Z - RIM_H, pm=pm_glass, cx=fx, cy=fy)
    _ring(A, FLASK + "/Neck", NECK_RI, NECK_RO, BT + NECK_Z0, BT + MOUTH_Z - RIM_H, look=glass_look, cx=fx, cy=fy)
    _ring(A, FLASK + "/RimCol", NECK_RI, RIM_R, BT + MOUTH_Z - RIM_H, BT + MOUTH_Z, pm=pm_glass, cx=fx, cy=fy)
    _ring(A, FLASK + "/Rim", NECK_RI, RIM_R, BT + MOUTH_Z - RIM_H, BT + MOUTH_Z, look=glass_look, cx=fx, cy=fy)
    _hull(A, FLASK + "/NeckWater", _prism([[fx + x, fy + y] for x, y in _poly(NECK_RI - 0.0003, 16)], BT + NECK_Z0, BT + 0.150), water)
    _ring(A, FLASK + "/Mark", NECK_RO, NECK_RO + 0.0002, BT + 0.1495, BT + 0.1505, look=mark, n=24, cx=fx, cy=fy)
    # the clamp and its stand (visual): a jaw pair round the neck from +y, a boss and a rod on a base plate
    steel = A.mat("StandSteel", (.62, .64, .66), .3, .9); cork = A.mat("ClampCork", (.62, .45, .28), .8)
    A.box(ROOT + "/Stand/Base", (fx, fy + 0.14, BT + 0.006), (0.12, 0.08, 0.012), A.mat("StandBase", (.18, .20, .22), .5, .4), .003)
    A.prism(ROOT + "/Stand/Rod", (fx, fy + 0.15, BT + 0.16), 0.006, 0.30, steel, 16)
    A.box(ROOT + "/Stand/Arm", (fx, fy + 0.08, BT + 0.115), (0.012, 0.13, 0.012), steel, .002)
    for s_ in (-1, 1):
        A.box(ROOT + f"/Stand/Jaw{'P' if s_ > 0 else 'M'}", (fx + s_ * 0.0105, fy + 0.006, BT + 0.115), (0.005, 0.026, 0.020), cork, .002)
    # ---- the stopper: a free body in the mouth (its frame at its collar's underside, on the rim)
    SP = PARTS["stopper"]
    sb = S._rigid(A, SP, (float(fx), float(fy), float(BT + MOUTH_Z)), float(sp["head_deg"]), STOP_MASS)
    UsdPhysics.MassAPI(sb).CreateDiagonalInertiaAttr(Gf.Vec3f(4e-6, 4e-6, 3e-6))
    for name, pts in stopper_shape():
        _hull(A, SP + "/Col" + name, pts, pm=pm_stop, offset=0.0002)
        _hull(A, SP + "/" + name, pts, frost if name == "Plug" else stop_look)
    # ---- the watch glass
    g = spec["glass"]; gx, gy = g["center_xy"]
    G = ROOT + "/WatchGlass"
    _hull(A, G + "/FloorCol", [[x + gx, y + gy, z] for x, y, z in _prism(_poly(GLASS_R, 32), BT, BT + GLASS_T)], pm=pm_glass)
    _hull(A, G + "/Floor", [[x + gx, y + gy, z] for x, y, z in _prism(_poly(GLASS_R, 48), BT, BT + GLASS_T)], glass_look)
    _ring(A, G + "/RimCol", GLASS_R - 0.003, GLASS_R, BT + GLASS_T, BT + GLASS_H, pm=pm_glass, n=24, cx=gx, cy=gy)
    _ring(A, G + "/Rim", GLASS_R - 0.003, GLASS_R, BT + GLASS_T, BT + GLASS_H, look=glass_look, n=24, cx=gx, cy=gy)
    return {"flask": FLASK, "stopper": SP, "glass": G}


def post_build(H, spec):
    """Declared mechanism: the seat = a breakable D6 joint world -> stopper (rotX, rotY locked; transZ limited to
    [-10, 0] mm; transX, transY free: the neck holds the plug sideways; rotZ free with a friction drive: a stiff damper
    (1e4 N m s/rad, so a torque below its cap only creeps) capped at the hidden sticking torque + 0.02 N m); PhysX breaks
    it when a pull up exceeds 30 N (1 N once loose: the runtime hook)."""
    stage = H["stage"]; sp = spec["stopper"]; fx, fy = spec["flask"]["center_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.Joint.Define(stage, SEAT_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["stopper"])])
    kp = k.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(kp, "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(0.0)
    for ax in ("rotX", "rotY"):                                       # low > high: the axis is locked
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    dr = UsdPhysics.DriveAPI.Apply(kp, "rotZ")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(TWIST_DAMP); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(sp["stick_Nm"]) + TWIST_FREE_NM)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(fx), float(fy), float(BT + MOUTH_Z))); k.CreateLocalRot0Attr(_q_z(float(sp["head_deg"])))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(BREAK_N); k.CreateBreakTorqueAttr(1.0e6)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"seat": SEAT_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Flask/" in p: return "flask"
    if "/WatchGlass" in p: return "watch_glass"
    if "/Bench/" in p: return "bench"
    return None


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _yaw(R):
    return math.degrees(math.atan2(float(R[1, 0]), float(R[0, 0])))


def stopper_geom(env):
    """The stopper: the line of its head's sockets (deg), how far it has turned from the start (deg), its collar's underside centre
    above the mouth (mm), its tilt (deg), its centre (world) and how far that is from the watch glass's centre (mm)."""
    sp = env.spec; st = env.part_state("stopper"); R = _rotm(st["quat_wxyz"]); p = np.asarray(st["pos"], float)
    c = p + R @ np.array([0.0, 0.0, (COLLAR_H + STEM_H + HEAD_H - PLUG_L) / 2])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    turned = (_yaw(R) - sp["stopper"]["head_deg"] + 180.0) % 360.0 - 180.0
    gx, gy = sp["glass"]["center_xy"]
    return {"head_deg": _yaw(R), "turned_deg": turned, "up_mm": 1000.0 * (p[2] - (BT + MOUTH_Z)), "tilt_deg": tilt,
            "center": c, "glass_r_mm": 1000.0 * math.hypot(c[0] - gx, c[1] - gy), "low_mm": 1000.0 * (float(c[2]) - (BT + GLASS_T))}


def extra_state(env):
    """30 Hz: twist_deg (how far the stopper has turned from where it started), loose (latched: it has turned 15 deg;
    the runtime hook lowered the twist friction to 0.02 N m), stopper_up_mm (its collar above the mouth's rim),
    stopper_tilt_deg, free (latched: it has left its seat: 1 mm up, or tilted 3 deg: the seat joint broke), cracked
    (latched: it left its seat while still stuck), glass_r_mm (its centre from the watch glass's centre), low_mm (its
    centre above the watch glass's floor); the events stopper_loose, stopper_free, neck_cracked."""
    st = getattr(env, "_sf", None)
    if st is None:
        st = env._sf = {"loose": False, "free": False, "cracked": False, "changes": [], "max_twist": 0.0}
    g = stopper_geom(env); tw = g["turned_deg"]
    st["max_twist"] = max(st["max_twist"], abs(tw))
    tnow = round(float(env.world.current_time), 4)
    if not st["loose"] and abs(tw) >= TWIST_DEG:
        UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(SEAT_J), "rotZ").GetMaxForceAttr().Set(TWIST_FREE_NM)
        UsdPhysics.Joint(env.stage.GetPrimAtPath(SEAT_J)).GetBreakForceAttr().Set(LOOSE_BREAK_N)
        st["loose"] = True
        st["changes"].append({"joint": SEAT_J, "change": f"rotZ drive maxForce -> {TWIST_FREE_NM} N m, breakForce -> {LOOSE_BREAK_N} N (turned loose)", "t": tnow, "twist_deg": round(tw, 2)})
        env.event("stopper_loose", twist_deg=round(tw, 1), label="the stopper turns loose")
    if not st["free"] and (g["up_mm"] > 1.0 or g["tilt_deg"] > 3.0):
        st["free"] = True
        if not st["loose"]:
            st["cracked"] = True
            env.event("neck_cracked", label="pulled while stuck: the flask's neck cracked")
        else:
            env.event("stopper_free", up_mm=round(g["up_mm"], 1), label="the stopper is out of its seat")
    return {"twist_deg": round(tw, 2), "twist_max_deg": round(st["max_twist"], 2), "loose": bool(st["loose"]),
            "stopper_up_mm": round(g["up_mm"], 2), "stopper_tilt_deg": round(g["tilt_deg"], 2), "free": bool(st["free"]),
            "cracked": bool(st["cracked"]), "glass_r_mm": round(g["glass_r_mm"], 2), "low_mm": round(g["low_mm"], 2)}


def audit_extra(env):
    st = getattr(env, "_sf", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the seat is a breakable D6 joint world -> stopper (rotX, rotY locked, transZ limited to [-10, 0] mm, "
                    "rotZ with a friction drive: the hidden sticking torque, lowered once to 0.02 N m by the runtime hook "
                    "when the stopper has turned 15 deg); PhysX breaks it at a pull of 30 N (stuck) or 1 N (loose: lowered by the "
                    "runtime hook). No pose writes to parts."}


def hud(env):
    try:
        st = getattr(env, "_sf", None) or {}
        g = stopper_geom(env)
        return f"Measured: stopper turned {g['turned_deg']:.0f} deg · {g['up_mm']:.0f} mm up" + (" · free" if st.get("free") else "")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; f = sp["flask"]; g = stopper_geom(env); s = env.part_state("stopper")
    st = getattr(env, "_sf", None) or {}
    objs = {"stopper": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(),
                        "head_deg": round(g["head_deg"], 2), "turned_deg": round(g["turned_deg"], 2), "free": bool(st.get("free", False)),
                        "head_r_m": HEAD_R, "head_h_m": HEAD_H, "sockets": {"centres_m": [-SOCK_X, SOCK_X], "width_m": SOCK_W, "depth_m": SOCK_D}, "collar_h_m": COLLAR_H, "stem_h_m": STEM_H, "plug_l_m": PLUG_L,
                        "mass_kg": STOP_MASS,
                        "note": "pos = the middle of its collar's underside (on the mouth's rim while seated); its round head "
                                "sits from collar_h + stem_h to that + head_h above it, two square sockets in its top along "
                                "head_deg (centres 6 mm either side of its axis); turned_deg = how far it has turned from "
                                "where it started; free = out of its seat"}}
    fx = {"flask": {"center_xy": f["center_xy"], "mouth_z": f["mouth_z"], "neck_r_m": NECK_RO, "rim_r_m": RIM_R, "bulb_r_m": BULB_R},
          "watch_glass": {"center_xy": sp["glass"]["center_xy"], "r_m": GLASS_R, "floor_z": sp["glass"]["floor_z"], "rim_h_m": GLASS_H},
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
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "flask_side": ((0.64, -0.30, BT + 0.20), (0.47, 0.04, BT + 0.19), 30.0),     # the stopper from the side
        "flask_top": ((0.55, -0.06, BT + 0.48), (0.47, 0.03, BT + 0.20), 26.0),
    }
