"""Hot muffin pan, rack keeper and six individual fluted cups. Author: Yunbei Zhang."""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "muffin-tray-from-the-oven"
TITLE = "Muffin tray from the oven"
GOAL = "Release the oven rack keeper, draw the hot pan onto the door and turn all six muffins out upright onto the cooling rack."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 70000
FOOTER = "Declared mechanisms: rack keeper, grease drag and fluted-cup adhesion"
INTRO_LINE = "Hot pan, reversible rack keeper and six muffins to turn out for cooling."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.20, -1.05, 1.30), (0.62, 0.0, 0.92), 30.0)
PIP_OFF = (-0.14, -0.16, 0.08)
PIP_FOCAL = 34.0
PARTS = {"tray": ROOT + "/Tray"}
CAKES = tuple(f"muffin{i}" for i in range(6))
PARTS.update({name: ROOT + "/" + name for name in CAKES})
PARTS["keeper"] = ROOT + "/Keeper"
SEALABLE = dict.fromkeys(PARTS, False)
STICK_J = ROOT + "/Mech/Grease"
DECLARED_JOINTS = [STICK_J, ROOT + "/Mech/RackStop", ROOT + "/Mech/Keeper",
                   *(ROOT + "/Mech/" + name for name in CAKES)]
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
OVEN = (0.34, 0.46, 0.25)                     # the oven's outside: depth (x), width (y), height (z, above its feet)
FEET, WALL = 0.015, 0.010
CAV_Y, CAV_Z0, CAV_Z1 = 0.19, 0.035, 0.215    # the cavity: half width; floor and ceiling above the counter
RACK_Z = 0.085                                # the rack's top above the counter
DOOR_DROP = 0.002                             # the open door's top this far below the rack's (no seam to snag on)
DOOR_L = 0.25                                 # the open door reaches this far out in front of the oven
TRAY = (0.200, 0.280, 0.032)                  # the tray: depth (x), width (y), height to its sheet's top
SHEET_T, SKIRT = 0.002, 0.025                 # the sheet's thickness; the skirts hang this far below it
CUP_R, CUP_RB = 0.033, 0.025                  # a cup: radius at the sheet, at its bottom
CUPS_X, CUPS_Y = (-0.020, 0.056), (-0.078, 0.0, 0.078)
MUFFIN_H = 0.026
SLOT = (-0.080, 0.018, 0.030)                 # the handle slot: centre x (tray frame), size along x, along y
TRAY_MASS, TRAY_MU = 1.04, 0.30
STICK = (4.0, 8.0)                           # the grease's hold, on top of the friction (N; hidden)
BEND_N = 25.0                                 # pulled harder than this, the rim bends


LIP_MOMENT = .120                            # N m about the backed end of the front handle lip
FOOT_CLEAR = .008                            # lift from seated height to clear the pleats
WARN_HOLD_S = 2.0                            # slow colour recovery of the strain patches
RIM_PLAY = .0016                             # loose liner can rock either way before the fold takes up
FOLD_RAMP = 1.5                              # degrees for the rim to seat or to lift fully


SCUFF_MM = 8.0
# Allow for small errors in relative pad and skin positions. Keep the
# warning at 55% of the nominal limit and the red mark in sync with verify.
SLIP_ALLOWANCE_MM = .1
PAD_LOAD_N = 4.0
TOUCH_N = .5


def make_spec(seed, variant=None):
    """The scene of a seed: the installation of the repair has its own random draw, independent of the bake."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    ox, oy = 0.70 + j(0.010), 0.02 + j(0.015)
    depth = float(rng.uniform(0.030, 0.060))  # the tray's front edge inside the opening
    stick = float(rng.uniform(*STICK))        # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    tx = ox + depth + TRAY[0] / 2
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + FEET + OVEN[2] + 0.06,
        "oven": {"front_x": round(ox, 5), "center_y": round(oy, 5), "size": list(OVEN), "top_z": round(BT + FEET + OVEN[2], 5),
                 "cavity": {"x": r5([ox, ox + OVEN[0] - WALL]), "y": r5([oy - CAV_Y, oy + CAV_Y]), "z": r5([BT + CAV_Z0, BT + CAV_Z1])},
                 "rack_top_z": round(BT + RACK_Z, 5), "door": {"x": r5([ox - DOOR_L, ox]), "y": r5([oy - 0.21, oy + 0.21]), "top_z": round(BT + RACK_Z - DOOR_DROP, 5)}},
        "tray": {"start_xy": r5([tx, oy]), "size": list(TRAY), "mass": TRAY_MASS, "mu": TRAY_MU, "depth_inside_m": round(depth, 5),
                 "slot": {"center_x_local": SLOT[0], "size": [SLOT[1], SLOT[2]]}, "stick_N": round(stick, 3), "bend_N": BEND_N},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["tray.stick_N (how hard the baked-on grease holds the tray on the rack while it slides)"],
    }
    spec["keeper"] = {"center": r5([ox - .018, oy + .201, BT + RACK_Z + .027]),
                      "hand": int(rng.choice([-1, 1])), "stroke": float(rng.uniform(.012, .018)),
                      "strain": float(rng.uniform(.008, .011))}
    # Keep the established peeling hands across revisions. The original
    # seed stream used one hand choice and two travel draws per well.
    spec["cups"] = []
    for _ in CAKES:
        spec["cups"].append({"peel": int(rng.choice([-1, 1]))})
        rng.random(2)
    spec["cooling"] = {"center_xy": [.355, -.105], "size_xy": [.183, .288], "top_z": BT + .040}
    spec["hidden"] += ["keeper hand, trip and strain travel", "each cup's adhesion hand, base release and tear angle"]
    repair = np.random.default_rng([int(seed), SEED_BASE])
    spec["tray"]["backing_side"] = int(repair.choice([-1, 1]))
    spec["hidden"].append("which end backs the handle lip; inspect or feel the rivet")
    # Unequal portions from the same bake. Firmness is independent of how
    # far the crown spread over the paper cup.
    bake = np.random.default_rng([SEED_BASE, int(seed), 3])
    widths = .0575 + .0022 * (bake.permutation(len(CAKES)) + bake.random(len(CAKES)))
    for cup, width in zip(spec["cups"], widths):
        cup["width_m"] = round(float(width), 5)
        cup["dent_N"] = round(float(bake.uniform(15.4, 28.6)), 2)
    spec["hidden"].append("each crown's dent load; its compression mark shows strain")
    paper = np.random.default_rng([SEED_BASE, int(seed), 4])
    play = 2. + (13./len(CAKES)) * (paper.permutation(len(CAKES)) + paper.random(len(CAKES)))
    for cup, slack in zip(spec["cups"], play):
        cup["play_deg"] = round(float(slack), 3)
        cup["release_deg"] = cup["play_deg"] + round(float(paper.uniform(7., 21.)), 3)
        cup["tear_deg"] = round(float(paper.uniform(4.5, 7.)), 3)
    spec["hidden"].append("angular play before the paper fold takes up, then its peel and tear travel")
    # The overlap at the bottom is folded separately from the side seam.
    # Both hands occur in each pan, independently of the adhesion direction.
    lap = np.random.default_rng([SEED_BASE, int(seed), 5])
    for cup, hand in zip(spec["cups"], lap.permutation([-1, 1] * 3)):
        cup["foot_hand"] = int(hand)  # relative to the base peel
        cup["split_deg"] = round(float(lap.uniform(3.5, 6.5)), 3)
    spec["hidden"].append("hand and twist strength of the damp overlap at each foot")
    return spec


def workspace(spec):
    return {"x": [-0.35, 1.00], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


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
def _frustum(n, r0, z0, r1, z1, x=0.0, y=0.0):
    return [[x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n), z] for k in range(n) for r, z in ((r0, z0), (r1, z1))]


def add_oven(A, spec):
    """The toaster oven (static): walls, floor and ceiling round the cavity (colliders), the rack (a plate collider under
    visual wires), the open door 2 mm below the rack (a collider), the control panel and elements (visual)."""
    o = spec["oven"]; ox, oy = o["front_x"], o["center_y"]; D, W, H = OVEN
    steel = A.mat("OvenSteel", (.70, .71, .72), .3, .85); black = A.mat("OvenBlack", (.06, .06, .07), .5)
    inner = A.mat("OvenInner", (.30, .29, .28), .6, .3); glass = A.mat("OvenGlass", (.10, .12, .13), .05)   # opaque: a see-through one is drawn over the tray on it
    pm = A.pmat("oven_steel", .5, .45)
    P = ROOT + "/Oven"; z0 = BT + FEET; z1 = z0 + H; cx = ox + D / 2
    parts = [("Floor", (cx, oy, (z0 + BT + CAV_Z0) / 2), (D, W, BT + CAV_Z0 - z0), steel),
             ("Ceiling", (cx, oy, (BT + CAV_Z1 + z1) / 2), (D, W, z1 - BT - CAV_Z1), steel),
             ("Back", (ox + D - WALL / 2, oy, (z0 + z1) / 2), (WALL, W, H), steel),
             ("SideL", (cx, oy + (CAV_Y + W / 2) / 2, (z0 + z1) / 2), (D, W / 2 - CAV_Y, H), steel),
             ("SideR", (cx, oy - (CAV_Y + W / 2) / 2, (z0 + z1) / 2), (D, W / 2 - CAV_Y, H), steel)]
    for n_, c, sz, m in parts:
        A.box(P + f"/{n_}", c, sz, m, .002); A.collider_box(P + f"/{n_}Col", c, sz, pm, .0005)
    lx, lz, lt = cx, BT + (CAV_Z0 + CAV_Z1) / 2, 0.001   # the lining: 1 mm sheets on the cavity's walls (visual; the cavity is open)
    for n_, c, sz in (("Back", (ox + D - WALL - lt / 2, oy, lz), (lt, 2 * CAV_Y, CAV_Z1 - CAV_Z0)),
                      ("Floor", (lx, oy, BT + CAV_Z0 + lt / 2), (D - WALL - 0.010, 2 * CAV_Y, lt)), ("Ceiling", (lx, oy, BT + CAV_Z1 - lt / 2), (D - WALL - 0.010, 2 * CAV_Y, lt)),
                      ("L", (lx, oy + CAV_Y - lt / 2, lz), (D - WALL - 0.010, lt, CAV_Z1 - CAV_Z0)), ("R", (lx, oy - CAV_Y + lt / 2, lz), (D - WALL - 0.010, lt, CAV_Z1 - CAV_Z0))):
        A.box(P + f"/Lining{n_}", c, sz, inner, .0002)
    A.box(P + "/Panel", (ox - 0.001, oy - (CAV_Y + W / 2) / 2, (z0 + z1) / 2), (0.002, W / 2 - CAV_Y - 0.004, H - 0.02), black, .001)
    for k, zz in enumerate((z1 - 0.06, z1 - 0.13)):
        A.box(P + f"/Knob{k}", (ox - 0.010, oy - (CAV_Y + W / 2) / 2, zz), (0.018, 0.022, 0.022), black, .008)
    glow = A.mat("OvenElement", (.6, .2, .05), .5, 0, emissive=(3.0, 0.8, 0.15))
    for k in range(3):
        A.box(P + f"/Element{k}", (ox + 0.05 + 0.11 * k, oy, BT + CAV_Z1 - 0.008), (0.006, 2 * CAV_Y - 0.03, 0.006), glow, .002)
    for f_ in ((ox + 0.02, oy - W / 2 + 0.03), (ox + 0.02, oy + W / 2 - 0.03), (ox + D - 0.02, oy - W / 2 + 0.03), (ox + D - 0.02, oy + W / 2 - 0.03)):
        A.box(P + "/Foot_%d_%d" % (int(1000 * f_[0]), int(1000 * f_[1] + 1000)), (f_[0], f_[1], BT + FEET / 2), (0.03, 0.03, FEET), black, .003)
    # the rack: a plate collider under its wires
    rz = BT + RACK_Z; rx0, rx1 = ox, ox + D - WALL - 0.005
    A.collider_box(P + "/RackCol", ((rx0 + rx1) / 2, oy, rz - 0.002), (rx1 - rx0, 2 * CAV_Y - 0.01, 0.004), A.pmat("oven_rack", TRAY_MU, TRAY_MU), .0005)
    wire = A.mat("RackWire", (.80, .80, .78), .3, .9)
    for k in range(11):
        A.box(P + f"/RackW{k}", ((rx0 + rx1) / 2, oy - 0.15 + 0.03 * k, rz - 0.0015), (rx1 - rx0, 0.003, 0.003), wire, .001)
    for k in range(3):
        A.box(P + f"/RackX{k}", (rx0 + 0.02 + 0.13 * k, oy, rz - 0.0045), (0.004, 2 * CAV_Y - 0.01, 0.004), wire, .001)
    for s_ in (-1, 1):
        A.box(P + f"/RackRail{'LR'[s_ > 0]}", ((rx0 + rx1) / 2, oy + s_ * (CAV_Y - 0.006), rz - 0.004), (rx1 - rx0, 0.012, 0.008), wire, .001)
    # the open door, level with the rack
    d = o["door"]; dz = d["top_z"]
    A.box(P + "/Door", ((d["x"][0] + d["x"][1]) / 2, oy, dz - 0.006), (DOOR_L, 0.42, 0.012), steel, .003)
    A.box(P + "/DoorGlass", ((d["x"][0] + d["x"][1]) / 2 + 0.01, oy, dz + 0.0002), (DOOR_L - 0.07, 0.34, 0.0004), glass, .0002)
    A.collider_box(P + "/DoorCol", ((d["x"][0] + d["x"][1]) / 2, oy, dz - 0.006), (DOOR_L, 0.42, 0.012), A.pmat("oven_door", TRAY_MU, TRAY_MU), .0005)
    A.box(P + "/DoorHandle", (d["x"][0] + 0.015, oy, dz - 0.030), (0.016, 0.30, 0.016), black, .004)
    for s_ in (-1, 1):
        A.box(P + f"/DoorArm{'LR'[s_ > 0]}", (ox - 0.04, oy + s_ * 0.20, (BT + FEET + dz) / 2), (0.08, 0.008, dz - BT - FEET), steel, .002)
    return {"oven": P}


def add_task(A, spec):
    """The oven (static) and the tray: a rigid body (origin = the middle of its underside, the cups' bottoms) with its
    sheet (the front margin round the handle slot, the rest), skirts, six cups and six muffins as colliders."""
    info = {"oven": add_oven(A, spec)}
    t = spec["tray"]; tx, ty = t["start_xy"]; X, Y, Hh = TRAY
    tin = A.mat("TrayTin", (.46, .45, .44), .35, .8); dark = A.mat("TrayCupDark", (.22, .21, .20), .5, .6)
    muf = A.mat("MuffinTop", (.62, .38, .16), .8); pm = A.pmat("tray_tin", TRAY_MU, TRAY_MU)
    T = PARTS["tray"]
    S._rigid(A, T, (tx, ty, BT + RACK_Z), 0.0, TRAY_MASS)
    zt = Hh - SHEET_T / 2; sx0, sx1 = SLOT[0] - SLOT[1] / 2, SLOT[0] + SLOT[1] / 2; fm = CUPS_X[0] - CUP_R - 0.003
    sheet = [("SheetFront", ((-X / 2 + sx0) / 2, 0.0), (sx0 + X / 2, Y)), ("SheetMid", ((sx1 + fm) / 2, 0.0), (fm - sx1, Y)),
             ("SheetL", (SLOT[0], (SLOT[2] / 2 + Y / 2) / 2), (SLOT[1], Y / 2 - SLOT[2] / 2)),
             ("SheetR", (SLOT[0], -(SLOT[2] / 2 + Y / 2) / 2), (SLOT[1], Y / 2 - SLOT[2] / 2)),
             ("BackEdge", ((CUPS_X[1] + CUP_R + X / 2) / 2, 0), (X / 2 - CUPS_X[1] - CUP_R, Y))]
    # Sheet webs between open wells. The rolled rims and tapered walls bound the holes.
    for i, cy in enumerate((-.125, -.039, .039, .125)):
        width = .030 if abs(cy) > .1 else .010
        sheet.append((f"Web{i}", ((fm + CUPS_X[1] + CUP_R) / 2, cy),
                      (CUPS_X[1] + CUP_R - fm, width)))
    for n_, (cx, cy), (sx, sy) in sheet:
        A.box(T + f"/{n_}", (cx, cy, zt), (sx, sy, SHEET_T), tin, .0005); A.collider_box(T + f"/{n_}Col", (cx, cy, zt), (sx, sy, SHEET_T), pm, .0004)
    for n_, c, sz in (("SkirtF", (-X / 2 + 0.0005, 0.0, Hh - SKIRT / 2), (0.001, Y, SKIRT)), ("SkirtB", (X / 2 - 0.0005, 0.0, Hh - SKIRT / 2), (0.001, Y, SKIRT)),
                      ("SkirtL", (0.0, Y / 2 - 0.0005, Hh - SKIRT / 2), (X, 0.001, SKIRT)), ("SkirtR", (0.0, -Y / 2 + 0.0005, Hh - SKIRT / 2), (X, 0.001, SKIRT))):
        A.box(T + f"/{n_}", c, sz, tin, .0003); A.collider_box(T + f"/{n_}Col", c, sz, pm, .0004)
    k = 0
    for cx in CUPS_X:
        for cy in CUPS_Y:
            S.cone_ring_colliders(A, T + f"/Cup{k}", (cx, cy), .025, .033, .036,
                                  .002, Hh, pm, n=12, visual_mat=dark)
            base = A.prism(T + f"/Base{k}", (cx, cy, .001), .035, .002, dark, 20)
            A.make_collider(base, pm, .0004)
            cake = PARTS[CAKES[k]]
            S.rigid(A, cake, (tx + cx, ty + cy, BT + RACK_Z + .002), 0, .060)
            # Lower crumb fits the fluted well; the upright band of crust is accessible above it.
            radius_at_band = spec["cups"][k]["width_m"] / 2
            points = []
            for radius, height in ((.022, 0), (min(.029, radius_at_band-.001), .030),
                                   (radius_at_band, .034), (radius_at_band, .047),
                                   (.78*radius_at_band, .054), (.011, .058)):
                for j in range(24):
                    angle = 2 * math.pi * j / 24
                    points.append((radius * math.cos(angle), radius * math.sin(angle), height))
            crust = A.hull(cake + "/Crust", points, muf)
            A.make_collider(crust, A.pmat("crust", .90, .8), .0004)
            # The pleated side comes up with the muffin. Its ochre hem makes
            # the transition from rim play to a lifting foot visible.
            folds = []
            faces = []
            for j in range(48):
                angle = j*math.tau/48
                for radius, height in ((.0224, .0004), (min(.0326, radius_at_band+.0006), .034)):
                    r = radius + (j%2)*.0009
                    folds.append((r*math.cos(angle), r*math.sin(angle), height))
                n = (j+1)%48
                faces.append((2*j, 2*n, 2*n+1, 2*j+1))
            A.mesh(cake + "/Liner", folds, faces, A.mat("BakingPaper", (.84,.65,.39), .85), double=True)
            A.box(cake + "/Score", (.010, 0, .057), (.018, .003, .003),
                  A.mat("Crumb", (.97, .78, .36), .85), .0005)
            make_witness(A, cake, (.001, 0, .059), crumb=True)
            make_witness(A, cake, (-.017, 0, .057), prefix="/Bruise", size=(.011, .018, .003))
            make_witness(A, cake, (0, .018, .0555), prefix="/Scuff", size=(.004, .012, .003))
            k += 1
    A.box(T + "/SlotEdge", (sx0 - 0.0015, 0.0, Hh + 0.0002), (0.003, SLOT[2] + 0.006, 0.0004), dark, .0001)
    # The visible head of the surviving backing rivet projects above the sheet.
    # Its partner is a flush empty hole. Both are outside the clear handle slot.
    side = t["backing_side"]
    for end in (-1, 1):
        head = end == side
        pos = (sx0-.004, end*(SLOT[2]/2+.005), Hh+(.002 if head else .00015))
        cap = A.prism(T + ("/RivetHead" if head else "/EmptyEye"), pos,
                      .004, .004 if head else .0003, tin if head else dark, 16)
        if head:
            A.make_collider(cap, pm, .0003)
    make_witness(A, T, (sx0-.005, 0, Hh+.001))
    # A separate, wide strain strip on the front rim can be seen beside the handle.
    make_witness(A, T, (-X/2+.003, -.087, Hh+.001), rim=True)
    kx, ky, kz = spec["keeper"]["center"]
    K = PARTS["keeper"]
    S.rigid(A, K, (kx, ky, kz), 0, .070)
    # A captive U-shaped slide on the rack runner. A nose left in the keeper
    # prevents forward travel of the pan until the slide trips.
    for label, center, size in (("Bridge", (0, 0, 0), (.014, .036, .005)),
                                ("EarL", (0, .015, .009), (.014, .006, .018)),
                                ("EarR", (0, -.015, .009), (.014, .006, .018))):
        A.box(K + "/" + label, center, size, tin, .001)
        A.collider_box(K + "/" + label + "Col", center, size, pm, .0004)
    A.box(ROOT + "/Oven/Runner", (kx, ky, kz - .005), (.019, .090, .006), dark, .001)
    make_witness(A, K, (-.005, 0, .0035))
    rack = spec["cooling"]; rx, ry = rack["center_xy"]; w, h = rack["size_xy"]; z = rack["top_z"]
    wire = A.mat("CoolingWire", (.48, .52, .55), .30, .85)
    for i in range(21):
        pos = (rx, ry - h/2 + .002 + (h-.004)*i/20, z - .002)
        A.box(ROOT + f"/Cool/Wire{i}", pos, (w, .004, .004), wire, .001)
        A.collider_box(ROOT + f"/Cool/WireCol{i}", pos, (w, .004, .004), pm, .0004)
    for side in (-1, 1):
        xx = rx + side * (w/2 - .003)
        A.box(ROOT + f"/Cool/Rail{int(side>0)}", (xx, ry, z-.005), (.006,h,.006), wire,.001)
        for end in (-1, 1):
            A.box(ROOT + f"/Cool/Leg{int(side>0)}{int(end>0)}", (xx, ry+end*(h/2-.008), (z+BT)/2-.003),
                  (.006,.008,z-BT-.006), wire,.001)
    return info


def make_witness(A, root, pos, crumb=False, rim=False, prefix="/", size=None):
    prefix = "/Rim" if rim else prefix
    size = size or ((.007, .060, .003) if rim else (.020 if crumb else .008, .009, .002))
    for suffix, color in (("Warn", (.96, .64, .06)), ("Broken", (.57, .09, .025))):
        mat = A.mat("Witness" + suffix, color, .65, emissive=(.8, .36, .01) if suffix == "Warn" else (0., 0., 0.))
        shape = A.box(root + prefix + suffix, pos, size, mat, .0003)
        UsdGeom.Imageable(shape).MakeInvisible()


def guide(stage, path, child, anchor, locks, parent=None):
    j = UsdPhysics.Joint.Define(stage, path)
    if parent:
        j.GetBody0Rel().SetTargets([Sdf.Path(parent)])
    j.GetBody1Rel().SetTargets([Sdf.Path(child)])
    j.CreateLocalPos0Attr(Gf.Vec3f(*anchor))
    j.CreateLocalPos1Attr(Gf.Vec3f(0))
    j.CreateCollisionEnabledAttr(False)
    for axis in locks:
        limit = UsdPhysics.LimitAPI.Apply(j.GetPrim(), axis)
        limit.CreateLowAttr(1.0); limit.CreateHighAttr(-1.0)
    return j


def post_build(H, spec):
    """Declared mechanism: the baked-on grease = a D6 joint world -> tray: transY and the rotations locked, transZ free, a
    capped linear drive along x (velocity target 0, damping 1e4, force cap = the hidden stick), breakable at 1e4 N until
    the runtime hook lowers it."""
    stage = H["stage"]; t = spec["tray"]; x, y = t["start_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    f = UsdPhysics.Joint.Define(stage, STICK_J)
    f.GetBody1Rel().SetTargets([Sdf.Path(PARTS["tray"])])
    fp = f.GetPrim()
    for ax in ("transY", "rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(fp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    d = UsdPhysics.DriveAPI.Apply(fp, "transX")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(1.0e4); d.CreateTargetVelocityAttr(0.0)
    d.CreateMaxForceAttr(float(t["stick_N"]))
    PhysxSchema.PhysxJointAPI.Apply(fp)
    f.CreateLocalPos0Attr(Gf.Vec3f(float(x), float(y), float(BT + RACK_Z))); f.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    f.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); f.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    f.CreateBreakForceAttr(1.0e4); f.CreateBreakTorqueAttr(1.0e4)
    f.CreateCollisionEnabledAttr(False); f.CreateJointEnabledAttr(True)
    guide(stage, ROOT + "/Mech/RackStop", PARTS["tray"], [x, y, BT + RACK_Z], ("transX",))
    j = guide(stage, ROOT + "/Mech/Keeper", PARTS["keeper"], spec["keeper"]["center"],
              ("transX", "transZ", "rotX", "rotY", "rotZ"))
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "transY")
    d.CreateStiffnessAttr(100.); d.CreateDampingAttr(3.); d.CreateTargetPositionAttr(0.)
    for i, name in enumerate(CAKES):
        offset = (CUPS_X[i//3], CUPS_Y[i%3], .002)
        j = guide(stage, ROOT + "/Mech/" + name, PARTS[name], offset,
                  ("transX", "transY", "rotX", "rotY"), PARTS["tray"])
        lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), "transZ")
        lim.CreateLowAttr(0.); lim.CreateHighAttr(RIM_PLAY)
        d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "rotZ")
        d.CreateStiffnessAttr(.00035); d.CreateDampingAttr(.0002); d.CreateTargetPositionAttr(0.)
    return {"grease": STICK_J, "keeper_and_cup_guides": ROOT + "/Mech/"}



def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))




# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Cool/" in p: return "cooling rack"
    if "/Oven/Door" in p: return "oven door"
    if "/Oven/Rack" in p: return "oven rack"
    if "/Oven" in p: return "oven"
    if "/Bench/" in p: return "counter"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def tray_geom(spec, st):
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    o = spec["oven"]
    half_span = .5 * (abs(R[0, 0]) * TRAY[0] + abs(R[0, 1]) * TRAY[1])
    return {"p": p, "tilt": tilt, "moved": float(spec["tray"]["start_xy"][0] - p[0]),
            "back_out": float(o["front_x"] - (p[0] + half_span)), "front_on": float((p[0] - half_span) - o["door"]["x"][0]),
            "up": float(p[2] - o["door"]["top_z"]),
            "slot": (p + R @ np.array([SLOT[0], 0.0, TRAY[2]])).tolist()}


def on_contact_wants(n0, n1):
    return ((n0 == "tray" or n0 in CAKES) and n1.startswith(("tool:", "robot:"))
            or (n1 == "tray" or n1 in CAKES) and n0.startswith(("tool:", "robot:")))


def on_contact(env, n0, n1, points, friction=()):
    # The platform groups both moving finger bodies under a tool name. Keep
    # their vector sums separate using their sides of the hand's median plane.
    part, other = (n0, n1) if n0 in PARTS else (n1, n0)
    fingers = other.startswith("tool:") and env.jaw_opening() is not None
    if fingers:
        pos, q = env.hand_pose()
        axis = _R(q)[:, 1]
    sums = getattr(env, "_pan_impulses", None)
    if sums is None:
        sums = env._pan_impulses = {}
    # The platform supplies unsigned body ordering to this hook. On the
    # inner face of the front lip the normal push is always out of the slot.
    if part == "tray":
        origin, quat = env.parts["tray"].get_world_pose()
        axes = _R(quat)
        backed_y = env.spec["tray"]["backing_side"] * SLOT[2] / 2
        face = SLOT[0] - SLOT[1]/2
        for point, impulse in points:
            x, y, z = (np.asarray(point) - origin) @ axes
            if (abs(x-face) < .0015 and abs(y) <= SLOT[2]/2+.0005
                    and TRAY[2]-SHEET_T-.001 <= z <= TRAY[2]+.001):
                moment = abs(np.dot(impulse, axes[:, 0])) * abs(y-backed_y)
                env._lip_impulse = getattr(env, "_lip_impulse", 0.) + moment
    patches = getattr(env, "_crust_patches", None)
    if patches is None:
        patches = env._crust_patches = {}
    for point, impulse in points:
        side = 0
        if fingers:
            side = 1 if (np.asarray(point)-pos) @ axis > 0 else -1
            key = (part, other, side)
            if key not in sums:
                sums[key] = np.zeros(3)
            sums[key] += impulse
        if part in CAKES and other.startswith("tool:"):
            # Sample the strongest actual contact point on each pad for the
            # relative surface motion. Force grading uses the net pair loads.
            weight = sum(v*v for v in impulse)
            key = (part, other, side)
            if weight > patches.get(key, (0.,))[0]:
                patches[key] = (weight, point)


def contact_loads(env):
    direct = {}
    bare = 0.
    # For a single body use the platform's signed pair resultant. For two
    # jaws use the two resultants separately so an opposed squeeze counts.
    fingers = getattr(env, "_pan_impulses", {})
    separate = {(name, other) for name, other, side in fingers}
    pairs = {}
    for key, value in env.contact_tick.items():
        n0, n1 = key.split("|")
        if on_contact_wants(n0, n1):
            pair = (n0, n1) if n0 in PARTS else (n1, n0)
            if pair not in separate:
                pairs[pair] = env._contact_row(value)["N"]
    for (part, other, side), impulse in fingers.items():
        pair = (part, other)
        pairs[pair] = pairs.get(pair, 0.) + float(np.linalg.norm(impulse) * 30)
    for (part, other), load in pairs.items():
        direct[part] = direct.get(part, 0.) + load
        if part == "tray" and (other.startswith("robot:") or other == "tool:T00"):
            bare += load
    env._pan_impulses = {}
    return {name: round(v, 4) for name, v in direct.items()}, round(bare, 4)


def over_limit(env, st, part, metric, reading, limit, *, inclusive=False):
    """Log each new overload independently of the permanent colour of the mark."""
    active = st.setdefault("over_limit", set())
    key = (part, metric)
    over = reading >= limit if inclusive else reading > limit
    if not over:
        active.discard(key)
    elif key not in active:
        active.add(key)
        env.event("limit_crossing", part=part, metric=metric, reading=reading, limit=limit, tool=env.tool)
    return over


def log_unsafe_touches(env, st, bare):
    over_limit(env, st, "tray", "bare_contact_N", filtered(st, "bare", bare), TOUCH_N, inclusive=True)
    # Feed zeros between contacts so that a new drop starts a fresh interval.
    pairs = st.setdefault("drop_pairs", set())
    for pair in env.contact_tick:
        a, b = pair.split("|")
        if ((a in ("counter", "floor") and b in ("tray", *CAKES)) or
                (b in ("counter", "floor") and a in ("tray", *CAKES))):
            pairs.add(pair)
    for pair in sorted(pairs):
        load = env._contact_row(env.contact_tick[pair])["N"] if pair in env.contact_tick else 0.
        over_limit(env, st, pair, "drop_N", filtered(st, pair, load), TOUCH_N, inclusive=True)


def extra_state(env):
    """30 Hz: tray_moved_mm (how far the tray has come out), back_out_mm (its back edge in front of the oven's front:
    > 0 = entirely out), front_on_mm (its front edge inside the door's end: >= 0 = on the door), tray_up_mm (its underside
    above the door/rack top), tray_tilt_deg; the events tray_moving (5 mm), tray_out (entirely out: the runtime hook then
    lowers the grease joint's break force and torque)."""
    st = getattr(env, "_mt", None)
    if st is None:
        st = env._mt = {"moving": False, "out": False, "changes": []}
    g = tray_geom(env.spec, env.part_state("tray")); tnow = round(float(env.world.current_time), 4)
    if not st["moving"] and g["moved"] > 0.005:
        st["moving"] = True
        env.event("tray_moving", label="the tray slides")
    if not st["out"] and g["back_out"] > 0.0:
        st["out"] = True
        jt = UsdPhysics.Joint(env.stage.GetPrimAtPath(STICK_J))
        jt.GetBreakForceAttr().Set(0.01); jt.GetBreakTorqueAttr().Set(0.0001)
        st["changes"].append({"joint": STICK_J, "change": "breakForce -> 0.01 N, breakTorque -> 1e-4 N m (the tray is out of the oven)", "t": tnow})
        env.event("tray_out", label="the tray is out of the oven")
    loads, bare = contact_loads(env)
    log_unsafe_touches(env, st, bare)
    lip = getattr(env, "_lip_impulse", 0.) * 30
    env._lip_impulse = 0.
    service = update_service(env, st, loads)
    rim = filtered(st, "rim", loads.get("tray", 0.))
    if over_limit(env, st, "tray", "rim_N", rim, BEND_N):
        st["damaged"].add("rim")
    rim_state = "damage" if "rim" in st["damaged"] else "warning" if rim >= .55 * BEND_N else "neutral"
    witness(env, st, "rim", rim_state, load_N=rim, tool=env.tool)
    service["rim_load_N"] = rim
    lip = round(lip, 6)
    lip_median = filtered(st, "lip", lip)
    if over_limit(env, st, "tray", "lip_Nm", lip_median, LIP_MOMENT):
        st["damaged"].add("tray")
    witness(env, st, "tray", "damage" if "tray" in st["damaged"] else
            "warning" if lip_median >= .55*LIP_MOMENT else "neutral")
    service.update(lip_moment_Nm=round(lip, 6))
    pressure = {name: filtered(st, name+"_pressure", loads.get(name, 0.)) for name in CAKES}
    slip = pad_slip(env, st, pressure)
    service["pad_slip_mm"] = slip
    for i, name in enumerate(CAKES):
        limit = env.spec["cups"][i]["dent_N"]
        scuff = filtered(st, name+"_slip", slip.get(name, 0.))
        for mark, metric, level, threshold, allowance in (
                ("Bruise", "crown_N", pressure[name], limit, 0.),
                ("Scuff", "pad_slip_mm", scuff, SCUFF_MM, SLIP_ALLOWANCE_MM)):
            key = name + "/" + mark
            if over_limit(env, st, name, metric, level, threshold + allowance):
                st["damaged"].add(key)
            state = "damage" if key in st["damaged"] else "warning" if level >= .55*threshold else "neutral"
            witness(env, st, key, state, reading=level)
    service.update(damaged=sorted(st["damaged"]), direct_load_N=loads, bare_tray_N=bare)
    return {**service, "tray_moved_mm": round(1000 * g["moved"], 2), "back_out_mm": round(1000 * g["back_out"], 2), "front_on_mm": round(1000 * g["front_on"], 2),
            "tray_up_mm": round(1000 * g["up"], 2), "tray_tilt_deg": round(g["tilt"], 2)}


def witness(env, st, name, state, **readings):
    marks = st.setdefault("marks", {})
    # A brief peak can relax while the wrist settles. Keep the unloaded
    # indication long enough to see it after the command returns.
    if state == "warning":
        st.setdefault("fade", {})[name] = float(env.world.current_time) + WARN_HOLD_S
    elif state == "neutral" and marks.get(name) == "warning":
        if float(env.world.current_time) < st["fade"][name]:
            return
    if marks.get(name, "neutral") == state:
        return
    marks[name] = state
    body, _, mark = name.partition("/")
    prefix = PARTS["tray"] + "/Rim" if body == "rim" else PARTS[body] + "/" + mark
    for tag, key in (("Warn", "warning"), ("Broken", "damage")):
        prim = UsdGeom.Imageable(env.stage.GetPrimAtPath(prefix + tag))
        if state == key:
            prim.MakeVisible()
        else:
            prim.MakeInvisible()
    env.event("witness", part=name, state=state, **readings)


def filtered(st, key, value):
    history = st.setdefault("history", {}).setdefault(key, [0., 0.])
    middle = sorted((*history, value))[1]
    history[:] = [history[-1], value]
    return middle


def pad_slip(env, st, loads):
    """Upward travel of a contacting pad relative to the skin in a loaded stroke."""
    patches = getattr(env, "_crust_patches", {})
    previous = st.get("pad_poses", {})
    current, slips = {}, {}
    env._crust_patches = {}
    st["pad_poses"] = current
    if not patches:
        return slips
    hp, hq = env.hand_pose()
    H = _R(hq)
    fingers = env.robot.get_joint_positions()[7:9]
    for key, (_, point) in patches.items():
        name, _, side = key
        if name in st["released"] or loads.get(name, 0.) < PAD_LOAD_N:
            continue
        p, q = env.parts[name].get_world_pose()
        C = _R(q)
        # Pad origin in the cake frame and pad axes expressed in that frame.
        # Include carriage travel so opening a tilted grip is measured correctly.
        origin = hp if not side else hp + H[:, 1] * side * fingers[0 if side > 0 else 1]
        pad_z = float((origin-p) @ C[:, 2])
        axes_z = C[:, 2] @ H
        stroke = 0.
        if key in previous:
            old_z, old_axes, old_stroke = previous[key]
            local = (np.asarray(point)-origin) @ H
            dz = pad_z-old_z + (axes_z-old_axes) @ local
            # A partial return takes off only the distance retraced.
            # Without loaded contact the key drops out of the next history.
            stroke = max(0., old_stroke + 1000.*dz)
        current[key] = pad_z, axes_z, stroke
        slips[name] = max(slips.get(name, 0.), round(stroke, 3))
    return slips


def update_service(env, st, loads):
    ks = env.spec["keeper"]
    y = env.part_state("keeper")["pos"][1] - ks["center"][1]
    travel = y * ks["hand"]
    damaged = st.setdefault("damaged", set())
    released = st.setdefault("released", set())
    if not st.get("keeper_open"):
        binding = filtered(st, "keeper_travel", -travel)
        if over_limit(env, st, "keeper", "binding_mm", 1000*binding, 1000*ks["strain"]):
            damaged.add("keeper")
        witness(env, st, "keeper", "damage" if "keeper" in damaged else
                "warning" if -travel >= .55 * ks["strain"] else "neutral")
        drive = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(ROOT + "/Mech/Keeper"), "transY")
        stiff = 900. if travel < -.0002 else 65.
        if st.get("stiff") != stiff:
            drive.GetStiffnessAttr().Set(stiff)
            st["stiff"] = stiff
        if travel >= ks["stroke"]:
            st["keeper_open"] = True
            drive.GetTargetPositionAttr().Set(float(y))
            stop = UsdPhysics.Joint(env.stage.GetPrimAtPath(ROOT + "/Mech/RackStop"))
            stop.GetJointEnabledAttr().Set(False)
            env.event("keeper_open", label="The rack keeper parks clear")
    elif "keeper" not in damaged and st.get("marks", {}).get("keeper") == "warning":
        witness(env, st, "keeper", "neutral")
    winding = {}
    peeled = st.setdefault("peeled", set())
    backfold = {}
    if st.get("out"):
        pan = env.part_state("tray")
        R = _R(pan["quat_wxyz"])
        for i, name in enumerate(CAKES):
            if name in released:
                if name not in damaged and st.get("marks", {}).get(name) == "warning":
                    witness(env, st, name, "neutral")
                continue
            cake = env.part_state(name)
            M = R.T @ _R(cake["quat_wxyz"])
            cup = env.spec["cups"][i]
            heading = cup["peel"] * math.degrees(math.atan2(M[1,0], M[0,0]))
            angles = st.setdefault("angles", {})
            previous = angles.get(name, 0.)
            angle = previous + math.remainder(heading - previous, 360.)
            angles[name] = angle
            j = UsdPhysics.Joint(env.stage.GetPrimAtPath(ROOT + "/Mech/" + name))
            if name not in peeled:
                # The loose paper rocks in either hand. Beyond take-up one
                # flank ramps up the flute and the opposite fold packs down.
                excess = max(0., abs(angle) - cup["play_deg"])
                fraction = min(1., excess / FOLD_RAMP)
                travel = RIM_PLAY + fraction * ((.004 if angle > 0. else .00015) - RIM_PLAY)
                rims = st.setdefault("rims", {})
                if travel != rims.get(name, RIM_PLAY):
                    UsdPhysics.LimitAPI(j.GetPrim(), "transZ").GetHighAttr().Set(travel)
                    rims[name] = travel
                backfold[name] = round(excess if angle < 0. and loads.get(name, 0.) > 0. else 0., 4)
                reverse = filtered(st, name+"_reverse", backfold[name])
                if over_limit(env, st, name, "reverse_fold_deg", reverse, cup["tear_deg"]):
                    damaged.add(name)
                if angle >= cup["release_deg"]:
                    peeled.add(name)
                    # The damp overlap springs back towards its relaxed heading.
                    drive = UsdPhysics.DriveAPI(j.GetPrim(), "rotZ")
                    drive.GetTargetPositionAttr().Set(cup["peel"] * cup["release_deg"])
                    drive.GetStiffnessAttr().Set(.002)
                    env.event("base_peeled", part=name)
            warning = name not in peeled and reverse >= .55 * cup["tear_deg"]
            if name in peeled:
                # The bottom pleat rides up a flute one way and packs down
                # the other. The rim can lift on either side of the catch.
                turn = cup["foot_hand"] * (angle - cup["release_deg"])
                travel = .006 + .0005 * min(2., max(-2., turn)) + .0002 * max(0., turn-2.)
                if travel != st["rims"].get(name):
                    UsdPhysics.LimitAPI(j.GetPrim(), "transZ").GetHighAttr().Set(travel)
                    st["rims"][name] = travel
                rise = float((np.array(cake["pos"])-pan["pos"]) @ R[:,2]) - .002
                winding[name] = round(max(0., -turn), 4) if loads.get(name, 0.) > 0. else 0.
                wind = filtered(st, name+"_wind", winding[name])
                if over_limit(env, st, name, "seated_wind_deg", wind, cup["split_deg"]):
                    damaged.add(name)
                warning = wind >= .55 * cup["split_deg"]
                if rise >= FOOT_CLEAR and travel >= FOOT_CLEAR:
                    j.GetJointEnabledAttr().Set(False)
                    released.add(name)
                    env.event("muffin_free", part=name)
            witness(env, st, name, "damage" if name in damaged else "warning" if warning else "neutral")
    return {"keeper_open": bool(st.get("keeper_open")), "damaged": sorted(damaged),
            "free_muffins": sorted(released), "reverse_fold_deg": backfold, "seated_wind_deg": {k: round(v, 4) for k,v in winding.items()}}


def audit_extra(env):
    st = getattr(env, "_mt", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "damaged": sorted(st.get("damaged", ())), "free_muffins": sorted(st.get("released", ())),
            "note": "Keeper and cup changes operate declared guides. Released muffins move by contact and gravity."}



def hud(env):
    try:
        g = tray_geom(env.spec, env.part_state("tray"))
        return f"Measured: tray {1000 * g['moved']:.0f} mm out · its back edge {1000 * g['back_out']:+.0f} mm from the oven's front"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return np.asarray(tray_geom(env.spec, env.part_state("tray"))["slot"], float)


def privileged_observation(env):
    sp = env.spec; o = sp["oven"]
    ts = env.part_state("tray"); g = tray_geom(sp, ts)
    objs = {"tray": {"pos": np.round(ts["pos"], 5).tolist(), "quat_wxyz": np.round(ts["quat_wxyz"], 5).tolist(), "size_m": list(TRAY),
                     "mass_kg": TRAY_MASS, "friction": TRAY_MU, "slot_top_xyz": np.round(g["slot"], 5).tolist(), "slot_size_m": [SLOT[1], SLOT[2]],
                     "sheet_top_z": round(float(ts["pos"][2]) + TRAY[2], 5), "back_edge_out_m": round(g["back_out"], 5),
                     "note": "pos = the middle of its underside (the cups' bottoms); hot: the robot's own fingers and arm must not "
                             "touch it; slot_top_xyz = the middle of the handle slot at the sheet's top; how hard it is stuck is "
                             "not reported"}}
    fx = {"oven": {"front_x": o["front_x"], "center_y": o["center_y"], "size_m": list(OVEN), "top_z": o["top_z"], "cavity": o["cavity"],
                   "rack_top_z": o["rack_top_z"], "door": o["door"],
                   "note": "the cavity opens toward -x over its whole width and height; the open door's top is 2 mm below the rack's"},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    for name in ("keeper", *CAKES):
        state = env.part_state(name)
        objs[name] = {"pos": state["pos"], "quat_wxyz": state["quat_wxyz"],
                      "size_m": [.014,.036,.021] if name == "keeper" else [sp["cups"][CAKES.index(name)]["width_m"]]*2 + [.058]}
    fx["cooling_rack"] = sp["cooling"]
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "finger_width_further_up": 21, "finger_thickness_further_up": 24, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 2 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "oven_front": ((0.30, -0.02, BT + 0.20), (0.76, 0.02, BT + 0.10), 26.0),
        "keeper_close": ((.51, .23, 1.03), (.69,.22,.92), 34.0),
        "cooling_top": ((.36,-.10,1.38), (.355,-.105,.84), 25.0),
        "oven_side": ((0.65, -0.55, BT + 0.25), (0.72, 0.02, BT + 0.10), 28.0),
        "liner_close": ((.29, .01, 1.16), (.585, .018, .94), 26.0),
        "door_top": ((0.52, 0.02, BT + 0.70), (0.58, 0.02, BT + 0.09), 26.0),
    }
