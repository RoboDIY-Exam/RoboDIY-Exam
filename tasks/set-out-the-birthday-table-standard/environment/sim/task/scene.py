"""Scene module of the RoboDIY Exam task set-out-the-birthday-table.

Finish the birthday table: five small jobs at one kitchen counter. Every station is the mechanism of an earlier kitchen
task, on one counter (top z = 0.80, robot base on a riser plate at z = 0.812; metres, Z up):
  * a mousse cake (static) on a gold board, still in its steel baking ring (stuck to the cream: hidden), under a clear
    cover 200 mm across with a flat top, no knob, and a paper sticker on it that a cup does not seal on; on the cake a small
    candle holder with a snug hole; beside it a mat for the cover and a sink tray for the ring;
  * a full box of 20 candles, 7 mm apart; one of them has the birthday colour, which the greeting card shows;
  * a full wine bottle (free, 2.8 kg) whose cork is flush with its lip (its grip on the glass hidden), and a saucer;
  * a toaster oven (static), its door open, with a hot muffin tray on its rack, stuck by grease (hidden).
Everything a part or a tool can touch is a real PhysX collider; the kitchen around, the berries, the candles' wicks and the
plates and glasses at the counter's back are visual.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  CarrierGuide: one-axis captive slide with end stops. The dome ears bear on its solid plate.
  RingStick, CorkGrip: axial adhesion springs with compression stops, released in tension.
  Grease: a capped axial drag drive and rack guide, disabled once the tray is clear.
Measured contact and seat loads latch damage to the ring, wax, sugar socket, cork crown, cork shank and foil crimp.
"""
import math

import numpy as np
from pxr import PhysicsSchemaTools, Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "set-out-the-birthday-table"
TITLE = "Birthday table: cake, candle, wine and muffins"
GOAL = ("Finish the birthday table: take the cover and the baking ring off the cake, stand the candle in the birthday colour in the "
        "holder on the cake, pull the cork out of the wine bottle onto the saucer and the hot muffin tray out of the oven onto its door.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 260000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · carrier guide, ring and cork adhesion, rack drag = declared joints"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: how hard the ring, the cork and the muffin tray hold."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.12, -0.86, 1.56), (0.36, 0.07, 0.87), 28.0)
PIP_OFF = (0.12, -0.14, 0.08)
PIP_FOCAL = 40.0
PP = ROOT + "/Parts/"
PARTS = {k: PP + n for k, n in (("cover", "Cover"), ("ring", "Ring"), ("candle", "Candle"), ("cork", "Cork"), ("bottle", "Bottle"),
                                ("tray", "MuffinTray"), ("slide", "CarrierSlide"))}
SEALABLE = {k: k == "cover" for k in PARTS}
DECLARED_JOINTS = [ROOT + "/Mech/"]
STICK_J, GRIP_J, GREASE_J = (ROOT + "/Mech/" + n for n in ("RingStick", "CorkGrip", "Grease"))
SLIDE_J = ROOT + "/Mech/CarrierGuide"
CARRIER_EAR_N = 6.0
CARRIER_EYE_N = 10.0
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.80
# ---- the cake: its board, the cake, the ring, the candle holder, the cover; the mat and the sink tray
BOARD_R, BOARD_T = 0.118, 0.004
CAKE_R, CAKE_H = 0.075, 0.0645                # the cake's top is 4 mm above the ring's rim
RING_RIN, RING_ROUT, RING_H, RING_MASS = 0.078, 0.0795, 0.060, 0.25
HANG = 0.0005                                 # the ring hangs this far above the board while it sticks
SEAT_K = 4000.0                              # axial stiffness in N/m before adhesion releases
DAMAGE_N = {"ring": 55.0, "candle": 7.5, "cork": 12.0}  # nominal strengths
WALL_CREASE_N = 32.0                         # nominal transverse load on the unsupported steel sheet, both jaws
STICK = (6.0, 14.0)                           # the ring's break-away force (N; hidden)
HOLD_R, HOLD_H, HOLE_R, HOLE_Z = 0.014, 0.016, 0.0047, 0.002   # the candle holder: radius, height; its hole: radius, floor
COVER_R, COVER_T, COVER_H = 0.100, 0.003, 0.115   # the cover: outer radius, wall, height
COVER_MASS, COVER_COM = 0.32, 0.074
STICKER_R, STICKER_T = 0.026, 0.0008          # the paper sticker on its top
MAT_R, MAT_T = 0.115, 0.004
SINK = (0.210, 0.003, 0.006, 0.012)           # the sink tray: outside, floor, its rim's width and height above the floor
CAKE_LIMIT_N = 10.0                           # the cake (and the holder on it) must not be pressed harder
# ---- the candles
COLOURS = {"red": (.82, .07, .07), "orange": (.95, .42, .04), "yellow": (.95, .82, .10), "green": (.08, .55, .18), "blue": (.07, .22, .80),
           "pink": (.95, .38, .68)}
CROWS, CCOLS, CPITCH = 4, 5, 0.015            # rows along y, columns along x
CANDLE_A, CANDLE_L = 0.004, 0.075             # a candle: half its width across flats, its length
FOOT_H = .010                                # flat foot below the round candle shaft
LIP_LOAD_N = .90                             # bending fracture of the projecting sugar lips
CANDLE_MASS, CANDLE_MU = 0.008, 0.45
CBOX = (5 * 0.015 + 0.015, 4 * 0.015 + 0.015, 0.045, 0.003)   # the candle box: x, y, its plate's top, its floor's top
WELL = 0.0047                                 # half the opening in its plate round a candle
# ---- the bottle, its cork, the saucer
BODY_R, BODY_H, SHOULDER_H, BOT_H = 0.0525, 0.150, 0.060, 0.280
NECK_R, LIP_R, LIP_H = 0.016, 0.0175, 0.012
BORE_R, BORE_D = 0.0120, 0.046                # the neck's bore: radius, depth from the lip
BOTTLE_MASS, BOTTLE_MU = 2.8, 0.6
CORK_R, CORK_L, CORK_MASS, CORK_MU = 0.009, 0.044, 0.008, 0.7
CORK_SPLIT_DEPTH = 0.022                     # transverse fault below the dry upper plug
CORK_SPLIT_N = 4.0
PULL = (8.0, 14.0)                            # the cork's grip on the glass (N; hidden)
SAUCER_R, SAUCER_H, SAUCER_RIM = 0.060, 0.004, 0.010
# ---- the oven and the muffin tray, in the oven's own frame: x into the oven, its front at x = 0 (x is world +y)
OVEN = (0.260, 0.300, 0.250)                  # deep, wide, tall (above its feet)
FEET, WALL = 0.015, 0.010
CAV_Y, CAV_Z0, CAV_Z1 = 0.130, 0.035, 0.215   # the cavity: half width; floor and ceiling above the counter
RACK_Z, DOOR_DROP, DOOR_L, DOOR_W = 0.085, 0.002, 0.190, 0.280   # the open door lies 2 mm below the rack (no seam to snag on)
TRAY = (0.150, 0.210, 0.032)                  # the tray: deep, wide, its sheet's top
SHEET_T, SKIRT = 0.002, 0.025
CUP_R, CUP_RB, CUPS_X, CUPS_Y = 0.024, 0.018, (-0.011, 0.047), (-0.066, 0.0, 0.066)
SLOT = (-0.055, 0.018, 0.030)                 # the handle slot: its middle's x in the tray, its size along x, along y
TAB_OFFSETS = (-0.044, 0.0, 0.044)            # slot centres across the front margin in tray coordinates
RETURN_STEP = 0.005                          # height of steel shoulder above the foil return
FOIL_TEAR_N = 3.0
WITNESS_FRACTION = .55
WITNESS_HOLD_S = 3.0
TRAY_MASS, TRAY_MU = 0.9, 0.30
GREASE = (3.0, 7.0)                           # the grease's hold on top of the friction (N; hidden)
BEND_N = 30.0                                 # pulled harder than this, the tray's rim bends


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    at = lambda x, y, s: (x + j(s), y + j(s))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    cx, cy = at(0.49, 0.03, 0.010)                              # the cake
    hx, hy = cx + j(0.012), cy + j(0.012)                       # the holder on it
    vx, vy = at(cx, cy, 0.004)                                  # the cover over it
    rho, phi = float(rng.uniform(0.008, 0.022)), float(rng.uniform(0.0, 2 * math.pi))   # the sticker, from the cover's middle
    mx, my = at(0.36, -0.25, 0.008)                             # the mat
    kx, ky = at(0.02, 0.42, 0.010)                              # the sink tray
    bx, by = at(0.34, 0.185, 0.008)                             # the candle box
    ox, oy = at(0.61, -0.24, 0.010)                             # the bottle
    sx, sy = at(0.66, -0.07, 0.008)                             # the saucer
    ex, ey = 0.42 + j(0.010), 0.48 + j(0.008)                   # the oven: its middle's x, its front's y
    depth = float(rng.uniform(0.030, 0.060))                    # the tray's front edge inside the opening
    gx, gy, gyaw = 0.715 + j(0.008), 0.165 + j(0.008), 16.0 + j(6.0)   # the card
    names = list(COLOURS); birthday = names[int(rng.integers(0, len(names)))]; others = [n for n in names if n != birthday]
    k = int(rng.integers(0, CROWS * CCOLS))                     # which candle has the birthday colour
    colours = [birthday if i == k else others[int(rng.integers(0, len(others)))] for i in range(CROWS * CCOLS)]
    stick, pull, grease = (float(rng.uniform(*v)) for v in (STICK, PULL, GREASE))        # hidden
    ctop = BT + BOARD_T + CAKE_H; lip = BT + BOT_H; ty = ey + depth + TRAY[0] / 2
    wells = [[bx + (c - (CCOLS - 1) / 2) * CPITCH, by + (r - (CROWS - 1) / 2) * CPITCH] for r in range(CROWS) for c in range(CCOLS)]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012], "clear_top_z": round(lip + 0.04, 5),
        "cake": {"center_xy": r5([cx, cy]), "r": CAKE_R, "top_z": round(ctop, 5), "board_r": BOARD_R, "board_top_z": round(BT + BOARD_T, 5), "limit_N": CAKE_LIMIT_N},
        "ring": {"bottom_z": round(BT + BOARD_T + HANG, 5), "stick_N": round(stick, 3)},
        "holder": {"center_xy": r5([hx, hy]), "top_z": round(ctop + HOLD_H, 5), "hole_floor_z": round(ctop + HOLE_Z, 5), "hole_r": HOLE_R},
        "cover": {"pos": r5([vx, vy, BT + BOARD_T]), "sticker_xy": r5([rho * math.cos(phi), rho * math.sin(phi)])},
        "mat": {"center_xy": r5([mx, my]), "r": MAT_R, "top_z": round(BT + MAT_T, 5)},
        "sink": {"center_xy": r5([kx, ky]), "size": SINK[0], "floor_z": round(BT + SINK[1], 5)},
        "box": {"center_xy": r5([bx, by]), "plate_top_z": round(BT + CBOX[2], 5), "floor_z": round(BT + CBOX[3], 5), "wells_xy": [r5(w) for w in wells], "colours": colours},
        "candle": {"index": k, "colour": birthday, "pos": r5([*wells[k], BT + CBOX[3] + 0.0002])},
        "card": {"center_xy": r5([gx, gy]), "yaw_deg": round(gyaw, 3)},
        "bottle": {"center_xy": r5([ox, oy]), "top_z": round(lip, 5)},
        "cork": {"pull_N": round(pull, 3), "relief_deg": int(rng.choice([0, 60, 120]))},
        "saucer": {"center_xy": r5([sx, sy]), "r": SAUCER_R, "floor_z": round(BT + SAUCER_H, 5)},
        "oven": {"center_x": round(ex, 5), "front_y": round(ey, 5), "size": list(OVEN), "top_z": round(BT + FEET + OVEN[2], 5), "rack_top_z": round(BT + RACK_Z, 5),
                 "cavity": {"x": r5([ex - CAV_Y, ex + CAV_Y]), "y": r5([ey, ey + OVEN[0] - WALL]), "z": r5([BT + CAV_Z0, BT + CAV_Z1])},
                 "door": {"x": r5([ex - DOOR_W / 2, ex + DOOR_W / 2]), "y": r5([ey - DOOR_L, ey]), "top_z": round(BT + RACK_Z - DOOR_DROP, 5)}},
        "tray": {"start_xyz": r5([ex, ty, BT + RACK_Z]), "grease_N": round(grease, 3), "bend_N": BEND_N,
                 "band_index": int(rng.integers(len(TAB_OFFSETS)))},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["ring.stick_N (how hard the baking ring sticks to the cake)", "cork.pull_N (how hard the cork grips the glass)",
                   "tray.band_index (which slot has its load-bearing band)", "cork.relief_deg (opposed clearances in the dry crown)", "tray.grease_N (how hard the baked-on grease holds the muffin tray on the rack)"],
    }
    spec["ring"]["shoe_deg"] = int(rng.choice([30, 90, 150]))
    # The two outer levels of the folded slot also occur on plain foil.
    tray = spec["tray"]
    upper = float(rng.choice([.007, .0055, .004]))
    lower = upper + 2 * RETURN_STEP
    plain = [i for i in range(len(TAB_OFFSETS)) if i != tray["band_index"]]
    tray["return_depths"] = [lower] * len(TAB_OFFSETS)
    tray["return_depths"][int(rng.choice(plain))] = upper
    spec["hidden"] += ["ring.shoe_deg (diameter through the two stiffening shoes)",
                       "tray.return_depths (depths of the folded foil returns)"]
    spec["candle"]["foot_deg"] = int(rng.choice([0, 60, 120]))
    spec["holder"]["slot_deg"] = int(rng.choice([0, 60, 120]))
    spec["hidden"] += ["candle.foot_deg (moulded foot axis)", "holder.slot_deg (sugar socket axis)"]
    tray["steel_level"] = int(rng.integers(3))
    tray["tear_N"] = round(FOIL_TEAR_N * rng.uniform(.70, 1.30), 5)
    spec["holder"]["chip_N"] = round(LIP_LOAD_N * rng.uniform(.70, 1.30), 5)
    spec["hidden"] += ["tray.steel_level (level of the carrier tongue)",
                       "tray.tear_N (residual crimp strength)", "holder.chip_N (sugar lip strength)"]
    for part in ("ring", "candle"):
        spec[part]["strength_N"] = round(DAMAGE_N[part] * rng.uniform(.70, 1.30), 5)
    tray["strip_offset_m"] = float(rng.choice([-.010, 0., .010]))
    spec["hidden"] += ["ring.strength_N (crease load)", "candle.strength_N (wax fracture load)",
                       "tray.strip_offset_m (transverse position of the steel strip within its slot)"]
    hand = int(rng.choice([-1, 1]))
    spec["slide"] = {"pos": r5([vx, vy-.128, BT+BOARD_T]),
                     "throw": hand * round(float(rng.uniform(.011, .021)), 5),
                     "closed_play": round(float(rng.uniform(.002, .004)), 5)}
    spec["hidden"].append("slide.throw and closed_play (hand, registration and end play behind the carrier fascia)")
    return spec


def workspace(spec):
    return {"x": [-0.45, 1.05], "y": [-0.80, 0.85], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only kitchen round the counter, out of the arm's reach: floor, walls, wall cabinets, a window, a fridge; for
    the party a garland of pennants, balloons, a stack of plates and glasses at the counter's back."""
    P = "/World/Room"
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
    party = [A.mat("Party" + n, c, .5) for n, c in COLOURS.items()]
    for i in range(15):                                                # the garland along the side wall, above the oven
        x = -0.62 + 0.13 * i; z = 1.30 - 0.10 * math.sin(math.pi * i / 14)
        A.hull(P + f"/Pennant{i}", [[x + u, 1.560 + v, z + w] for u, w in ((-0.05, 0.0), (0.05, 0.0), (0.0, -0.11)) for v in (0.0, 0.003)], party[i % 6])
    ball = [[math.cos(a) * math.cos(b), math.sin(a) * math.cos(b), 1.15 * math.sin(b)] for a in np.arange(20) * math.pi / 10 for b in np.linspace(-1.5, 1.5, 9)]
    for i, (x, y, z) in enumerate(((0.66, 1.20, 1.34), (0.80, 1.30, 1.46), (0.94, 1.22, 1.30), (-0.30, 1.30, 1.42), (-0.16, 1.22, 1.28))):
        A.hull(P + f"/Balloon{i}", [[x + 0.085 * u, y + 0.085 * v, z + 0.085 * w] for u, v, w in ball], party[(2 * i + 4) % 6])
        A.box(P + f"/String{i}", (x, y, z / 2 - 0.05), (0.002, 0.002, z - 0.1), handle, .0005)
    china = A.mat("PartyChina", (.94, .94, .92), .25); glass = A.mat("PartyGlass", (.85, .88, .90), .05, opacity=0.35)
    for i in range(6):
        A.prism(P + f"/Plate{i}", (0.95, 0.34, BT + 0.004 + 0.007 * i), 0.070, 0.005, china, 48, r_top=0.095)
    for i, (x, y) in enumerate(((0.90, 0.08), (0.98, 0.04), (0.92, -0.04), (1.00, -0.08))):
        A.prism(P + f"/GlassFoot{i}", (x, y, BT + 0.002), 0.032, 0.004, glass, 32); A.prism(P + f"/GlassStem{i}", (x, y, BT + 0.045), 0.004, 0.082, glass, 12)
        A.prism(P + f"/GlassBowl{i}", (x, y, BT + 0.130), 0.026, 0.090, glass, 32, r_top=0.036)
    lamp = A.mat("KitchenLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.0, 8.6))
    for n, x in (("A", -0.2), ("B", 1.0)):
        A.box(P + "/Lamp" + n, (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    return {"props": []}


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


def _shell(A, path, prof, n, pm=None, look=None, offset=0.0003, cx=0.0, cy=0.0):
    """A ring of sectors of a shell of revolution about (cx, cy): prof = [(r_in, r_out, z), ...] from bottom to top; one
    convex piece per sector and profile step. Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            pts = []
            for (ri, ro, z) in (prof[m], prof[m + 1]):
                for a in (a0, a1):
                    for r in ((ri * c if pm is not None else ri), ro):
                        pts.append([cx + r * math.cos(a), cy + r * math.sin(a), z])
            _hull(A, path + f"{k:02d}_{m}", pts, look=look, pm=pm, offset=offset)


def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _turn_xy(points, angle, cx=0., cy=0.):
    a = math.radians(angle)
    co, si = math.cos(a), math.sin(a)
    return [(cx + co*x - si*y, cy + si*x + co*y, z) for x, y, z in points]


def _solid(A, path, pts, look, pm, offset=0.0003):
    """A convex piece seen as it collides."""
    _hull(A, path + "Col", pts, pm=pm, offset=offset); return _hull(A, path, pts, look)


def _part(A, name, pos, yaw, mass, com=None, inertia=None):
    """A workpiece: a rigid body with its mass properties."""
    prim = S.rigid(A, PARTS[name], tuple(float(v) for v in pos), yaw, mass); m = UsdPhysics.MassAPI(prim)
    if com is not None:
        m.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in com]))
    if inertia is not None:
        m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    return prim, PARTS[name]


def _damp(prim, ang, lin=None):
    px = PhysxSchema.PhysxRigidBodyAPI(prim); px.CreateAngularDampingAttr(ang)
    if lin is not None:
        px.CreateLinearDampingAttr(lin)


def _ring(r0, r1, z0, z1):
    return [(r0, r1, z0), (r0, r1, z1)]


def _sector(r0, r1, k, n, z0, z1):
    return [[r * math.cos(a), r * math.sin(a), z] for a in (2 * math.pi * k / n, 2 * math.pi * (k + 1) / n) for r in (r0, r1) for z in (z0, z1)]


def _slab(A, path, c, sz, look, pm, bevel=.001):
    """A static or rigid box seen as it collides."""
    A.box(path, c, sz, look, bevel); A.collider_box(path + "Col", c, sz, pm, .0004)


# --------------------------------------------------------------------------------------------------- the task parts
def moving_witness(A, part, radius, base, height):
    """A non-colliding stress coating, positioned from the part pose at the trace rate."""
    path = ROOT + "/" + part.capitalize() + "Colour"
    UsdGeom.Xform.Define(A.stage, path).AddTransformOp().Set(Gf.Matrix4d(1.))
    colour = A.mat("AmberStrain", (1., .34, .005), .55, emissive=(.9, .22, .002))
    _shell(A, path + "/Band", _ring(radius-.0006, radius, base, base+height), 48, look=colour)
    if part == "candle":
        _shell(A, path + "/LowerBand", _ring(radius-.0005, radius, .047, .054), 32, look=colour)
        A.prism(path + "/Cap", (0., 0., CANDLE_L+.00015), CANDLE_A, .0002, colour, 24)


def place_witness(env, part):
    pose = env.part_state(part)
    w, x, y, z = map(float, pose["quat_wxyz"])
    transform = Gf.Matrix4d(1.)
    transform.SetRotate(Gf.Quatd(w, Gf.Vec3d(x, y, z)))
    transform.SetTranslateOnly(Gf.Vec3d(*map(float, pose["pos"])))
    return transform


def add_cake(A, spec):
    """The cake on its board and the candle holder (static), the ring and the cover (rigid bodies, their frames at the middle
    of their lower edges), the mat and the sink tray (static)."""
    c = spec["cake"]; cx, cy = c["center_xy"]; z0 = c["board_top_z"]; zt = c["top_z"]
    _solid(A, ROOT + "/Board/Disc", _prism(_poly(BOARD_R, 48), BT, z0, cx, cy), A.mat("CakeBoardGold", (.85, .70, .30), .3, .8), A.pmat("board", .5, .45))
    Q = ROOT + "/Cake"
    _hull(A, Q + "/Col", _prism(_poly(CAKE_R, 48), z0, zt, cx, cy), pm=A.pmat("mousse", .6, .5))
    for k, (a0, a1, col) in enumerate([(0.000, 0.012, (.38, .22, .14)), (0.012, 0.030, (.88, .80, .70)), (0.030, 0.034, (.45, .28, .18)),
                                       (0.034, 0.060, (.93, .72, .74)), (0.060, CAKE_H, (.93, .88, .80))]):   # sponge, cream, sponge, mousse, icing
        A.prism(Q + f"/Layer{k}", (cx, cy, z0 + (a0 + a1) / 2), CAKE_R, a1 - a0, A.mat(f"CakeLayer{k}", col, .55), 64)
    fruit = [A.mat("Raspberry", (.70, .08, .15), .5), A.mat("Blueberry", (.12, .14, .38), .5), A.mat("Strawberry", (.85, .12, .10), .4)]
    for k in range(18):                                                # berries on top (visual, 8 mm high)
        a = 2 * math.pi * k / 18; r = 0.060 + 0.004 * (k % 2)
        A.prism(Q + f"/Berry{k}", (cx + r * math.cos(a), cy + r * math.sin(a), zt + 0.004), 0.0062, 0.008, fruit[k % 3], 14, r_top=0.0035)
    mint = A.mat("Mint", (.20, .55, .25), .6)
    for k in range(6):
        a = 2 * math.pi * (k + 0.25) / 6; A.prism(Q + f"/Mint{k}", (cx + 0.050 * math.cos(a), cy + 0.050 * math.sin(a), zt + 0.001), 0.005, 0.002, mint, 6)
    # the candle holder: a white flower with a snug hole
    hx, hy = spec["holder"]["center_xy"]; Q = ROOT + "/Flower"; white = A.mat("FlowerWhite", (.96, .96, .97), .4); pf = A.pmat("flower", .4, .35)
    _solid(A, Q + "/Base", _prism(_poly(HOLD_R, 24), zt, zt + HOLE_Z, hx, hy), white, pf)
    prof = _ring(HOLE_R, HOLD_R, zt + HOLE_Z, zt + HOLD_H)
    _shell(A, Q + "/RimCol", prof, 16, pm=pf, cx=hx, cy=hy); _shell(A, Q + "/Rim", prof, 24, look=white, cx=hx, cy=hy)
    # Two opposing sugar lips span the bore partway down. The rectangular
    # opening between them admits the flat candle foot at matching azimuth.
    sugar = A.pmat("sugar_lips", .4, .35)
    lip_material = PhysxSchema.PhysxMaterialAPI(sugar.GetPrim())
    lip_material.CreateCompliantContactStiffnessAttr(1200.)
    lip_material.CreateCompliantContactDampingAttr(2.)
    for side in (-1, 1):
        corners = _box((-.0049, .0021, zt + HOLE_Z + .0062),
                       (.0049, .0050, zt + HOLE_Z + .0070))
        points = _turn_xy([(x, side*y, z) for x, y, z in corners], spec["holder"]["slot_deg"], hx, hy)
        _solid(A, Q + ("/LipA" if side > 0 else "/LipB"), points, white, sugar, offset=.00012)
    # The pressure-indicating band on the rim changes colour under lip bending.
    # The annulus leaves the foot and its fit visible from above.
    witness = A.xform(Q + "/Witness")
    red = A.mat("LoadedGlaze", (.85, .025, .10), .65)
    _shell(A, Q + "/Witness/Glaze", _ring(.007, .013, zt+HOLD_H+.0001, zt+HOLD_H+.0002),
           24, look=red, cx=hx, cy=hy)
    UsdGeom.Imageable(witness).MakeInvisible()
    split = A.mesh(Q + "/Chip", [(hx+.005, hy+.001, zt+HOLD_H+.0001),
                    (hx+.005, hy+.0023, zt+HOLD_H+.0001), (hx+.012, hy+.005, zt+HOLD_H+.0001)],
                   [(0, 1, 2)], A.mat("ChippedSugar", (.35,.22,.20), .9), double=True)
    UsdGeom.Imageable(split).MakeInvisible()
    for k in range(8):
        a = 2 * math.pi * k / 8; A.prism(Q + f"/Petal{k}", (hx + 0.013 * math.cos(a), hy + 0.013 * math.sin(a), zt + 0.0015), 0.006, 0.003, A.mat("PetalPink", (.96, .70, .80), .5), 16)
    # the ring
    prim, G = _part(A, "ring", (cx, cy, spec["ring"]["bottom_z"]), 0.0, RING_MASS, (0, 0, RING_H / 2), (9e-4, 9e-4, 1.6e-3))
    PhysxSchema.PhysxRigidBodyAPI(prim).CreateEnableSpeculativeCCDAttr(True)
    _shell(A, G + "/Col", _ring(RING_RIN, RING_ROUT, 0.0, RING_H), 40, pm=A.pmat("ring_steel", .4, .35))
    _shell(A, G + "/Wall", _ring(RING_RIN, RING_ROUT, 0.0, RING_H), 64, look=A.mat("RingSteel", (.82, .83, .85), .18, 1.0))
    # Two stamped lifting shoes riveted to the thin shell. Their tangent faces
    # stand proud of the wall and carry the clamp reaction on this diameter.
    shoes = A.mat("BrushedShoe", (.62, .64, .66), .32, .85)
    for i in range(2):
        a = math.radians(spec["ring"]["shoe_deg"]) + i * math.pi
        cs, sn = math.cos(a), math.sin(a)
        pts = [[cs*x-sn*y, sn*x+cs*y, z] for x,y,z in
               _box((RING_ROUT-.001, -.009, .016), (RING_ROUT+.002, .009, RING_H-.003))]
        _solid(A, G + f"/Shoe{i}", pts, shoes, A.pmat("shoe_steel", .55, .5))
    moving_witness(A, "ring", RING_ROUT+.0005, RING_H-.009, .0092)
    crease = A.mat("FoldedSteel", (.35, .38, .39), .26, .9)
    dent = A.mesh(G + "/Damage", [(RING_ROUT, -.008, .010), (RING_ROUT, .001, .025),
                  (RING_ROUT, .007, .056), (RING_ROUT + .0015, -.001, .038)],
                  [(0, 1, 3), (1, 2, 3)], crease, double=True)
    UsdGeom.Imageable(dent).MakeInvisible()
    # the cover: a clear cylinder with a flat top; on it the paper sticker ("Label": the platform's word for porous paper)
    prim, V = _part(A, "cover", spec["cover"]["pos"], 0.0, COVER_MASS, (0, 0, COVER_COM), (1.9e-3, 1.9e-3, 2.4e-3))
    clear = A.mat("CoverAcrylic", (.86, .92, .95), .04, opacity=0.16); edge = A.mat("CoverEdge", (.75, .86, .92), .1, opacity=0.45); pc = A.pmat("cover_acrylic", .35, .3)
    ztop = COVER_H - COVER_T
    _hull(A, V + "/TopCol", _prism(_poly(COVER_R, 60), ztop, COVER_H), pm=pc); _shell(A, V + "/WallCol", _ring(COVER_R - COVER_T, COVER_R, 0.0, ztop), 32, pm=pc)
    pts = [[x, y, z] for z in (0.003, ztop) for x, y in _poly(COVER_R, 72)]   # its looks: one open skin (few layers to see through), two edges
    u, v = spec["cover"]["sticker_xy"]; quads = [[k, (k + 1) % 72, 72 + (k + 1) % 72, 72 + k] for k in range(72)]
    top = [[x, y, ztop] for x, y in _poly(COVER_R, 72)] + [[u + x, v + y, ztop] for x, y in _poly(STICKER_R - 0.0005, 72)]   # open under the sticker, which the renderer would else dim
    skin = [A.mesh(V + "/Skin", pts, quads, clear, double=True), A.mesh(V + "/Top", top, quads, clear, double=True)]
    skin += [_hull(A, V + f"/Edge{n}{k:02d}", _sector(COVER_R - COVER_T, COVER_R + 0.0003, k, 48, z, z + 0.003), edge) for n, z in (("Lo", 0.0), ("Hi", ztop)) for k in range(48)]
    for p in skin:                                                     # clear acrylic lets the light through
        UsdGeom.PrimvarsAPI(p).CreatePrimvar("doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
    _solid(A, V + "/LabelSticker", _prism(_poly(STICKER_R, 32), COVER_H, COVER_H + STICKER_T, u, v), A.mat("StickerPaper", (.96, .80, .25), .8), pc, offset=0.0002)
    A.prism(V + "/StickerHeart", (u, v, COVER_H + STICKER_T + 0.00005), STICKER_R * 0.7, 0.0001, A.mat("StickerRed", (.80, .12, .20), .7), 5)
    _damp(prim, 0.5)
    # the mat and the sink tray
    x, y = spec["mat"]["center_xy"]
    _solid(A, ROOT + "/Mat/Disc", _prism(_poly(MAT_R, 48), BT, BT + MAT_T, x, y), A.mat("MatFelt", (.35, .52, .60), .9), A.pmat("mat", .6, .55))
    x, y = spec["sink"]["center_xy"]; W, T, B, H = SINK; steel = A.mat("SinkSteel", (.70, .73, .76), .3, .8); ps = A.pmat("sink_steel", .4, .35); Q = ROOT + "/Sink"
    _slab(A, Q + "/Floor", (x, y, BT + T / 2), (W, W, T), steel, ps)
    for n, dx, dy, sx, sy in (("N", 0, -1, W, B), ("S", 0, 1, W, B), ("W", -1, 0, B, W - 2 * B), ("E", 1, 0, B, W - 2 * B)):
        _slab(A, Q + "/Rim" + n, (x + dx * (W - B) / 2, y + dy * (W - B) / 2, BT + (T + H) / 2), (sx, sy, T + H), steel, ps)


def add_carrier(A, spec):
    """A two-lug keyhole slide on a flanged cake-carrier base. All bearing faces are colliders."""
    x, y, z = spec["slide"]["pos"]
    V = PARTS["cover"]
    plastic = A.mat("CarrierIvory", (.84,.78,.63), .48)
    orange = A.mat("SliderOrange", (.88,.31,.045), .48)
    steel = A.mat("SlidePlate", (.55,.59,.62), .28,.7)
    black = A.mat("CarrierBoot", (.065,.078,.09), .55)
    pm = A.pmat("carrier_hardware", .32,.25)
    def block(path, lo, hi, finish, origin=(0.,0.,0.)):
        points = np.asarray(_box(lo, hi)) + origin
        _solid(A, path, points, finish, pm, offset=.00012)
    for i, u in enumerate((-.030,.030)):
        block(V+f"/EarRoot{i}", (u-.002,-.099,.0007), (u+.002,-.092,.0025), plastic)
        block(V+f"/CarrierEar{i}", (u-.002,-.107,.0007), (u+.002,-.0985,.0032), plastic)
    # The plate translates in x. Two inward comb teeth have unequal openings.
    # The narrow far opening lies entirely within the broad near opening.
    _, P = _part(A, "slide", (x,y,z), 0., .038, (0,0,.008), (.000014,.000040,.000045))
    throw = spec["slide"]["throw"]
    near = -.030 - throw + math.copysign(.0038, throw)
    far = .030 - throw
    for i,(left,right) in enumerate(((-.075,near-.0105),(near+.0105,far-.0052),(far+.0052,.075))):
        block(P+f"/Plate{i}", (left,.017,.007), (right,.028,.010), steel)
    block(P+"/Spine", (-.075,.014,.007), (.075,.018,.010), steel)
    block(P+"/Stem", (-.006,-.006,.007), (.006,.015,.010), orange)
    # The two sides of the thumb eye lie beneath a narrow access slot.
    for i, side in enumerate((-1,1)):
        u=side*.005
        block(P+f"/Eye{i}", (u-.0015,-.005,.009), (u+.0015,.006,.018), orange)
    split=A.mesh(P+"/EyeCrack", [(-.006,.002,.0181),(-.004,-.002,.0181),(-.0038,.002,.0181)],
                 [(0,1,2)], black,double=True)
    UsdGeom.Imageable(split).MakeInvisible()
    Q=ROOT+"/Carrier"
    def fixed(name,lo,hi,look=black):
        block(Q+"/"+name,lo,hi,look,(x,y,z))
    fixed("Base",(-.104,-.011,-.0039),(.104,.030,0.),plastic)
    fixed("BrowFront",(-.103,-.011,.019),(.103,-.0034,.022))
    fixed("BrowBack",(-.103,.0034,.019),(.103,.014,.022))
    fixed("FrontWall",(-.104,-.011,0.),(.104,-.008,.020))
    for i,side in enumerate((-1,1)):
        u=side*.102
        fixed(f"End{i}",(u-.001,-.010,0.),(u+.001,.028,.020))
    # Each toe travels vertically through an individual guide in the fascia.
    # In front of each toe a small inspection port looks through the same plate.
    for i,(left,right) in enumerate(((-.103,-.0332),(-.0268,.0268),(.0332,.103))):
        fixed(f"Bonnet{i}",(left,.014,.012),(right,.0278,.015))
    enamel = A.mat("PortEnamel", (1.,.40,.012), .65, emissive=(.85,.21,.003))
    for i,u in enumerate((-.030,.030)):
        fixed(f"PortFloor{i}",(u-.004,.016,0.),(u+.004,.021,.0015),enamel)
    # Side walls of the toe sockets and a rear board rim locate the dome until lift-off.
    for i,u in enumerate((-.030,.030)):
        for j,side in enumerate((-1,1)):
            a=u+side*.0038
            fixed(f"Cheek{i}{j}",(a-.0008,.021,.0001),(a+.0008,.028,.0066),plastic)
    fixed("RearLocator",(-.012,.230,0.),(.012,.233,.0065),plastic)
    crack=A.mesh(V+"/CatchCrack", [(-.032,-.106,.0033),(-.0305,-.102,.0033),(-.029,-.106,.0033)],
                 [(0,1,2)], black,double=True)
    UsdGeom.Imageable(crack).MakeInvisible()


def candle_points():
    """A candle's hull points: a dodecagon with flats facing +-x and +-y, 8 mm across flats, its bottom at z = 0."""
    return _prism(_poly(CANDLE_A / math.cos(math.pi / 12), 12, math.pi / 12), 0.0, CANDLE_L)


def _candle(A, P, colour, x=0.0, y=0.0, z=0.0, bottom=0.):
    """A candle's looks: the wax in its colour, two white bands near its top, the wick."""
    A.hull(P + "/Wax", [[x + p[0], y + p[1], z + max(bottom, p[2])] for p in candle_points()], A.mat("Wax_" + colour, COLOURS[colour], .45))
    for k, h in enumerate((0.052, 0.062)):
        A.prism(P + f"/Band{k}", (x, y, z + h), CANDLE_A * 1.045, 0.003, A.mat("WaxWhite", (.97, .96, .93), .5), 24)
    A.prism(P + "/Wick", (x, y, z + CANDLE_L + 0.003), 0.0007, 0.006, A.mat("Wick", (.85, .82, .75), .9), 6)


def add_candles(A, spec):
    """The candle box (static: its floor, sides, and the plate round the one well that matters) with 19 static candles, the
    candle in the birthday colour (a rigid body, its frame at its bottom's middle), the greeting card (static)."""
    b = spec["box"]; bx, by = b["center_xy"]; X, Y, H, F = CBOX; P = ROOT + "/CandleBox"; k0 = spec["candle"]["index"]; wx, wy = b["wells_xy"][k0]
    kraft = A.mat("BoxKraft", (.55, .42, .72), .7); dark = A.mat("WellDark", (.20, .14, .28), .8); pm = A.pmat("candle_box", .4, .35); pw = A.pmat("wax", CANDLE_MU, CANDLE_MU - .05)
    _slab(A, P + "/Floor", (bx, by, BT + F / 2), (X, Y, F), kraft, pm)
    for n, cx, cy, sx, sy in (("N", bx, by - Y / 2 + 0.001, X, 0.002), ("S", bx, by + Y / 2 - 0.001, X, 0.002), ("W", bx - X / 2 + 0.001, by, 0.002, Y), ("E", bx + X / 2 - 0.001, by, 0.002, Y)):
        _slab(A, P + "/Side" + n, (cx, cy, BT + H / 2), (sx, sy, H), kraft, pm, .0003)
    x0, x1, y0, y1 = bx - X / 2, bx + X / 2, by - Y / 2, by + Y / 2; zp0, zp1 = BT + H - 0.004, BT + H
    for n, lo, hi in (("L", (x0, y0), (wx - WELL, y1)), ("R", (wx + WELL, y0), (x1, y1)), ("F", (wx - WELL, y0), (wx + WELL, wy - WELL)), ("B", (wx - WELL, wy + WELL), (wx + WELL, y1))):
        _solid(A, P + "/Plate" + n, _box((*lo, zp0), (*hi, zp1)), kraft, pm)
    for i, (x, y) in enumerate(b["wells_xy"]):
        if i != k0:
            A.box(P + f"/Well{i}", (x, y, zp1 + 0.0001), (2 * WELL, 2 * WELL, 0.0002), dark, .00005)
            _candle(A, ROOT + f"/Neighbours/C{i}", b["colours"][i], x, y, b["floor_z"])
            _hull(A, ROOT + f"/Neighbours/C{i}/Col", [[x + p[0], y + p[1], b["floor_z"] + p[2]] for p in candle_points()], pm=pw)
    prim, C = _part(A, "candle", spec["candle"]["pos"], 0.0, CANDLE_MASS, (0, 0, CANDLE_L / 2), (6e-6, 6e-6, 1.5e-6))   # inertia x1.5: solver stability
    colour = spec["candle"]["colour"]
    _candle(A, C + "/Vis", colour, bottom=FOOT_H)
    _hull(A, C + "/Col", [(x, y, max(FOOT_H, z)) for x, y, z in candle_points()], pm=pw, offset=.0002)
    foot = _turn_xy(_box((-.0037, -.00115, 0.), (.0037, .00115, FOOT_H)), spec["candle"]["foot_deg"])
    _solid(A, C + "/Foot", foot, A.mat("Wax_" + colour, COLOURS[colour], .45), pw, offset=.00012)
    _damp(prim, 1.0)
    moving_witness(A, "candle", CANDLE_A*1.065, CANDLE_L-.010, .0101)
    seam = [(x * 1.015, y * 1.015, z + .001 * math.sin(3*i)) for i, (x, y) in
            enumerate(_poly(CANDLE_A / math.cos(math.pi / 12), 12, math.pi / 12)) for z in (.055, .056)]
    crack = A.mesh(C + "/Damage", seam, [[2*i, 2*i+1, (2*i+3)%24, (2*i+2)%24] for i in range(12)],
                   A.mat("BrokenWax", (.19, .12, .10), .9), double=True)
    UsdGeom.Imageable(crack).MakeInvisible()
    # the greeting card: a folded card standing like a tent, on both faces a large candle in the birthday colour
    g = spec["card"]; G = ROOT + "/Card"; A.xform(G, (*g["center_xy"], BT), float(g["yaw_deg"])); W, L, t = 0.104, 0.095, math.radians(14.0)
    d = L * math.sin(t)
    _solid(A, G + "/Tent", [[x, y, z] for x in (-W / 2, W / 2) for y, z in ((-d, 0.0), (d, 0.0), (0.0, L * math.cos(t)))], A.mat("CardWhite", (.97, .96, .93), .7), A.pmat("card", .5, .45))
    col = A.mat("Wax_" + spec["candle"]["colour"], COLOURS[spec["candle"]["colour"]], .45); flame = A.mat("CardFlame", (.98, .72, .10), .6); cream = A.mat("CardCake", (.62, .40, .26), .7)
    for s in (-1, 1):
        def patch(name, pts, look, h):                                 # points (across, up the face), h proud of it
            out = [[u, s * (d - w * math.sin(t) + e * math.cos(t)), w * math.cos(t) + e * math.sin(t)] for u, w in pts for e in (0.0, h)]
            _hull(A, G + f"/Face{'NP'[s > 0]}{name}", out, look)
        rect = lambda u0, u1, w0, w1: [(u0, w0), (u1, w0), (u1, w1), (u0, w1)]   # noqa: E731
        patch("Cake", rect(-0.036, 0.036, 0.008, 0.024), cream, 0.0004); patch("Candle", rect(-0.010, 0.010, 0.024, 0.066), col, 0.0005)
        patch("Flame", [(-0.005, 0.072), (0.0, 0.067), (0.005, 0.072), (0.0, 0.086)], flame, 0.0005)
        for n, r in (("EdgeL", rect(-0.050, -0.045, 0.004, 0.091)), ("EdgeR", rect(0.045, 0.050, 0.004, 0.091))):
            patch(n, r, col, 0.0004)


def add_wine(A, spec):
    """The bottle (a rigid body, its frame at its base's middle: body, shoulder and the neck under the bore as hulls, the neck
    and its lip as rings of 24 sectors round the bore), the cork (a rigid body, its frame at its top's middle), the saucer."""
    b = spec["bottle"]; bx, by = b["center_xy"]; glass = A.mat("WineGlassGreen", (.05, .16, .08), .08); pb = A.pmat("bottle_glass", BOTTLE_MU, BOTTLE_MU * 0.9)
    _, B = _part(A, "bottle", (bx, by, BT), 0.0, BOTTLE_MASS, (0, 0, 0.090), (0.0115, 0.0115, 0.0040))
    zs = BODY_H + SHOULDER_H; zb = BOT_H - BORE_D
    _solid(A, B + "/Body", _prism(_poly(BODY_R, 40), 0.0, BODY_H), glass, pb, offset=.0005)
    _solid(A, B + "/Shoulder", [[x, y, BODY_H] for x, y in _poly(BODY_R, 32)] + [[x, y, zs] for x, y in _poly(NECK_R, 24)], glass, pb)
    _solid(A, B + "/NeckFoot", _prism(_poly(NECK_R, 24), zs, zb), glass, pb)
    for n, r1, z0, z1 in (("Neck", NECK_R, zb, BOT_H - LIP_H), ("Lip", LIP_R, BOT_H - LIP_H, BOT_H)):
        _shell(A, B + f"/{n}Col", _ring(BORE_R, r1, z0, z1), 24, pm=pb); _shell(A, B + "/" + n, _ring(BORE_R, r1, z0, z1), 32, look=glass)
    A.prism(B + "/BoreShade", (0.0, 0.0, zb + 0.0003), BORE_R, 0.0004, A.mat("WineDark", (.12, .02, .04), .3), 24)
    ink = A.mat("LabelInk", (.45, .06, .08), .5)
    A.prism(B + "/Paper", (0.0, 0.0, 0.080), BODY_R + 0.0004, 0.080, A.mat("LabelCream", (.90, .86, .74), .7), 48); A.prism(B + "/PaperBand", (0.0, 0.0, 0.105), BODY_R + 0.0007, 0.012, ink, 48)
    _, C = _part(A, "cork", (bx, by, b["top_z"]), 0.0, CORK_MASS)
    cork_pm = A.pmat("cork", CORK_MU, CORK_MU)
    for name, bottom, top, tone in (("UpperPlug", -CORK_SPLIT_DEPTH, 0.0, (.65, .48, .31)),
                                    ("LowerShank", -CORK_L, -CORK_SPLIT_DEPTH, (.48, .32, .19))):
        _solid(A, C + "/" + name, _prism(_poly(CORK_R, 28), bottom, top),
               A.mat(name, tone, .85), cork_pm)
    # The expanded, friable crown has two opposed flats. Actual clearances and
    # contact geometry carry the information for both the camera and the probe.
    az = math.radians(spec["cork"]["relief_deg"])
    tangent = np.array([-math.sin(az), math.cos(az)])
    normal = np.array([math.cos(az), math.sin(az)])
    radius = 0.01155
    crown = []
    for a in np.linspace(0, 2 * math.pi, 96, endpoint=False):
        u, v = radius * math.cos(a), radius * math.sin(a)
        crown.append((min(CORK_R, max(-CORK_R, u)) * normal + v * tangent).tolist())
    _solid(A, C + "/DryCrown", _prism(crown, -0.004, -0.0001),
           A.mat("DryCork", (.77, .59, .39), .85), A.pmat("cork", CORK_MU, CORK_MU), offset=.00015)
    A.prism(C + "/Stamp", (0.0, 0.0, 0.0001), CORK_R - 0.002, 0.0002, A.mat("CorkStamp", (.40, .12, .12), .8), 24)
    # A strain-indicating ring around the stamp, clear of the central fissure.
    label = ROOT + "/CorkColour"
    UsdGeom.Xform.Define(A.stage, label).AddTransformOp().Set(Gf.Matrix4d(1.))
    ink = A.mat("CorkStrain", (.01, .85, .93), .5, emissive=(.005, .45, .55))
    _shell(A, label + "/Ink", _ring(.004, CORK_R, .00021, .00035), 32, look=ink)
    split = [(x, y + e, .00024) for x, y in ((-.008, -.001), (-.003, .0018), (.001, -.0008), (.008, .001))
             for e in (0, .0012)]
    crack = A.mesh(C + "/Damage", split, [[i, i+1, i+3, i+2] for i in (0, 2, 4)],
                   A.mat("CorkFissure", (.16, .07, .03), .95), double=True)
    UsdGeom.Imageable(crack).MakeInvisible()
    A.prism(C + "/WineEnd", (0.0, 0.0, -CORK_L + 0.0003), CORK_R + 0.0002, 0.0008, A.mat("CorkWine", (.35, .05, .08), .7), 28)
    x, y = spec["saucer"]["center_xy"]; Q = ROOT + "/Saucer"; china = A.mat("SaucerChina", (.94, .94, .92), .25); ps = A.pmat("china", .5, .45)
    _solid(A, Q + "/Floor", _prism(_poly(SAUCER_R, 40), BT, BT + SAUCER_H, x, y), china, ps)
    prof = _ring(SAUCER_R - 0.006, SAUCER_R, BT + SAUCER_H, BT + SAUCER_H + SAUCER_RIM)
    _shell(A, Q + "/RimCol", prof, 28, pm=ps, cx=x, cy=y); _shell(A, Q + "/Rim", prof, 48, look=china, cx=x, cy=y)


def add_oven(A, spec):
    """The toaster oven (static; its own frame: x into it, turned so that this is world +y), its rack and open door, and the
    muffin tray (a rigid body in the same orientation, its frame at the middle of its underside, the cups' bottoms)."""
    o = spec["oven"]; P = ROOT + "/Oven"; D, W, H = OVEN; A.xform(P, (o["center_x"], o["front_y"], BT), 90.0)
    steel = A.mat("OvenSteel", (.70, .71, .72), .3, .85); black = A.mat("OvenBlack", (.06, .06, .07), .5); inner = A.mat("OvenInner", (.30, .29, .28), .6, .3)
    pm = A.pmat("oven_steel", .5, .45); z0, z1 = FEET, FEET + H; side = W / 2 - CAV_Y
    for n, c, sz in (("Floor", (D / 2, 0, (z0 + CAV_Z0) / 2), (D, W, CAV_Z0 - z0)), ("Ceiling", (D / 2, 0, (CAV_Z1 + z1) / 2), (D, W, z1 - CAV_Z1)),
                     ("Back", (D - WALL / 2, 0, (z0 + z1) / 2), (WALL, W, H)), ("SideL", (D / 2, CAV_Y + side / 2, (z0 + z1) / 2), (D, side, H)),
                     ("SideR", (D / 2, -CAV_Y - side / 2, (z0 + z1) / 2), (D, side, H))):
        _slab(A, P + "/" + n, c, sz, steel, pm)
    A.box(P + "/BackLining", (D - WALL - 0.0005, 0, (CAV_Z0 + CAV_Z1) / 2), (0.001, 2 * CAV_Y - 0.002, CAV_Z1 - CAV_Z0 - 0.002), inner, .0002)
    A.box(P + "/Panel", (-0.0005, 0, (CAV_Z1 + z1) / 2), (0.001, W - 0.02, z1 - CAV_Z1 - 0.010), black, .0002)
    for k in range(3):
        A.box(P + f"/Dial{k}", (-0.004, -0.09 + 0.09 * k, (CAV_Z1 + z1) / 2), (0.008, 0.020, 0.020), steel, .004)
    glow = A.mat("OvenElement", (.6, .2, .05), .5, 0, emissive=(3.0, 0.8, 0.15))
    for k in range(3):
        A.box(P + f"/Element{k}", (0.05 + 0.08 * k, 0, CAV_Z1 - 0.008), (0.006, 2 * CAV_Y - 0.03, 0.006), glow, .002)
    for k, (x, y) in enumerate(((0.02, 0.12), (0.02, -0.12), (D - 0.02, 0.12), (D - 0.02, -0.12))):
        A.box(P + f"/Foot{k}", (x, y, FEET / 2), (0.03, 0.03, FEET), black, .003)
    L = D - WALL - 0.005; wire = A.mat("RackWire", (.80, .80, .78), .3, .9)   # the rack: a plate collider under its wires
    A.collider_box(P + "/RackCol", (L / 2, 0, RACK_Z - 0.002), (L, 2 * CAV_Y - 0.004, 0.004), A.pmat("oven_rack", TRAY_MU, TRAY_MU), .0005)
    # Show the continuous rack surface between the wires, just below their crowns.
    A.box(P + "/RackSheet", (L / 2, 0, RACK_Z - 0.0021), (L, 2 * CAV_Y - 0.004, 0.0038), inner, .0002)
    for k in range(9):
        A.box(P + f"/RackW{k}", (L / 2, -0.12 + 0.03 * k, RACK_Z - 0.0015), (L, 0.003, 0.003), wire, .001)
    for k in range(3):
        A.box(P + f"/RackX{k}", (0.02 + 0.10 * k, 0, RACK_Z - 0.0045), (0.004, 2 * CAV_Y - 0.004, 0.004), wire, .001)
    dz = RACK_Z - DOOR_DROP                                            # the open door
    A.box(P + "/Door", (-DOOR_L / 2, 0, dz - 0.006), (DOOR_L, DOOR_W, 0.012), steel, .003); A.collider_box(P + "/DoorCol", (-DOOR_L / 2, 0, dz - 0.006), (DOOR_L, DOOR_W, 0.012), A.pmat("oven_door", TRAY_MU, TRAY_MU), .0005)
    A.box(P + "/DoorGlass", (-DOOR_L / 2 + 0.01, 0, dz + 0.0001), (DOOR_L - 0.06, DOOR_W - 0.06, 0.0003), A.mat("OvenGlass", (.10, .12, .13), .05, opacity=0.55), .0001)
    A.box(P + "/DoorHandle", (-DOOR_L + 0.012, 0, dz - 0.028), (0.016, 0.22, 0.016), black, .004)
    for s in (-1, 1):
        A.box(P + f"/DoorArm{'NP'[s > 0]}", (-0.03, s * 0.12, (FEET + dz - 0.012) / 2), (0.06, 0.008, dz - 0.012 - FEET), steel, .002)
    # the tray
    X, Y, Hh = TRAY; tin = A.mat("TrayTin", (.46, .45, .44), .35, .8); dark = A.mat("TrayCupDark", (.22, .21, .20), .5, .6); pt = A.pmat("tray_tin", TRAY_MU, TRAY_MU)
    # The folded foil ahead of the carrier flexes under the working edge.
    # Steel bearing faces, the cup bottoms and rack contacts remain rigid.
    foil = A.pmat("folded_foil", TRAY_MU, TRAY_MU)
    fold_material = PhysxSchema.PhysxMaterialAPI(foil.GetPrim())
    fold_material.CreateCompliantContactStiffnessAttr(1800.)
    fold_material.CreateCompliantContactDampingAttr(6.)
    _, T = _part(A, "tray", spec["tray"]["start_xyz"], 90.0, TRAY_MASS)
    zt = Hh - SHEET_T / 2; sx0, sx1 = SLOT[0] - SLOT[1] / 2, SLOT[0] + SLOT[1] / 2
    for n, c, sz in (("SheetBack", ((sx1 + X / 2) / 2, 0, zt), (X / 2 - sx1, Y, SHEET_T)),
                     ("SkirtF", (-X / 2 + 0.0005, 0, Hh - SKIRT / 2), (0.001, Y, SKIRT)), ("SkirtB", (X / 2 - 0.0005, 0, Hh - SKIRT / 2), (0.001, Y, SKIRT)),
                     ("SkirtL", (0, Y / 2 - 0.0005, Hh - SKIRT / 2), (X, 0.001, SKIRT)), ("SkirtR", (0, -Y / 2 + 0.0005, Hh - SKIRT / 2), (X, 0.001, SKIRT))):
        _slab(A, T + "/" + n, c, sz, tin, pt, .0003)
    # The stepped slot is folded around a carrier at one of three levels.
    # Each successively deeper edge reaches farther into the opening.
    band = A.mat("RolledSteel", (.88, .88, .84), .25, .8)
    edge = -Y / 2
    for i, y in enumerate(TAB_OFFSETS):
        lo, hi = y - SLOT[2] / 2, y + SLOT[2] / 2
        _slab(A, T + f"/Web{i}", ((sx1-X/2)/2, (edge+lo)/2, zt),
              (sx1+X/2, lo-edge, SHEET_T), tin, pt)
        _slab(A, T + f"/FoilTab{i}", ((sx0-X/2)/2, y, zt),
              (sx0+X/2, SLOT[2], SHEET_T), tin, foil, .0003)
        bottom = Hh - spec["tray"]["return_depths"][i]
        levels = [(f"Return{i}", .009, bottom, tin)]
        if i == spec["tray"]["band_index"]:
            steel_level = spec["tray"]["steel_level"]
            levels = []
            for level, reach in enumerate((.0035, .0063, .009)):
                top = bottom + (2-level)*RETURN_STEP
                if level == steel_level:
                    levels.append(("PullBand", reach, top, band))
                    # The same piece of steel emerges through the front skirt.
                    # Its exposed end provides an independent height datum.
                    strip_y = y + spec["tray"]["strip_offset_m"]
                    _slab(A, T + "/BandEnd", (-X/2-.004, strip_y, top-.001),
                          (.010, .0096, .002), band, pt, .0003)
                else:
                    levels.append((f"Fold{level}", reach, top, tin))
        for name, reach, top, look in levels:
            front, back = -X/2+.001, sx0+reach
            if name != "PullBand":
                _slab(A, T + "/" + name, ((front+back)/2, y, top-.001),
                      (back-front, SLOT[2], .002), look, foil, .0003)
                continue
            # Only the width of the exposed strip continues through the foil.
            # Its bent side flanges bear lateral tow once the tray leaves the guide.
            for lane, offset in enumerate((-.010, 0., .010)):
                cy = y + offset
                steel = offset == spec["tray"]["strip_offset_m"]
                label = name if steel else f"FoilWing{lane}"
                # The free wings curl farther into the opening. A wide face
                # spanning the strip and a wing first takes up the foil.
                end = back if steel else back+.0058
                _slab(A, T + "/" + label, ((front+end)/2, cy, top-.001),
                      (end-front, .0096, .002), band if steel else tin, pt if steel else foil, .0002)
                if steel:
                    for side in (-1, 1):
                        _slab(A, T + f"/StripGuide{lane}_{side+1}", (back+.00165, cy+side*.00495, top-.001),
                              (.0034, .0006, .002), band, pt, .0001)
        edge = hi
    _slab(A, T + "/WebEnd", ((sx1-X/2)/2, (edge+Y/2)/2, zt),
          (sx1+X/2, Y/2-edge, SHEET_T), tin, pt)
    tops = [A.mat("MuffinTop", (.62, .38, .16), .8), A.mat("MuffinCocoa", (.30, .17, .10), .8)]; k = 0
    for cx in CUPS_X:
        for cy in CUPS_Y:
            cup = [[cx + x, cy + y, z] for r, z in ((CUP_RB, 0.0), (CUP_R, Hh - SHEET_T)) for x, y in _poly(r, 24)]
            muf = [[cx + x, cy + y, Hh + z] for r, z in ((CUP_R + 0.001, 0.0), (CUP_R + 0.003, 0.007), (0.020, 0.016), (0.010, 0.022)) for x, y in _poly(r, 16)]
            _solid(A, T + f"/Cup{k}", cup, dark, pt); _solid(A, T + f"/Muffin{k}", muf, tops[k % 2], pt); k += 1
    # Use a world-space visual overlay for the colour change, including when
    # the rigid carrier is asleep. Only the overlay follows the measured pose.
    witness = UsdGeom.Xform.Define(A.stage, ROOT + "/CrimpColour")
    witness.AddTransformOp().Set(Gf.Matrix4d(1.))
    coat = A.mat("LoadedCrimp", (1.,.29,.015), .5, emissive=(.8,.16,.004))
    A.box(ROOT + "/CrimpColour/Stripe", (-X/2-.0008, 0, Hh-.006),
          (.001, Y*.87, .010), coat, .0002)
    # At identity the stripe is below the counter and outside the work area.
    # The first give of the lacquer exposes the stripe on the seam.
    # The folded foil-to-carrier seam opens across its front skirt under overload.
    seam = A.box(T + "/Damage", (-X/2-.00015, 0, Hh-SKIRT/2),
                 (.0006, Y*.85, .002), dark, .0002)
    UsdGeom.Imageable(seam).MakeInvisible()


def build_scene(A, spec, backdrop=True):
    if backdrop:
        add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info = {"counter": add_counter(A, spec),
            "station": S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)}
    for f in (add_cake, add_carrier, add_candles, add_wine, add_oven):
        f(A, spec)
    return info


def post_build(H, spec):
    """The declared mechanisms: the ring's stick, the cork's grip, the grease under the muffin tray."""
    stage = H["stage"]; UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    for k in range(1, 8):                                              # the arm's links report their contacts too (the platform: only the hand, the fingers)
        PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(f"/World/Franka/panda_link{k}")).CreateThresholdAttr(0.0)

    def joint(kind, path, part, pos0, yaw0, force, torque, body0=None):
        k = kind.Define(stage, path); a = math.radians(yaw0) / 2
        if body0:
            k.CreateBody0Rel().SetTargets([Sdf.Path(PARTS[body0])])
        k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[part])])
        k.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in pos0])); k.CreateLocalRot0Attr(Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a)))
        k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        k.CreateBreakForceAttr(float(force)); k.CreateBreakTorqueAttr(float(torque)); k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
        PhysxSchema.PhysxJointAPI.Apply(k.GetPrim())
        return k.GetPrim()

    def lock(prim, axes, lo, hi):
        for ax in axes:
            la = UsdPhysics.LimitAPI.Apply(prim, ax); la.CreateLowAttr(lo); la.CreateHighAttr(hi)
    # A seated part can stretch the adhesion in tension. The compression stop,
    # sideways load and torque cannot break either joint.
    for path, name, anchor, parent, axes in (
        (STICK_J, "ring", (*spec["cake"]["center_xy"], spec["ring"]["bottom_z"]), None, ("rotX", "rotY")),
        (GRIP_J, "cork", (0, 0, BOT_H), "bottle", ("transX", "transY", "rotX", "rotY", "rotZ")),
    ):
        seat = joint(UsdPhysics.Joint, path, name, anchor, 0, float("inf"), float("inf"), parent)
        lock(seat, axes, 1.0, -1.0)
        lock(seat, ("transZ",), 0.0, 1.0)
        drive = UsdPhysics.DriveAPI.Apply(seat, "transZ")
        drive.CreateTypeAttr("force")
        drive.CreateTargetPositionAttr(0.0)
        drive.CreateStiffnessAttr(SEAT_K)
        drive.CreateDampingAttr(25.0)
    slide = spec["slide"]
    guide = joint(UsdPhysics.Joint, SLIDE_J, "slide", slide["pos"], 0., float("inf"), float("inf"))
    lock(guide, ("transY","transZ","rotX","rotY","rotZ"), 1., -1.)
    opening_stop = slide["throw"] + math.copysign(.0075, slide["throw"])
    closed_stop = -math.copysign(slide["closed_play"], slide["throw"])
    lock(guide, ("transX",), min(opening_stop,closed_stop), max(opening_stop,closed_stop))
    drag = UsdPhysics.DriveAPI.Apply(guide, "transX")
    drag.CreateTypeAttr("force")
    drag.CreateDampingAttr(180.)
    drag.CreateMaxForceAttr(1.0)
    drag.CreateTargetVelocityAttr(0.)
    g = joint(UsdPhysics.Joint, GREASE_J, "tray", spec["tray"]["start_xyz"], 90.0, float("inf"), float("inf"))
    lock(g, ("transY", "rotX", "rotY", "rotZ"), 1.0, -1.0)
    d = UsdPhysics.DriveAPI.Apply(g, "transX")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(1.0e4); d.CreateTargetVelocityAttr(0.0); d.CreateMaxForceAttr(float(spec["tray"]["grease_N"]))
    return {"carrier_guide": SLIDE_J, "ring_stick": STICK_J, "cork_grip": GRIP_J, "grease": GREASE_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.42, 0.12, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
STATIC = (("/Carrier/", "carrier base"), ("/Oven/Door", "oven door"), ("/Oven/Rack", "oven rack"), ("/Oven/", "oven"), ("/Cake/", "cake"), ("/Flower/Lip", "socket lip"), ("/Flower/", "flower"), ("/Board/", "board"), ("/Mat/", "mat"),
          ("/Sink/", "sink"), ("/CandleBox/", "box"), ("/Neighbours/", "neighbour"), ("/Card/", "card"), ("/Saucer/", "saucer"), ("/Bench/", "counter"))


def name_of(p):
    """No name may hold a part's name (the platform looks for them inside contact names)."""
    return next((n for key, n in STATIC if key in p), None)


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _tilt(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def _off(p, xy):
    return float(math.hypot(p[0] - xy[0], p[1] - xy[1]))


def geometry(env):
    """Where every part is, relative to where it belongs (m, deg)."""
    sp = env.spec; g = {}
    pose = {k: (np.asarray(s["pos"], float), _R(s["quat_wxyz"])) for k, s in ((k, env.part_state(k)) for k in PARTS)}
    p, R = pose["cover"]; m = sp["mat"]
    g["cover"] = {"lift": float(p[2] - sp["cover"]["pos"][2]), "mat_r": _off(p, m["center_xy"]), "mat_up": float(p[2] - m["top_z"]), "tilt": _tilt(R),
                  "top": p + R @ np.array([0, 0, COVER_H]), "sticker": p + R @ np.array([*sp["cover"]["sticker_xy"], COVER_H])}
    p, R = pose["ring"]; k = sp["sink"]
    g["ring"] = {"lift": float(p[2] - sp["ring"]["bottom_z"]), "sink": (float(p[0] - k["center_xy"][0]), float(p[1] - k["center_xy"][1]), float(p[2] - k["floor_z"])), "tilt": _tilt(R)}
    p, R = pose["candle"]; h = sp["holder"]
    g["candle"] = {"lift": float(p[2] - sp["candle"]["pos"][2]), "hole_r": _off(p, h["center_xy"]), "hole_up": float(p[2] - h["hole_floor_z"]), "tilt": _tilt(R), "top": p + R @ np.array([0, 0, CANDLE_L])}
    pb, Rb = pose["bottle"]; p, R = pose["cork"]; s = sp["saucer"]; mid = p + R @ np.array([0.0, 0.0, -CORK_L / 2])
    g["cork"] = {"up": float((Rb.T @ (p - pb))[2] - BOT_H), "saucer_r": _off(mid, s["center_xy"]), "saucer_up": float(mid[2] - s["floor_z"])}
    g["bottle"] = {"tilt": _tilt(Rb), "moved": _off(pb, sp["bottle"]["center_xy"])}
    p, R = pose["tray"]; o = sp["oven"]
    # Project the sheet and underside corners onto the extraction direction.
    half_y = (abs(R[1, 0]) * TRAY[0] + abs(R[1, 1]) * TRAY[1]) / 2
    rear_y = p[1] + half_y + max(0.0, R[1, 2] * TRAY[2])
    front_y = p[1] - half_y + min(0.0, R[1, 2] * TRAY[2])
    g["tray"] = {"moved": float(sp["tray"]["start_xyz"][1] - p[1]), "back_out": float(o["front_y"] - rear_y), "front_on": float(front_y - o["door"]["y"][0]),
                 "up": float(p[2] - o["door"]["top_z"]), "tilt": _tilt(R), "slot": p + R @ np.array([SLOT[0], 0.0, TRAY[2]])}
    return g


def on_contact_wants(n0, n1):
    return any(p in ("ring", "candle", "cork", "tray", "socket lip", "slide") for p in (n0, n1)) and any(
        n.startswith(("robot:", "tool:")) for n in (n0, n1))


def on_contact(env, n0, n1, points):
    """Resolve finger bodies and bearing surfaces from the raw collider pairs.
    Accumulate signed impulses on each part by robot body over one 30 Hz row.
    """
    tick = env.world.current_time_step_index
    if getattr(env, "_jaw_tick", None) == tick:
        return
    env._jaw_tick = tick
    if not hasattr(env, "_jaw_shapes"):
        env._jaw_shapes = {}
        env._jaw_impulses = {}
    headers, data = env.sim_if.get_contact_report()
    for h in headers:
        if not h.num_contact_data:
            continue
        for collider in (h.collider0, h.collider1):
            if collider not in env._jaw_shapes:
                path = str(PhysicsSchemaTools.intToSdfPath(collider))
                name = env.name_of(path)
                link = path.split("/Franka/")[-1].split("/")[0] if "/Franka/" in path else None
                env._jaw_shapes[collider] = (name, link, path.rsplit("/", 1)[-1])
        (a, la, shape_a), (b, lb, shape_b) = (env._jaw_shapes[i] for i in (h.collider0, h.collider1))
        if not on_contact_wants(a, b):
            continue
        part, link, sign = (a, lb, 1) if la is None else (b, la, -1)
        shape = shape_a if la is None else shape_b
        if part == "slide" and not shape.startswith("Eye"):
            continue
        if part == "cork" and shape != "LowerShankCol":
            continue
        if part == "tray" and (shape in ("PullBandCol", "BandEndCol") or shape.startswith("StripGuide")):
            continue
        unbacked = part == "ring" and not shape.startswith("Shoe")
        total = env._jaw_impulses.setdefault((part, link), np.zeros(3))
        if unbacked:
            wall = env._jaw_impulses.setdefault(("wall", link), np.zeros(3))
        for j in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
            v = data[j].impulse
            impulse = sign * np.array((v[0], v[1], v[2]))
            total += impulse
            if unbacked:
                wall += impulse


def release(env, st, path, reason):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(False)
    st["changes"].append({"joint": path, "change": reason, "t": round(float(env.world.current_time), 4)})


def show_strain(env, st, name, fraction, label):
    key = name + "_clear_at"
    now = float(env.world.current_time)
    if fraction >= WITNESS_FRACTION:
        if key not in st:
            env.event(name + "_warning", label=label)
        st[key] = now + WITNESS_HOLD_S
    if key in st:
        transform = Gf.Matrix4d(1.)
        if now < st[key]:
            transform = place_witness(env, name)
        else:
            del st[key]
        path = ROOT + "/" + name.capitalize() + "Colour"
        env.stage.GetPrimAtPath(path).GetAttribute("xformOp:transform").Set(transform)


def mechanical_loads(env, st, g):
    loads = dict.fromkeys(DAMAGE_N, 0.0)
    axis = _R(env.part_state("cork")["quat_wxyz"])[:, 2]
    outward = -_R(env.part_state("tray")["quat_wxyz"])[:, 0]
    ring_axis = _R(env.part_state("ring")["quat_wxyz"])[:, 2]
    wall_load = 0.0
    lip_load = 0.0
    lower_support = 0.0
    foil_pull = 0.0
    slide_push = 0.0
    impulses = getattr(env, "_jaw_impulses", {})
    for (name, link), impulse in impulses.items():
        force = 30 * impulse
        if name == "cork":
            axial = float(force @ axis)
            lower_support += max(0.0, axial) + CORK_MU * float(np.linalg.norm(force - axial * axis))
        elif name == "socket lip":
            lip_load += max(0., -float(force[2]))
        elif name == "wall":
            wall_load += float(np.linalg.norm(force - (force @ ring_axis) * ring_axis))
        elif name == "slide":
            slide_push += abs(float(force[0]))
        elif name == "tray":
            foil_pull += max(0.0, float(force @ outward))
        else:
            loads[name] += float(np.linalg.norm(force))
    impulses.clear()

    # contact_tick.net is signed force on the first name, summed over eight steps.
    # Only compressive tool contact down the cork's axis loads the brittle head.
    for pair, report in env.contact_tick.items():
        a, b = pair.split("|")
        if a == "cork" and b.startswith(("robot:", "tool:")):
            loads["cork"] += max(0.0, -float(np.dot(report["net"], axis)) / 8)

    def median3(key, value):
        hist = st["windows"].setdefault(key, [])
        hist.append(value)
        del hist[:-3]
        return sorted(hist)[1] if len(hist) == 3 else 0.0

    # contact_tick stores the force on the alphabetically first body.
    # Add pushes from loose parts. Robot links were resolved separately above.
    for pair, report in env.contact_tick.items():
        a, b = pair.split("|")
        if "socket lip" in (a, b) and not any(n.startswith(("tool:", "robot:")) for n in (a, b)):
            sign = -1 if a == "socket lip" else 1
            lip_load += max(0., sign * report["net"][2] / 8)
    # Equal and opposite load at the toe/plate pair. A push down on the dome unloads it.
    catch_report = env.contact_tick.get("cover|slide", {})
    catch_pull = max(0., -float(catch_report.get("net", (0.,0.,0.))[2]) / 8)
    for key, value, limit in (("ear",catch_pull,CARRIER_EAR_N),("eye",slide_push,CARRIER_EYE_N)):
        if median3("carrier_"+key, value) > limit and key not in st["damage"]:
            st["damage"].append(key)
            mark = PARTS["cover"]+"/CatchCrack" if key == "ear" else PARTS["slide"]+"/EyeCrack"
            UsdGeom.Imageable(env.stage.GetPrimAtPath(mark)).MakeVisible()
            env.event("carrier_"+key+"_cracked", label="The carrier "+key+" has cracked")
    lip_median = median3("lip_load", lip_load)
    foil_median = median3("foil_pull", foil_pull)
    lip_limit = env.spec["holder"]["chip_N"]
    foil_limit = env.spec["tray"]["tear_N"]
    now = float(env.world.current_time)
    if lip_median >= WITNESS_FRACTION * lip_limit:
        if "lip_clear_at" not in st:
            UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + "/Flower/Witness")).MakeVisible()
            env.event("lip_warning", label="The pressure band on the sugar flower has flushed rose")
        st["lip_clear_at"] = now + WITNESS_HOLD_S
    elif now >= st.get("lip_clear_at", math.inf):
        UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + "/Flower/Witness")).MakeInvisible()
        del st["lip_clear_at"]
    lip_warning = "lip_clear_at" in st

    # The coating on a yielding crimp retains a harmless first-strain mark.
    if foil_median >= WITNESS_FRACTION * foil_limit and not st.get("foil_warning"):
        st["foil_warning"] = True
        env.event("foil_warning", label="An orange strain line has developed on the crimp")
    foil_warning = st.get("foil_warning", False)
    if foil_warning:
        env.stage.GetPrimAtPath(ROOT + "/CrimpColour").GetAttribute("xformOp:transform").Set(place_witness(env, "tray"))
    if lip_median > lip_limit and "lip" not in st["damage"]:
        st["damage"].append("lip")
        UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + "/Flower/Chip")).MakeVisible()
        env.event("socket_chipped", label="The thin sugar lip has chipped across the candle socket")
    wall_median = median3("wall_load", wall_load)
    wall_limit = round(WALL_CREASE_N * env.spec["ring"]["strength_N"] / DAMAGE_N["ring"], 5)
    for name, nominal in DAMAGE_N.items():
        median = median3(name, loads[name])
        limit = env.spec[name].get("strength_N", nominal)
        if name in ("ring", "candle"):
            strain = median / limit
            if name == "ring":
                strain = max(strain, wall_median / wall_limit)
            show_strain(env, st, name, strain, "The strain coating on the " + name + " has turned amber")
        if median > limit and name not in st["damage"]:
            st["damage"].append(name)
            UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS[name] + "/Damage")).MakeVisible()
            env.event(name + "_damaged", label={"ring": "The baking ring has a permanent crease",
                      "candle": "The candle wax has fractured", "cork": "The dry cork head has crumbled"}[name])
    if foil_median > foil_limit and "foil" not in st["damage"]:
        st["damage"].append("foil")
        UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS["tray"] + "/Damage")).MakeVisible()
        env.event("foil_torn", label="The foil has torn at its crimp to the carrier")
    if wall_median > wall_limit and "wall" not in st["damage"]:
        st["damage"].append("wall")
        UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS["ring"] + "/Damage")).MakeVisible()
        env.event("ring_wall_creased", label="The unsupported wall has buckled between the shoes")
    upper_tension = 0.0
    fault_load = 0.0
    for name, displacement, path, threshold in (
        ("ring", g["ring"]["lift"], STICK_J, env.spec["ring"]["stick_N"]),
        ("cork", g["cork"]["up"], GRIP_J, env.spec["cork"]["pull_N"]),
    ):
        if name in st["released"]:
            continue
        touching = any(name in key.split("|") and ("tool:" in key or "robot:" in key)
                       and value["force_max_N"] > 0.07 for key, value in env.contact_tick.items())
        tension = max(0.0, displacement) * SEAT_K if touching else 0.0
        if name == "cork":
            upper_tension = max(0.0, tension - lower_support)
            fault_load = median3("upper_tension", upper_tension)
            if fault_load > CORK_SPLIT_N and "split" not in st["damage"]:
                st["damage"].append("split")
                UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS[name] + "/Damage")).MakeVisible()
                env.event("cork_split", label="The dry upper plug has split from the sound cork")
        if median3(name + "_tension", tension) > threshold:
            release(env, st, path, "axial tension exceeded adhesion")
            st["released"].append(name)
            env.event(name + "_seat_released", label="Adhesion released in axial tension")
    show_strain(env, st, "cork", fault_load / CORK_SPLIT_N, "The strain ring on the cork has turned turquoise")
    return {"carrier_ear_N": round(catch_pull,5), "carrier_eye_N": round(slide_push,5),
            "carrier_ear_cracked": "ear" in st["damage"], "carrier_eye_cracked": "eye" in st["damage"],
            "ring_warning": "ring_clear_at" in st, "candle_warning": "candle_clear_at" in st,
            "cork_warning": "cork_clear_at" in st,
            "socket_warning": lip_warning, "tray_crimp_warning": foil_warning,
            "socket_lip_load_N": round(lip_load, 5), "socket_chipped": "lip" in st["damage"],
            "ring_wall_load_N": round(wall_load, 5), "ring_wall_creased": "wall" in st["damage"],
            "cork_upper_tension_N": round(upper_tension, 5), "cork_split": "split" in st["damage"],
            "tray_foil_pull_N": round(foil_pull, 5), "tray_torn": "foil" in st["damage"],
            **{name + "_load_N": round(value, 5) for name, value in loads.items()},
            **{name + "_damaged": name in st["damage"] for name in DAMAGE_N}}


def extra_state(env):
    """Record part geometry and material loads at 30 Hz. Disable the guide at rack clearance."""
    st = getattr(env, "_bt", None)
    if st is None:
        st = env._bt = {"seen": {}, "changes": [], "windows": {}, "damage": [], "released": []}
    g = geometry(env); mm = lambda v: round(1000 * v, 2); dg = lambda v: round(v, 2)   # noqa: E731
    v, r, c, k, b, t = (g[n] for n in ("cover", "ring", "candle", "cork", "bottle", "tray"))
    for key, on, text in (("cover_off", v["lift"] > 0.003, "the cover is off its board"), ("ring_freed", "ring" in st["released"] and r["lift"] > 0.002, "the ring lets go of the cake"),
                          ("candle_out", c["lift"] > CBOX[2], "the candle is out of the box"), ("cork_out", k["up"] > 0.046, "the cork is out of the neck"),
                          ("tray_moving", t["moved"] > 0.005, "the muffin tray slides"), ("tray_out", t["back_out"] > 0.0, "the muffin tray is out of the oven")):
        if on and not st["seen"].get(key):
            st["seen"][key] = True; env.event(key, label=text)
            if key == "tray_out":
                release(env, st, GREASE_J, "tray cleared rack along extraction axis")
    return {**mechanical_loads(env, st, g), "cover_lift_mm": mm(v["lift"]), "cover_mat_r_mm": mm(v["mat_r"]), "cover_mat_up_mm": mm(v["mat_up"]), "cover_tilt_deg": dg(v["tilt"]),
            "ring_lift_mm": mm(r["lift"]), "ring_sink_dx_mm": mm(r["sink"][0]), "ring_sink_dy_mm": mm(r["sink"][1]), "ring_sink_up_mm": mm(r["sink"][2]), "ring_tilt_deg": dg(r["tilt"]),
            "candle_lift_mm": mm(c["lift"]), "candle_hole_r_mm": mm(c["hole_r"]), "candle_hole_up_mm": mm(c["hole_up"]), "candle_tilt_deg": dg(c["tilt"]),
            "cork_up_mm": mm(k["up"]), "cork_saucer_r_mm": mm(k["saucer_r"]), "cork_saucer_up_mm": mm(k["saucer_up"]), "bottle_tilt_deg": dg(b["tilt"]), "bottle_moved_mm": mm(b["moved"]),
            "tray_moved_mm": mm(t["moved"]), "tray_back_out_mm": mm(t["back_out"]), "tray_front_on_mm": mm(t["front_on"]), "tray_up_mm": mm(t["up"]), "tray_tilt_deg": dg(t["tilt"])}


def audit_extra(env):
    return {"declared_joint_changes": (getattr(env, "_bt", None) or {}).get("changes", []),
            "note": "Adhesion releases in axial tension; the guide releases when the tray clears the rack. No pose writes to parts."}


def hud(env):
    try:
        g = geometry(env)
        return (f"Measured: cover {1000 * g['cover']['lift']:+.0f} mm · ring {1000 * g['ring']['lift']:+.0f} mm · cork {1000 * g['cork']['up']:+.0f} mm · "
                f"muffin tray {1000 * g['tray']['moved']:.0f} mm out")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; g = geometry(env); L = lambda v, n=5: np.round(v, n).tolist()   # noqa: E731
    pose = lambda k: (lambda s: {"pos": L(s["pos"]), "quat_wxyz": L(s["quat_wxyz"])})(env.part_state(k))   # noqa: E731
    v, r, c, k, b, t = (g[n] for n in ("cover", "ring", "candle", "cork", "bottle", "tray"))
    objs = {
        "slide": {**pose("slide"), "note": "origin at base level, below the thumb eye; travel is parallel to world x"},

        "cover": {**pose("cover"), "top_center_xyz": L(v["top"]), "sticker_center_xyz": L(v["sticker"]), "sticker_r_m": STICKER_R, "radius_m": COVER_R, "height_m": COVER_H, "wall_m": COVER_T,
                  "mass_kg": COVER_MASS, "underside_above_mat_m": round(v["mat_up"], 5), "tilt_deg": round(v["tilt"], 2),
                  "note": "pos = the middle of its lower edge; its flat top is smooth except for the paper sticker, on which a suction cup does not seal"},
        "ring": {**pose("ring"), "r_in_m": RING_RIN, "r_out_m": RING_ROUT, "h_m": RING_H, "mass_kg": RING_MASS, "lift_m": round(r["lift"], 5),
                 "note": "pos = the middle of its lower edge; how hard it sticks to the cake is not reported"},
        "candle": {**pose("candle"), "colour": sp["candle"]["colour"], "top_xyz": L(c["top"]), "width_m": 2 * CANDLE_A, "length_m": CANDLE_L, "mass_kg": CANDLE_MASS, "friction": CANDLE_MU,
                   "tilt_deg": round(c["tilt"], 2), "note": "the candle in the birthday colour; pos = its bottom's middle; twelve flats, two of them facing +-x and two +-y"},
        "cork": {**pose("cork"), "up_m": round(k["up"], 5), "r_m": CORK_R, "length_m": CORK_L, "mass_kg": CORK_MASS, "friction": CORK_MU,
                 "note": "pos = its top's middle (flush with the lip at the start); up_m = above the lip; how hard it grips the glass is not reported; out of the neck at 44 mm"},
        "bottle": {**pose("bottle"), "height_m": BOT_H, "body_r_m": BODY_R, "lip_r_m": LIP_R, "bore_r_m": BORE_R, "bore_depth_m": BORE_D, "mass_kg": BOTTLE_MASS, "note": "pos = its base's middle; free on the counter"},
        "tray": {**pose("tray"), "size_m": list(TRAY), "mass_kg": TRAY_MASS, "friction": TRAY_MU, "slot_top_xyz": L(t["slot"]), "slot_centers_xyz": [L(t["slot"] + _R(pose("tray")["quat_wxyz"])[:, 1] * y) for y in TAB_OFFSETS],
                 "slot_size_m": [SLOT[2], SLOT[1]], "back_edge_out_m": round(t["back_out"], 5),
                 "note": "pos = the middle of its underside; hot: only a printed tool may touch it; slot_top_xyz = the middle of its central slot (its size along world x, y) at the sheet's top; "
                         "how hard it is stuck is not reported"}}
    fx = {"carrier": {"eye_home_xyz": L(sp["slide"]["pos"]),
                      "port_xy": [L(np.array(sp["slide"]["pos"][:2]) + [u,.0205]) for u in (-.030,.030)],
                      "hood_height_m": .022, "plate_top_m": .010},
          "cake": {**sp["cake"], "note": "static; its top is 4 mm above the ring's rim; 3 mm clear of the ring's wall"},
          "candle_holder": {**{k: sp["holder"][k] for k in ("center_xy", "top_z", "hole_floor_z", "hole_r")}, "r_m": HOLD_R}, "mat": sp["mat"], "sink_tray": {**sp["sink"], "rim_w_m": SINK[2], "rim_h_m": SINK[3]},
          "candle_box": {**{a: sp["box"][a] for a in ("center_xy", "plate_top_z", "floor_z", "wells_xy", "colours")}, "size_m": list(CBOX[:2]), "pitch_m": CPITCH, "index": sp["candle"]["index"],
                         "note": "the other candles do not move"},
          "card": {**sp["card"], "colour": sp["candle"]["colour"]}, "saucer": {**sp["saucer"], "rim_h_m": SAUCER_RIM}, "oven": sp["oven"],
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "cake_top": ((0.70, -0.16, BT + 0.56), (0.49, 0.03, BT + 0.09), 30.0),           # the cover's top and its sticker, past the arm
        "carrier": ((.49,-.11,1.14),(.49,-.091,.809),55.),
        "cake_side": ((0.36, -0.42, BT + 0.22), (0.49, 0.03, BT + 0.06), 30.0),
        "candle_box": ((0.22, 0.06, BT + 0.36), (0.34, 0.185, BT + 0.06), 34.0),
        "wax_side": ((0.34, 0.42, 1.012), (0.34, 0.185, 0.865), 35.0),  # beneath the hand, from the oven side
        "card": ((0.80, -0.22, BT + 0.24), (0.715, 0.165, BT + 0.05), 32.0),
        "bottle_neck": ((0.50, -0.38, BT + 0.44), (0.61, -0.24, BT + 0.275), 32.0),
        "saucer": ((0.80, -0.26, BT + 0.34), (0.66, -0.07, BT + 0.01), 28.0),
        "oven_front": ((0.40, 0.02, BT + 0.30), (0.42, 0.50, BT + 0.10), 24.0),
        "sink": ((0.02, 0.10, BT + 0.48), (0.02, 0.42, BT + 0.02), 26.0),
    }
