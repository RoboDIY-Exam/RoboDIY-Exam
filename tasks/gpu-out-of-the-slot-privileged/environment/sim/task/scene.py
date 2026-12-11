"""Scene module of the RoboDIY Exam task gpu-out-of-the-slot.

Take the graphics card out of its slot and lay it on the anti-static mat.

An electronics service bench in a maintenance bay, two arms (right arm /World/Franka at y = -0.32, left arm
/World/Franka2 at y = +0.32, both facing +x; each with its own tool station). An opened PC lies on its side on the
bench, its motherboard up. In its first PCIe slot stands a graphics card (240 mm long, 112 mm tall, 36 mm thick with its
cooler, 0.8 kg; its bracket screw already out), its length along y with its bracket toward the left arm (+y), its
cooler toward the arms (-x). In the next slot, 7 mm from the card's back (+x), stands a capture card (110 mm long,
20 mm thick) over the slot's far end, where the slot's retention latch is: a tab in the 7 mm gap between the two cards,
15 mm above the board. The card is held in its slot
until the latch is pressed (at least 3 N), and only while it is pressed; then it pulls out once pulled harder than the
slot's grip (hidden: 12-20 N). Nothing 9 mm thick goes down the 7 mm gap: the stock fingertips cannot reach the latch,
and one arm cannot hold it and pull the card. An anti-static mat lies on the bench in front of the right arm.

Coordinates: metres, Z up; bench top z = 0.80, the arms' bases on riser plates at z = 0.812. Everything a tool or the
card can touch is a real PhysX collider (the bench, the PC's tray and board, the slots, the latch, the capture card,
the mat: static; the graphics card: a rigid body); the bay around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the slot's hold, a fixed joint world -> card whose break force
the runtime hook sets to the hidden grip while the latch is pressed (robot or tool contact on it of at least 3 N over
the last 1/30 s) and back to 1e4 N when it is let go, until the card has come loose (1.5 mm up).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "gpu-out-of-the-slot"
TITLE = "GPU out of the slot"
GOAL = "Take the graphics card out of its slot and lay it on the anti-static mat."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 83000
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · slot hold = declared joint released while the latch is pressed (its grip hidden)"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: how hard the slot grips the card."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.40, -0.65, 1.40), (0.45, -0.05, 0.90), 28.0)
PIP_OFF = (0.14, -0.10, 0.10)
PIP_FOCAL = 40.0
PARTS = {"card": ROOT + "/GPU"}
SEALABLE = {"card": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HOLD_J = ROOT + "/Mech/SlotHold"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

TRAY_H = 0.022                                # the PC's tray and board: their top above the bench
BOARD = (0.33, 0.27)                          # the tray's footprint (along the card, across it)
CARD_L, CARD_H, PCB_T = 0.240, 0.112, 0.0016  # the card: length (x), height above its finger tab's bottom, board thickness
SHROUD = (0.233, 0.034, 0.016, 0.110)         # its cooler shroud: length, thickness (on -y), bottom z, top z
TAB = (0.006, 0.091, 0.010)                   # its gold-finger tab: from x, to x (from the bracket end), height
SLOT = (0.004, 0.093, 0.011, 0.003)           # the slot: from x, to x (from the bracket end), height, floor
GAP = 0.007                                   # the gap between the card's back and the capture card
CAP = (0.110, 0.020, 0.012, 0.112)            # the capture card: length (from the bracket end), thickness, bottom z, top z
LATCH = (0.093, 0.099, 0.0004, 0.0054, 0.015) # the latch: from x, to x (from the bracket end), from y, to y (beyond the card's back), top z
CARD_MASS, CARD_MU = 0.80, 0.5
PRESS_N, LOOSE_UP = 3.0, 0.0015
LOCK_N = 1.0e4
GRIP = (12.0, 20.0)                           # the slot's grip once the latch is pressed (N; hidden)
MAT = (0.32, 0.30, 0.003)                     # the anti-static mat
CARD_YAW = -90.0                              # the card's frame (x along its length, from its bracket; y toward its back) in the world
TRAY_OFS = (0.01, 0.02)                       # the tray's middle in the card's frame


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    gx, gy = 0.50 + j(0.012), 0.0 + j(0.012)
    mx, my = 0.42 + j(0.010), -0.36 + j(0.010)
    grip = float(rng.uniform(*GRIP))                                   # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    bz = BT + TRAY_H; L2 = CARD_L / 2; bk = PCB_T / 2                    # the card: its length along -y from its bracket
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, -0.32, BT + 0.012],
        "clear_top_z": bz + CARD_H + 0.10,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "pc": {"board_top_z": round(bz, 5), "tray_center_xy": r5([gx + TRAY_OFS[1], gy - TRAY_OFS[0]]), "tray_xy": [BOARD[1], BOARD[0]]},
        "card": {"center_xy": r5([gx, gy]), "bracket_y": round(gy + L2, 5), "seat_z": round(bz + SLOT[3], 5), "yaw_deg": CARD_YAW,
                 "length": CARD_L, "height": CARD_H, "thickness": PCB_T + SHROUD[1], "mass": CARD_MASS, "grip_N": round(grip, 3)},
        "latch": {"x": r5([gx + bk + LATCH[2], gx + bk + LATCH[3]]), "y": r5([gy + L2 - LATCH[1], gy + L2 - LATCH[0]]),
                  "top_z": round(bz + LATCH[4], 5), "press_N": PRESS_N},
        "capture": {"x": r5([gx + bk + GAP, gx + bk + GAP + CAP[1]]), "y": r5([gy + L2 - CAP[0], gy + L2]),
                    "z": r5([bz + CAP[2], bz + CAP[3]])},
        "mat": {"center_xy": r5([mx, my]), "size": list(MAT), "top_z": round(BT + MAT[2], 5)},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["card.grip_N (how hard the slot grips the card once the latch is pressed)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.40, 0.95], "y": [-1.10, 1.10], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    saved_root = S.ROOT
    try:   # second station (left arm): same builder under its own prim path
        S.ROOT = ROOT + "/Left"
        info["station_left"] = S.add_station(A, {"station": spec["station_left"]})
    finally:
        S.ROOT = saved_root
    info["task"] = add_task(A, spec)
    return info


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
    """ESD service bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a grey-green ESD mat
    on an aluminium-profile frame, a lower shelf, a parts drawer cabinet at its far corner (visual), the arms on riser
    plates."""
    P = ROOT + "/Bench"
    alu = A.mat("AluProfile", (.62, .64, .66), .32, .9); esd = A.mat("ESDMat", (.085, .13, .125), .9)
    edge = A.mat("WorktopEdge", (.16, .16, .17), .6)
    x0, x1, y0, y1 = -0.34, 0.80, -0.78, 0.78
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.017), (W, D, 0.03), edge, .003, .5)
    A.box(P + "/ESDMat", (cx, cy, BT - 0.001), (W - 0.04, D - 0.04, 0.002), esd, .0008, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.016), (W, D, 0.032), A.pmat("esd_mat", .6, .5))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .03, x1 - .03]:
        for y in [y0 + .03, 0.0, y1 - .03]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.032) / 2), (0.045, 0.045, BT - 0.032), alu, .004)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), A.mat("ShelfGray", (.42, .44, .45), .7), .002)
    for nm_, by in (("RiserR", -0.32), ("RiserL", 0.32)):
        A.box(P + "/" + nm_, (0.0, by, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    C = P + "/Drawers"; dx, dy = 0.66, 0.62
    A.box(C + "/Body", (dx, dy, BT + 0.09), (0.18, 0.22, 0.18), A.mat("DrawerGrey", (.55, .57, .58), .5, .3), .004)
    for k in range(4):
        A.box(C + f"/Front{k}", (dx - 0.091, dy, BT + 0.025 + 0.043 * k), (0.002, 0.20, 0.036), A.mat("DrawerBlue", (.10, .28, .55), .5), .002)
    return {"bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- the task parts
def _circle(n, r, z, x=0.0, y=0.0):
    return [[x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n), z] for k in range(n)]


def _ring(A, P, x, y, ri, ro, z0, z1, pm, n=24, mat=None):
    half = math.pi / n
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c_, s_ = math.cos(a + da), math.sin(a + da)
            for rr in (ri / math.cos(half), ro / math.cos(half)):
                for z in (z0, z1):
                    pts.append([x + rr * c_, y + rr * s_, z])
        h = A.hull(f"{P}/Seg{k:02d}", pts, mat); A.make_collider(h, pm, .0004)
        if mat is None:
            UsdGeom.Imageable(h).MakeInvisible()


def add_task(A, spec):
    """The PC (its tray and board: one static block; the two PCIe slots as static walls round their grooves; components,
    visual), the latch (static), the capture card in its slot (static, down to the board), the graphics card (a rigid body, origin = its middle along
    its length, at the height of its gold-finger tab's bottom edge, in the plane of its board: the tab, the board, the
    cooler shroud, the bracket; fans, visual), the mat (static)."""
    pc = spec["pc"]; bz = pc["board_top_z"]
    c = spec["card"]; gx, gy = c["center_xy"]; L2 = CARD_L / 2

    def W(lx, ly, z):                         # the card's frame (its middle; x along it from the bracket, y toward its back) -> world
        return (gx + ly, gy - lx, z)

    def SZ(sx, sy, sz):
        return (sy, sx, sz)
    steel = A.mat("CaseSteel", (.18, .19, .20), .45, .7); board = A.mat("BoardGreen", (.05, .26, .14), .5, .2)
    black = A.mat("SlotBlack", (.04, .04, .045), .45); pm = A.pmat("pc", .5, .45)
    P = ROOT + "/PC"; tl = TRAY_OFS
    A.box(P + "/Tray", W(tl[0], tl[1], BT + (TRAY_H - 0.002) / 2), SZ(BOARD[0], BOARD[1], TRAY_H - 0.002), steel, .003)
    A.box(P + "/Board", W(tl[0], tl[1], bz - 0.001), SZ(BOARD[0] - 0.02, BOARD[1] - 0.02, 0.002), board, .001)
    A.collider_box(P + "/TrayCol", W(tl[0], tl[1], BT + TRAY_H / 2), SZ(BOARD[0], BOARD[1], TRAY_H), pm, .0004)
    # the slots: two walls round a 2 mm groove and its floor (the GPU's); the capture card's (visual)
    x0, x1, sh, fl = -L2 + SLOT[0], -L2 + SLOT[1], SLOT[2], SLOT[3]
    for k, s_ in enumerate((-1, 1)):
        yc = s_ * (0.001 + 0.0015)
        A.box(P + f"/Slot1Wall{k}", W((x0 + x1) / 2, yc, bz + sh / 2), SZ(x1 - x0, 0.003, sh), black, .0005)
        A.collider_box(P + f"/Slot1Wall{k}Col", W((x0 + x1) / 2, yc, bz + sh / 2), SZ(x1 - x0, 0.003, sh), pm, .0003)
    A.collider_box(P + "/Slot1FloorCol", W((x0 + x1) / 2, 0.0, bz + fl / 2), SZ(x1 - x0, 0.002, fl), pm, .0003)
    cp = spec["capture"]; cy0 = PCB_T / 2 + GAP
    A.box(P + "/Slot2", W((x0 - L2 + CAP[0]) / 2, cy0 + CAP[1] / 2, bz + 0.006), SZ(-L2 + CAP[0] - x0, CAP[1], 0.012), black, .0005)
    for k in range(3):                                                  # more slots and the board's furniture (visual)
        A.box(P + f"/SlotX{k}", W((x0 + x1) / 2, 0.06 + 0.02 * k, bz + 0.004), SZ(x1 - x0 - 0.02, 0.006, 0.008), black, .0005)
    A.box(P + "/CPUCooler", W(tl[0] - 0.02, -0.10, bz + 0.035), SZ(0.08, 0.06, 0.07), A.mat("CoolerAlu", (.70, .71, .72), .35, .8), .004)
    for k in range(4):
        A.box(P + f"/RAM{k}", W(tl[0] + 0.08, -0.12 + 0.008 * k, bz + 0.016), SZ(0.13, 0.004, 0.032), A.mat(f"RAM{k % 2}", (.12, .12, .14) if k % 2 else (.65, .1, .1), .5), .0008)
    A.box(P + "/Chipset", W(tl[0] + 0.05, 0.08, bz + 0.004), SZ(0.04, 0.04, 0.008), A.mat("ChipsetHS", (.25, .26, .28), .4, .6), .002)
    # the latch (static): a white tab in the gap at the slot's far end
    lt = spec["latch"]
    lc = ((lt["x"][0] + lt["x"][1]) / 2, (lt["y"][0] + lt["y"][1]) / 2, (bz + 0.004 + lt["top_z"]) / 2)
    ls = (lt["x"][1] - lt["x"][0], lt["y"][1] - lt["y"][0], lt["top_z"] - bz - 0.004)
    A.box(P + "/Latch", lc, ls, A.mat("LatchWhite", (.90, .90, .88), .5), .0005)
    A.collider_box(P + "/LatchCol", lc, ls, A.pmat("latch", .5, .45), .0003)
    # the capture card (static)
    cc = ((cp["x"][0] + cp["x"][1]) / 2, (cp["y"][0] + cp["y"][1]) / 2, (cp["z"][0] + cp["z"][1]) / 2)
    cs = (cp["x"][1] - cp["x"][0], cp["y"][1] - cp["y"][0], cp["z"][1] - cp["z"][0])
    A.box(P + "/Capture", cc, cs, A.mat("CaptureBlue", (.08, .18, .40), .45, .3), .002)
    ccol = (cc[0], cc[1], (bz + cp["z"][1]) / 2); csz = (cs[0], cs[1], cp["z"][1] - bz)     # the card in its slot: down to the board
    A.collider_box(P + "/CaptureCol", ccol, csz, pm, .0004)
    A.box(P + "/CaptureBracket", W(-L2 - 0.0005, cy0 + CAP[1] / 2, cp["z"][0] + 0.06), SZ(0.001, 0.02, 0.12), A.mat("BracketSteel", (.72, .73, .74), .3, .9), .0002)
    # the graphics card (its parts in its own frame)
    G = PARTS["card"]; z0 = c["seat_z"]
    S._rigid(A, G, (gx, gy, z0), CARD_YAW, CARD_MASS)
    pcb = A.mat("GPUBoard", (.06, .07, .08), .5, .2); shroud = A.mat("GPUShroud", (.10, .10, .11), .4, .4)
    accent = A.mat("GPUAccent", (.75, .12, .10), .4, .3); pg = A.pmat("gpu", CARD_MU, CARD_MU)
    pieces = [("Tab", (-L2 + (TAB[0] + TAB[1]) / 2, 0.0, TAB[2] / 2), (TAB[1] - TAB[0], PCB_T, TAB[2]), A.mat("GoldFingers", (.85, .65, .25), .3, .9)),
              ("Board", (0.0, 0.0, (TAB[2] + CARD_H) / 2), (CARD_L, PCB_T, CARD_H - TAB[2]), pcb),
              ("Shroud", (-L2 + 0.004 + SHROUD[0] / 2, -PCB_T / 2 - SHROUD[1] / 2, (SHROUD[2] + SHROUD[3]) / 2),
               (SHROUD[0], SHROUD[1], SHROUD[3] - SHROUD[2]), shroud),
              ("Bracket", (-L2 - 0.0005, -0.009, 0.060), (0.001, 0.022, 0.120), A.mat("BracketSteel2", (.72, .73, .74), .3, .9))]
    for n_, cen, sz, m_ in pieces:
        A.box(G + "/" + n_, cen, sz, m_, .0008 if n_ == "Shroud" else .0002)
        A.collider_box(G + "/" + n_ + "Col", cen, sz, pg, .0004)
    yf = -PCB_T / 2 - SHROUD[1] - 0.0003
    for k, xf in enumerate((-0.055, 0.050)):                            # fans (visual)
        A.prism(G + f"/Fan{k}", (xf, yf, 0.063), 0.040, 0.0006, A.mat("FanBlack", (.03, .03, .03), .6), 40, axis="Y")
        A.prism(G + f"/Hub{k}", (xf, yf - 0.0005, 0.063), 0.014, 0.0008, accent, 24, axis="Y")
    A.box(G + "/Stripe", (0.0, -PCB_T / 2 - SHROUD[1] / 2, SHROUD[3] + 0.0003), (SHROUD[0] - 0.02, 0.004, 0.0006), accent, .0001)
    # the anti-static mat
    m = spec["mat"]; mx, my = m["center_xy"]
    A.box(ROOT + "/Mat/Top", (mx, my, BT + MAT[2] / 2), MAT, A.mat("MatPink", (.75, .38, .45), .9), .001)
    A.collider_box(ROOT + "/Mat/Col", (mx, my, BT + MAT[2] / 2), MAT, A.pmat("antistatic", .7, .6), .0004)
    return {"pc": P, "card": G, "mat": ROOT + "/Mat"}


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual); then the declared
    mechanism: the slot's hold, a fixed joint world -> card (break force 1e4 N; the runtime hook sets it to the hidden grip
    while the latch is pressed)."""
    from robodiy_sim import bimanual as BIM
    info = dict(BIM.add_second_arm(H, spec, None))
    stage = H["stage"]; c = spec["card"]; gx, gy = c["center_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, HOLD_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["card"])])
    h = math.radians(CARD_YAW) / 2
    k.CreateLocalPos0Attr(Gf.Vec3f(float(gx), float(gy), float(c["seat_z"]))); k.CreateLocalRot0Attr(Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h))))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    PhysxSchema.PhysxJointAPI.Apply(k.GetPrim())
    k.CreateBreakForceAttr(LOCK_N); k.CreateBreakTorqueAttr(LOCK_N)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    info.update({"slot_hold": HOLD_J})
    return info


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/PC/Latch" in p: return "latch"
    if "/PC/Capture" in p: return "capture_card"
    if "/PC" in p: return "pc"
    if "/Mat" in p: return "mat"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


COM_LOCAL = (0.0, -0.012, 0.060)              # about the card's middle (board and shroud)


def card_geom(spec, st):
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); m = spec["mat"]
    com = p + R @ np.array(COM_LOCAL)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    return {"p": p, "com": com, "tilt": tilt, "up": float(p[2] - spec["card"]["seat_z"]),
            "mat_dx": float(com[0] - m["center_xy"][0]), "mat_dy": float(com[1] - m["center_xy"][1]), "mat_up": float(com[2] - m["top_z"])}


def latch_force(env):
    """The robot's and its tools' contact force on the latch over the last 1/30 s (N)."""
    f = 0.0
    for k, v in (getattr(env, "contact_tick_prev", None) or {}).items():
        n = k.split("|")
        if "latch" in n and ("tool:" in k or "robot:" in k):
            f = max(f, float(v.get("force_max_N", 0.0)))
    return f


def extra_state(env):
    """30 Hz: card_up_mm (the card's tab above its seat), card_mat_dx_mm, card_mat_dy_mm (its middle from the mat's
    middle), card_mat_up_mm (its middle above the mat), card_tilt_deg, latch_N (the robot's push on the latch). The runtime
    hook sets the slot hold's break force to the hidden grip while the latch is pressed (>= 3 N) and back to 1e4 N when
    it is let go, until the card has come loose (1.5 mm up). Events: latch_pressed, card_loose, card_out (40 mm up)."""
    st = getattr(env, "_gp", None)
    if st is None:
        st = env._gp = {"pressed": False, "ever": False, "loose": False, "out": False, "changes": []}
    sp = env.spec; g = card_geom(sp, env.part_state("card")); f = latch_force(env); tnow = round(float(env.world.current_time), 4)
    if not st["loose"]:
        want = f >= PRESS_N
        if want != st["pressed"]:
            st["pressed"] = want
            UsdPhysics.Joint(env.stage.GetPrimAtPath(HOLD_J)).GetBreakForceAttr().Set(float(sp["card"]["grip_N"]) if want else LOCK_N)
            st["changes"].append({"joint": HOLD_J, "change": "breakForce -> %s" % ("the hidden grip (latch pressed)" if want else "1e4 N (latch let go)"), "t": tnow})
            if want and not st["ever"]:
                st["ever"] = True
                env.event("latch_pressed", label="the slot's latch is pressed")
        if g["up"] > LOOSE_UP:
            st["loose"] = True
            env.event("card_loose", label="the card is loose in its slot")
    if not st["out"] and g["up"] > 0.040:
        st["out"] = True
        env.event("card_out", label="the card is out of its slot")
    return {"card_up_mm": round(1000 * g["up"], 2), "card_mat_dx_mm": round(1000 * g["mat_dx"], 2), "card_mat_dy_mm": round(1000 * g["mat_dy"], 2),
            "card_mat_up_mm": round(1000 * g["mat_up"], 2), "card_tilt_deg": round(g["tilt"], 2), "latch_N": round(f, 2),
            "latch_pressed": bool(st["pressed"])}


def audit_extra(env):
    st = getattr(env, "_gp", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the slot's hold is a fixed joint world -> card whose break force the runtime hook sets to the hidden grip while the "
                    "robot or a tool pushes the latch with at least 3 N, and back to 1e4 N when it is let go, until the card has come loose. "
                    "No pose writes."}


def hud(env):
    try:
        g = card_geom(env.spec, env.part_state("card")); st = getattr(env, "_gp", None) or {}
        return f"Measured: card {1000 * g['up']:.0f} mm up · latch {'pressed' if st.get('pressed') else 'free'}"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    lt = env.spec["latch"]
    return np.array([float(np.mean(lt["x"])), float(np.mean(lt["y"])) - 0.03, env.spec["pc"]["board_top_z"] + 0.04])


def privileged_observation(env):
    sp = env.spec; c = sp["card"]; lt = sp["latch"]; cp = sp["capture"]; m = sp["mat"]
    cs = env.part_state("card"); g = card_geom(sp, cs); st = getattr(env, "_gp", None) or {}
    objs = {"card": {"pos": np.round(cs["pos"], 5).tolist(), "quat_wxyz": np.round(cs["quat_wxyz"], 5).tolist(), "up_m": round(g["up"], 5),
                     "length_m": CARD_L, "height_m": CARD_H, "board_m": PCB_T, "shroud_m": list(SHROUD), "mass_kg": CARD_MASS,
                     "friction": CARD_MU, "com_xyz": np.round(g["com"], 5).tolist(),
                     "note": "pos = its middle along its length, at the height of its gold-finger tab's bottom edge, in the plane of its board; "
                             "its length along y (its bracket at +y, toward the left arm), its back (+x) toward the capture card, "
                             "the cooler shroud on its -x side (toward the arms); held in the slot until the latch is pressed, "
                             "only while it is pressed; how hard the slot then grips it is not reported"},
            "latch": {"x_range": lt["x"], "y_range": lt["y"], "top_z": lt["top_z"], "pressed": bool(st.get("pressed", False)),
                      "note": "static; it releases the card while pushed with at least 3 N"}}
    fx = {"pc": {"board_top_z": sp["pc"]["board_top_z"], "tray_center_xy": sp["pc"]["tray_center_xy"], "tray_m": sp["pc"]["tray_xy"]},
          "capture_card": {"x_range": cp["x"], "y_range": cp["y"], "z_range": cp["z"]},
          "gap_m": GAP, "mat": {"center_xy": m["center_xy"], "size_m": list(MAT), "top_z": m["top_z"]},
          "worktop_z": BT,
          "arms": {"right": {"base_xyz": sp["arms"]["right"]["base"], "tool_station_center_xy": sp["station"]["center_xy"]},
                   "left": {"base_xyz": sp["arms"]["left"]["base"], "tool_station_center_xy": sp["station_left"]["center_xy"]}},
          "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers), on BOTH arms",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 26, "fingertip_thickness": 9, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector of each arm at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at each arm's tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 3 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The bay's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist cameras on the hands are
    added by the platform (wrist, wrist_left)."""
    bz = BT + TRAY_H
    return {
        "overview": MAIN_CAM,
        "pc_top": ((0.62, 0.05, bz + 0.45), (0.48, 0.0, bz + 0.05), 30.0),
        "gap": ((0.505, 0.42, bz + 0.13), (0.505, 0.0, bz + 0.03), 24.0),       # along the gap between the cards
        "mat": ((0.70, -0.55, BT + 0.35), (0.42, -0.36, BT + 0.02), 28.0),
    }
