"""Scene module of the RoboDIY Exam task swap-the-worn-keycap.

Pull the worn keycap off the keyboard into the bin, then press the new keycap on in its place, its legend the right way
round.

An electronics service cell in a warehouse bay (the ESD bench of the CPU task). On the bench lies a mechanical keyboard
(five rows of fifteen keys, 19.05 mm apart). One key in it is worn shiny: its keycap (18 mm square at its foot, 14 mm at
its top, 8 mm tall) sits on its switch among its neighbours, 1 mm from them at their feet and 5 mm at their tops, held
by the switch's stem (hidden: 2.5-4.5 N). Beside the keyboard a new keycap stands on a pad, and a small bin.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool or
a keycap can touch is a real PhysX collider (the bench, the keyboard's case, the worn key's switch and the eight keycaps
round it, the pad, the bin: static; the two keycaps: rigid bodies); the other keycaps and the bay are visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the stem's grip on the worn keycap, a fixed joint world ->
worn keycap at its pose, breakForce = the hidden hold, breakTorque = the hold x 12 mm; the click, a fixed joint world
-> new keycap at the seat (the worn keycap's pose), disabled at the start and enabled once by the runtime hook when the
new keycap sits on the switch between its neighbours (its middle within 1.6 mm of the seat's axis, its foot within
0.4 mm of the seat, turned at most 3 deg from the keyboard) and is pressed onto it harder than its hidden press-on
force (4-8 N) for 25 ms; enabled, the joint centres it on the seat (the stem's job).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "swap-the-worn-keycap"
TITLE = "Swap the worn keycap"
GOAL = "Pull the worn keycap off the keyboard into the bin, then press the new keycap on in its place, its legend the right way round."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 98000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · stem grip and click = declared joints (their forces hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the stem holds the worn keycap; the switch's click force."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.10, -0.72, 1.18), (0.50, -0.02, 0.82), 30.0)
PIP_OFF = (0.05, -0.08, 0.08)
PIP_FOCAL = 55.0
PARTS = {"old_cap": ROOT + "/OldCap", "new_cap": ROOT + "/NewCap"}
SEALABLE = {"old_cap": True, "new_cap": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
STEM_J = ROOT + "/Mech/StemGrip"
CLICK_J = ROOT + "/Mech/Click"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

PITCH = 0.01905                               # key pitch
ROWS, COLS = 5, 15
CAP_B, CAP_T, CAP_H = 0.0180, 0.0140, 0.0080  # a keycap: square at its foot, at its top, tall
CAP_MASS, CAP_MU = 0.005, 0.45
CASE = (0.112, 0.300, 0.018)                  # the keyboard's case: x, y, tall (the switches' plate on top)
SW = (0.0140, 0.0045)                         # a switch's housing: square, tall above the plate (the keycaps' feet sit on it)
PAD = (0.040, 0.040, 0.004)                   # the new keycap's pad
BIN = (0.070, 0.060, 0.045, 0.002)            # the bin: x, y, tall, wall
HOLD = (2.5, 4.5)                             # the stem's grip on the worn keycap (N; hidden)
CLICK = (4.0, 8.0)                            # the switch's click force (N; hidden)
PHYS_HZ = 240.0                               # physics steps per second
SEAT_TOL = {"off_m": 0.0016, "up_m": 0.0004, "yaw_deg": 3.0}


def _rot(deg, x, y):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return c * x - s * y, s * x + c * y


def key_xy(kb, r, c):
    """The middle of key (row r from the front, column c from the right arm's side) in world xy."""
    lx, ly = (2 - r) * PITCH * -1.0, (c - (COLS - 1) / 2) * PITCH
    dx, dy = _rot(kb["yaw_deg"], lx, ly)
    return kb["center_xy"][0] + dx, kb["center_xy"][1] + dy


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    kx, ky, kyaw = 0.52 + j(0.010), 0.02 + j(0.012), j(4.0)            # the keyboard
    row = int(rng.integers(1, 4)); col = int(rng.integers(5, 11))        # the worn key (never on the keyboard's edge)
    px, py, pyaw = 0.42 + j(0.010), -0.20 + j(0.010), kyaw + j(30.0)    # the new keycap's pad, how the keycap is turned on it
    bx, by = 0.62 + j(0.010), -0.20 + j(0.010)                           # the bin
    hold = float(rng.uniform(*HOLD)); click = float(rng.uniform(*CLICK))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    kb = {"center_xy": r5([kx, ky]), "yaw_deg": round(kyaw, 4), "case_top_z": round(BT + CASE[2], 5), "pitch": PITCH, "rows": ROWS, "cols": COLS}
    sx, sy = key_xy(kb, row, col); seat_z = BT + CASE[2] + SW[1]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": round(max(seat_z + CAP_H, BT + BIN[2]) + 0.10, 5),
        "keyboard": dict(kb, size=list(CASE), keycap_top_z=round(seat_z + CAP_H, 5)),
        "worn_key": {"row": row, "col": col, "seat_xy": r5([sx, sy]), "seat_z": round(seat_z, 5), "yaw_deg": round(kyaw, 4)},
        "old_cap": {"pos": r5([sx, sy, seat_z + CAP_H / 2]), "yaw_deg": round(kyaw, 4), "hold_N": round(hold, 3)},
        "pad": {"center_xy": r5([px, py]), "top_z": round(BT + PAD[2], 5)},
        "new_cap": {"pos": r5([px, py, BT + PAD[2] + CAP_H / 2]), "yaw_deg": round(pyaw, 4)},
        "click_N": round(click, 3),
        "bin": {"center_xy": r5([bx, by]), "size": list(BIN[:3]), "wall": BIN[3], "top_z": round(BT + BIN[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["old_cap.hold_N (how hard the switch's stem holds the worn keycap)", "click_N (how hard the new keycap must be pressed on before it clicks)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ------------------------------------------------------------------------------------------------------------ the bay
def add_backdrop(A, spec):
    """Visual-only warehouse bay around the cell: concrete floor with yellow aisle markings, a painted block wall,
    steel shelving with totes and drums, a parts rack, high-bay lamp panels. No task collision."""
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
    # parts rack with small enclosures and DIN-rail boxes (visual)
    rack = A.mat("RackBlue", (.10, .24, .46), .45, .3); grey = A.mat("BoxGrey", (.62, .64, .61), .5)
    rx, ry = 1.30, 0.95
    A.box(P + "/Rack/Frame", (rx, ry, 0.70), (0.50, 1.10, 1.40), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Shelf{k}", (rx - 0.01, ry, 0.30 + 0.42 * k), (0.48, 1.06, 0.02), grey, .002)
        for m in range(3):
            A.box(P + f"/Rack/Box{k}_{m}", (rx - 0.02, ry - 0.34 + 0.34 * m, 0.40 + 0.42 * k), (0.30, 0.22, 0.17), grey, .003)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Aluminium-profile ESD workbench (1.26 x 1.24 m) with a grey-green ESD mat; the robot on a riser plate; a back upright
    with an LED bar and a work-instruction monitor."""
    P = ROOT + "/Bench"
    alu = A.mat("AluProfile", (.62, .64, .66), .32, .9)
    mat_esd = A.mat("ESDMat", (.085, .13, .125), .9)
    mdf = A.mat("WorktopEdge", (.16, .16, .17), .6)
    dark = A.mat("DarkPlastic", (.03, .03, .035), .55)
    x0, x1, y0, y1 = -0.34, 0.92, -0.52, 0.72
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Worktop", (cx, cy, BT - 0.017), (W, D, 0.03), mdf, .003)
    A.box(P + "/ESDMat", (cx, cy, BT - 0.001), (W - 0.04, D - 0.04, 0.002), mat_esd, .0008, .5)
    A.collider_box(P + "/WorktopCollider", (cx, cy, BT - 0.016), (W, D, 0.032), A.pmat("esd_mat", .6, .5))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .03, x1 - .03]:
        for y in [y0 + .03, y1 - .03]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.032) / 2 + 0.03), (0.045, 0.045, BT - 0.062), alu, .004)
            A.prism(nm("Foot_", x, y), (x, y, 0.015), 0.03, 0.03, dark, 20)
    for y in [y0 + .03, y1 - .03]:
        A.box(nm("RailX_", y), (cx, y, 0.18), (W - 0.06, 0.045, 0.045), alu, .004)
        A.box(nm("TopRailX_", y), (cx, y, BT - 0.055), (W - 0.06, 0.045, 0.045), alu, .004)
    for x in [x0 + .03, x1 - .03]:
        A.box(nm("RailY_", x), (x, cy, 0.18), (0.045, D - 0.06, 0.045), alu, .004)
    A.box(P + "/LowerShelf", (cx, cy, 0.215), (W - 0.1, D - 0.1, 0.018), A.mat("ShelfGray", (.42, .44, .45), .7), .002)
    A.box(P + "/RobotPlate", (0, 0, BT + 0.004), (0.26, 0.26, 0.008), A.mat("RiserSteel", (.10, .11, .12), .4, .6), .002)
    for y in [y0 + .06, y1 - .06]:
        A.box(nm("Upright_", y), (x0 + 0.02, y, BT + 0.62), (0.045, 0.045, 1.24), alu, .004)
    A.box(P + "/UprightTop", (x0 + 0.02, cy, BT + 1.24), (0.045, D - 0.08, 0.045), alu, .004)
    A.box(P + "/LEDBar", (x0 + 0.05, cy, BT + 1.20), (0.06, D - 0.2, 0.03), A.mat("LEDHousing", (.75, .76, .77), .4, .5), .003)
    A.box(P + "/LEDDiffuser", (x0 + 0.05, cy, BT + 1.184), (0.045, D - 0.22, 0.004), A.mat("LEDDiffuser", (.9, .9, .9), .3, 0, emissive=(6., 6., 6.2)), .001)
    # work-instruction monitor (visual): dark screen with three step rows
    M = ROOT + "/Monitor"; mx, my, mz = -0.30, 0.50, BT + 0.62
    A.box(M + "/Arm", (mx, my, mz - 0.18), (0.03, 0.03, 0.36), alu, .003)
    A.box(M + "/Housing", (mx + 0.03, my, mz), (0.03, 0.54, 0.32), A.mat("MonitorBlack", (.02, .02, .022), .45), .006)
    A.box(M + "/Screen", (mx + 0.0455, my, mz), (0.001, 0.51, 0.29), A.mat("ScreenBg", (.03, .05, .08), .3, 0, emissive=(.05, .09, .16)), .0002)
    for k, col in enumerate([(.3, 2.2, .5), (.3, 1.0, 2.4), (2.4, 1.9, .5)]):
        A.box(M + f"/Row{k}", (mx + 0.0465, my + 0.06, mz + 0.09 - 0.09 * k), (0.001, 0.30, 0.035), A.mat(f"ScreenRow{k}", (.1, .1, .1), .3, 0, emissive=(col[0] * .4, col[1] * .4, col[2] * .4)), .0002)
        A.box(M + f"/Dot{k}", (mx + 0.0465, my - 0.17, mz + 0.09 - 0.09 * k), (0.001, 0.05, 0.05), A.mat(f"ScreenDot{k}", (.1, .1, .1), .3, 0, emissive=col), .0002)
    return {"worktop_z": BT, "bench_xy": [x0, x1, y0, y1]}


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


# --------------------------------------------------------------------------------------------------- the task parts
def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _frustum(cx, cy, z0, z1, b, t, yaw):
    """A square frustum about (cx, cy): b square at z0, t square at z1, turned yaw deg."""
    pts = []
    for z, s in ((z0, b / 2), (z1, t / 2)):
        for ux, uy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            dx, dy = _rot(yaw, ux * s, uy * s)
            pts.append([cx + dx, cy + dy, z])
    return pts


def _rect(cx, cy, z0, z1, sx, sy, yaw):
    """A box about (cx, cy): sx by sy, z0..z1, turned yaw deg."""
    pts = []
    for z in (z0, z1):
        for ux, uy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            dx, dy = _rot(yaw, ux * sx / 2, uy * sy / 2)
            pts.append([cx + dx, cy + dy, z])
    return pts


def _keycap(A, path, pos, yaw, look, legend, mass):
    """A keycap: a rigid body, its frame at its middle (half its height up), z up; a solid frustum collider; a legend
    (a small light mark) in the top's front-left corner (front = toward -x of the keyboard, left = toward +y)."""
    S._rigid(A, path, tuple(float(v) for v in pos), float(yaw), mass)
    pm = A.pmat("keycap_pbt", CAP_MU, CAP_MU - 0.05); h = CAP_H / 2
    _hull(A, path + "/Col", _frustum(0.0, 0.0, -h, h, CAP_B, CAP_T, 0.0), pm=pm)
    A.hull(path + "/Shell", np.asarray(_frustum(0.0, 0.0, -h, h - 0.0004, CAP_B, CAP_T + 0.0004, 0.0), float), look)
    A.box(path + "/Top", (0.0, 0.0, h - 0.0002), (CAP_T - 0.0004, CAP_T - 0.0004, 0.0004), look, .0015)
    A.box(path + "/Legend", (-0.0035, 0.0035, h + 0.00005), (0.0030, 0.0022, 0.0001), legend, .0003)


def add_task(A, spec):
    """The keyboard (its case, plate and switches; the keycaps round the worn key as colliders, the rest visual), the
    pad and the bin (static), the two keycaps (rigid bodies)."""
    kb = spec["keyboard"]; kx, ky = kb["center_xy"]; yaw = kb["yaw_deg"]; wk = spec["worn_key"]
    P = ROOT + "/Keyboard"; pm = A.pmat("keyboard_alu", .4, .35)
    alu = A.mat("KbAlu", (.20, .21, .23), .35, .8); plate = A.mat("KbPlate", (.06, .06, .065), .5, .6)
    sw = A.mat("SwitchHousing", (.04, .04, .045), .5); stem = A.mat("SwitchStem", (.78, .12, .10), .5)
    cap = A.mat("KeycapPBT", (.10, .105, .11), .75); legend = A.mat("KeyLegend", (.85, .85, .82), .6)
    A.hull(P + "/Case", np.asarray(_rect(kx, ky, BT, BT + CASE[2] - 0.001, CASE[0], CASE[1], yaw), float), alu)
    A.hull(P + "/Plate", np.asarray(_rect(kx, ky, BT + CASE[2] - 0.0012, BT + CASE[2], CASE[0] - 0.008, CASE[1] - 0.008, yaw), float), plate)
    _hull(A, P + "/CaseCol", _rect(kx, ky, BT, BT + CASE[2], CASE[0], CASE[1], yaw), pm=pm)
    z0 = BT + CASE[2]; zs = z0 + SW[1]
    for r in range(ROWS):
        for c in range(COLS):
            x, y = key_xy(kb, r, c); tag = f"R{r}C{c:02d}"
            near = abs(r - wk["row"]) <= 1 and abs(c - wk["col"]) <= 1
            if r == wk["row"] and c == wk["col"]:
                _hull(A, P + "/Switch" + tag + "Col", _frustum(x, y, z0, zs, SW[0], SW[0], yaw), pm=pm)
                A.hull(P + "/Switch" + tag, np.asarray(_frustum(x, y, z0, zs, SW[0], SW[0], yaw), float), sw)
                A.box(P + "/Stem" + tag, (x, y, zs + 0.0015), (0.004, 0.0012, 0.003), stem, .0002)
                A.box(P + "/StemB" + tag, (x, y, zs + 0.0015), (0.0012, 0.004, 0.003), stem, .0002)
                continue
            A.hull(P + "/Switch" + tag, np.asarray(_frustum(x, y, z0, zs, SW[0], SW[0], yaw), float), sw)
            A.hull(P + "/Cap" + tag, np.asarray(_frustum(x, y, zs, zs + CAP_H - 0.0004, CAP_B, CAP_T + 0.0004, yaw), float), cap)
            A.box(P + "/Top" + tag, (x, y, zs + CAP_H - 0.0002), (CAP_T - 0.0004, CAP_T - 0.0004, 0.0004), cap, .0015)
            lx, ly = _rot(yaw, -0.0035, 0.0035)
            A.box(P + "/Legend" + tag, (x + lx, y + ly, zs + CAP_H + 0.00005), (0.0030, 0.0022, 0.0001), legend, .0003)
            if near:
                _hull(A, P + "/Cap" + tag + "Col", _frustum(x, y, zs, zs + CAP_H, CAP_B, CAP_T, yaw), pm=pm)
    # the new keycap's pad
    p = spec["pad"]; px, py = p["center_xy"]
    A.box(ROOT + "/Pad/Plate", (px, py, BT + PAD[2] / 2), PAD, A.mat("PadBlue", (.12, .30, .62), .5), .003)
    A.collider_box(ROOT + "/Pad/PlateCol", (px, py, BT + PAD[2] / 2), PAD, A.pmat("pad", .5, .45))
    # the bin
    b = spec["bin"]; bx, by = b["center_xy"]; X, Y, H, W = BIN
    bm = A.mat("BinRed", (.62, .10, .08), .55); pb = A.pmat("bin", .5, .45)
    for name, c, sz in (("Floor", (bx, by, BT + W / 2), (X, Y, W)),
                        ("WallXm", (bx - X / 2 + W / 2, by, BT + H / 2), (W, Y, H)), ("WallXp", (bx + X / 2 - W / 2, by, BT + H / 2), (W, Y, H)),
                        ("WallYm", (bx, by - Y / 2 + W / 2, BT + H / 2), (X, W, H)), ("WallYp", (bx, by + Y / 2 - W / 2, BT + H / 2), (X, W, H))):
        A.box(ROOT + "/Bin/" + name, c, sz, bm, .001)
        A.collider_box(ROOT + "/Bin/" + name + "Col", c, sz, pb)
    # the keycaps
    _keycap(A, PARTS["old_cap"], spec["old_cap"]["pos"], spec["old_cap"]["yaw_deg"], A.mat("KeycapWorn", (.30, .31, .32), .18), legend, CAP_MASS)
    _keycap(A, PARTS["new_cap"], spec["new_cap"]["pos"], spec["new_cap"]["yaw_deg"], cap, legend, CAP_MASS)
    for q in PARTS.values():
        PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(q)).CreateAngularDampingAttr(0.5)
    return {"keyboard": P, "old_cap": PARTS["old_cap"], "new_cap": PARTS["new_cap"]}


def _quat_z(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))


def post_build(H, spec):
    """Declared mechanism: the stem's grip, a fixed joint world -> worn keycap at its pose (breakForce = the hidden hold,
    breakTorque = the hold x 12 mm); the click, a fixed joint world -> new keycap at the seat, disabled until the runtime
    hook enables it."""
    stage = H["stage"]; o = spec["old_cap"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    for path, body, enabled in ((STEM_J, PARTS["old_cap"], True), (CLICK_J, PARTS["new_cap"], False)):
        k = UsdPhysics.FixedJoint.Define(stage, path)
        k.CreateBody1Rel().SetTargets([Sdf.Path(body)])
        k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in o["pos"]])); k.CreateLocalRot0Attr().Set(_quat_z(o["yaw_deg"]))
        k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        if path == STEM_J:
            k.CreateBreakForceAttr(float(o["hold_N"])); k.CreateBreakTorqueAttr(float(o["hold_N"]) * 0.012)
        k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(enabled)
    return {"stem_grip": STEM_J, "click": CLICK_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))





# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Keyboard/Switch" in p: return "switch"
    if "/Keyboard/" in p: return "keyboard"
    if "/Pad/" in p: return "pad"
    if "/Bin/" in p: return "bin"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def cap_geom(spec, st):
    """A keycap: its middle's offset from the seat's axis (m), its foot above the seat (m), its turn from the keyboard's
    (deg, -180..180, about its own z), its tilt (deg), its lowest point (z), whether it lies in the bin."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); wk = spec["worn_key"]
    off = float(math.hypot(c[0] - wk["seat_xy"][0], c[1] - wk["seat_xy"][1]))
    up = float(c[2] - CAP_H / 2 - wk["seat_z"])
    turn = (math.degrees(math.atan2(R[1, 0], R[0, 0])) - spec["keyboard"]["yaw_deg"] + 180.0) % 360.0 - 180.0
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    low = float(c[2] - CAP_H / 2 * abs(R[2, 2]) - CAP_B / 2 * math.sin(math.radians(min(tilt, 90.0))))
    b = spec["bin"]; X, Y, H, W = BIN
    in_bin = bool(abs(c[0] - b["center_xy"][0]) < X / 2 - W and abs(c[1] - b["center_xy"][1]) < Y / 2 - W and c[2] < b["top_z"])
    return {"off": off, "up": up, "turn": turn, "tilt": tilt, "low": low, "in_bin": in_bin}


def on_contact_wants(n0, n1):
    return "new_cap" in (n0, n1) and "switch" in (n0, n1)


def on_contact(env, n0, n1, pts, friction=None):
    """The new keycap's push on the switch in this physics step (the vertical contact impulses / the step): counted
    while it exceeds the click force, for 6 steps (25 ms) in a row."""
    st = _st(env)
    f = sum(abs(float(imp[2])) for _, imp in pts) * PHYS_HZ
    st["imp"] += f / PHYS_HZ
    st["streak"] = st["streak"] + 1 if f > float(env.spec["click_N"]) else 0
    st["f_row"] = max(st["f_row"], f)
    if st["streak"] >= 6:
        st["press_ok"] = True


def _st(env):
    st = getattr(env, "_kc", None)
    if st is None:
        st = env._kc = {"off": False, "bin": False, "clicked": False, "imp": 0.0, "t_prev": None, "press_max": 0.0, "changes": [],
                        "streak": 0, "f_row": 0.0, "press_ok": False}
    return st


def extra_state(env):
    """30 Hz: old_off (latched: the worn keycap's foot rose 3 mm above the seat), old_in_bin, old_up_mm, new_off_mm (the
    new keycap's middle from the seat's axis), new_up_mm (its foot above the seat), new_turn_deg (from the keyboard's),
    new_press_N / new_press_peak_N (its push on the switch, averaged over the row / its peak), clicked (latched). Events: old_cap_free (the stem let
    go), old_cap_off, old_cap_in_bin, new_cap_clicked."""
    sp = env.spec; st = _st(env)
    o = cap_geom(sp, env.part_state("old_cap")); n = cap_geom(sp, env.part_state("new_cap"))
    t = float(env.world.current_time); dt = None if st["t_prev"] is None else t - st["t_prev"]; st["t_prev"] = t
    press = st["imp"] / dt if dt and dt > 1e-6 else 0.0
    peak = st["f_row"]; press_ok = st["press_ok"]
    st["imp"] = 0.0; st["f_row"] = 0.0; st["press_ok"] = False
    seated = n["off"] <= SEAT_TOL["off_m"] and abs(n["up"]) <= SEAT_TOL["up_m"] and abs(n["turn"]) <= SEAT_TOL["yaw_deg"] and n["tilt"] < 2.0
    if seated:
        st["press_max"] = max(st["press_max"], peak)
    if not st["off"] and o["up"] > 0.003:
        st["off"] = True
        env.event("old_cap_off", label="the worn keycap is off its switch")
    if not st["bin"] and o["in_bin"]:
        st["bin"] = True
        env.event("old_cap_in_bin", label="the worn keycap is in the bin")
    if not st["clicked"] and st["off"] and seated and press_ok:
        st["clicked"] = True
        UsdPhysics.Joint(env.stage.GetPrimAtPath(CLICK_J)).GetJointEnabledAttr().Set(True)
        st["changes"].append({"joint": CLICK_J, "change": "jointEnabled -> True (the keycap clicked onto the stem)", "t": round(t, 4),
                              "press_peak_N": round(peak, 2)})
        env.event("new_cap_clicked", press_peak_N=round(peak, 1), label="click: the new keycap is on")
    return {"old_off": bool(st["off"]), "old_in_bin": o["in_bin"], "old_up_mm": round(1000 * o["up"], 2),
            "new_off_mm": round(1000 * n["off"], 3), "new_up_mm": round(1000 * n["up"], 3), "new_turn_deg": round(n["turn"], 2),
            "new_tilt_deg": round(n["tilt"], 2), "new_press_N": round(press, 2), "new_press_peak_N": round(peak, 2), "clicked": bool(st["clicked"]),
            "new_in_bin": n["in_bin"], "old_low_z": round(o["low"], 5), "new_low_z": round(n["low"], 5)}


def audit_extra(env):
    st = getattr(env, "_kc", None) or {}
    return {"declared_joint_changes": st.get("changes", []), "seated_press_max_N": round(st.get("press_max", 0.0), 2),
            "note": "the stem's grip is a fixed joint world -> worn keycap, breakForce = the hidden hold, breakTorque = the hold x 12 mm; "
                    "the click is a fixed joint world -> new keycap at the seat, enabled once by the runtime hook when the new keycap "
                    "sits on the switch and its push on it exceeds the hidden click force for 25 ms. No pose writes to parts."}


def hud(env):
    try:
        o = cap_geom(env.spec, env.part_state("old_cap")); n = cap_geom(env.spec, env.part_state("new_cap"))
        st = _st(env)
        return (f"Measured: worn keycap {1000 * o['up']:+.0f} mm{' (in the bin)' if o['in_bin'] else ''} · new keycap "
                f"{1000 * n['off']:.1f} mm off the seat, {1000 * n['up']:+.1f} mm, turned {n['turn']:+.1f}°{' · clicked' if st['clicked'] else ''}")
    except Exception:
        return ""


def _cap_obs(env, key):
    st = env.part_state(key); g = cap_geom(env.spec, st); R = _R(st["quat_wxyz"]); c = np.asarray(st["pos"], float)
    top = c + R[:, 2] * CAP_H / 2
    return {"pos": np.round(c, 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
            "top_center_xyz": np.round(top, 5).tolist(), "yaw_deg": round(math.degrees(math.atan2(R[1, 0], R[0, 0])), 3),
            "foot_square_m": CAP_B, "top_square_m": CAP_T, "height_m": CAP_H, "mass_kg": CAP_MASS, "friction": CAP_MU,
            "off_seat_m": round(g["off"], 5), "foot_above_seat_m": round(g["up"], 5), "turn_from_keyboard_deg": round(g["turn"], 3),
            "tilt_deg": round(g["tilt"], 3), "in_bin": g["in_bin"],
            "note": "pos = its middle (half its height up); its legend is in the top's corner toward its local -x and +y"}


def privileged_observation(env):
    sp = env.spec; kb = sp["keyboard"]; wk = sp["worn_key"]; st = _st(env)
    objs = {"old_cap": dict(_cap_obs(env, "old_cap"), note2="held on its switch until pulled harder than the stem holds (not reported)"),
            "new_cap": dict(_cap_obs(env, "new_cap"), clicked=bool(st["clicked"]))}
    fx = {"keyboard": {"center_xy": kb["center_xy"], "yaw_deg": kb["yaw_deg"], "case_top_z": kb["case_top_z"], "size_m": kb["size"],
                       "pitch_m": PITCH, "keycap_top_z": kb["keycap_top_z"]},
          "seat": {"xy": wk["seat_xy"], "z": wk["seat_z"], "yaw_deg": wk["yaw_deg"], "row": wk["row"], "col": wk["col"],
                   "note": "where the worn keycap's foot sits on its switch: the new keycap goes here, turned as the keyboard"},
          "pad": {"center_xy": sp["pad"]["center_xy"], "top_z": sp["pad"]["top_z"], "size_m": list(PAD)},
          "bin": {"center_xy": sp["bin"]["center_xy"], "size_m": sp["bin"]["size"], "top_z": sp["bin"]["top_z"], "wall_m": sp["bin"]["wall"]},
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
    wk = env.spec["worn_key"]
    return np.array([wk["seat_xy"][0], wk["seat_xy"][1], wk["seat_z"] + CAP_H])


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    top = BT + CASE[2] + SW[1] + CAP_H
    return {
        "overview": MAIN_CAM,
        "keyboard": ((0.30, 0.02, top + 0.30), (0.52, 0.02, top), 30.0),            # from in front and above, onto the keys
        "bench": ((0.52, -0.55, BT + 0.25), (0.52, -0.18, BT + 0.02), 34.0),         # the pad and the bin
    }
