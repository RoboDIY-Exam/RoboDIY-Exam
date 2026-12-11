"""Scene module of the RoboDIY Exam task swap-the-coin-cell.

Push the old coin cell out of its holder and slide the new one in under the spring clip.

An electronics service cell in a warehouse bay (the ESD bench of the memory-module task). On the bench a circuit board
stands on four 8 mm standoffs; on it a coin-cell holder for a CR2032: a pocket 20.6 mm across with a wall round its back
half (open at the front, +x; 5 mm tall, its top bent inward in a lip 1.5 mm over a seated cell's back edge), a 4.4 mm
notch in the back of the wall and its lip, and a spring clip whose pad presses the cell down from above, off to one side
(+y). The old cell (20 mm across, 3.2 mm thick, smooth nickel, mu 0.1) sits in the pocket under the pad and the lip; the
new one lies flat on the board in front of the holder, off to the -y side. How hard the clip presses is hidden. The
stock fingertips (9 mm thick) do not fit the notch, and the cells are too thin and smooth to pinch or drag.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool or
a cell can touch is a real PhysX collider (the worktop, the board, the holder's floor and its wall sectors, the clip's
pad; the cells: 24-gon prisms); the bay around is visual only. The board and the holder are static.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the clip's pad is a free body on a prismatic joint world -> pad
along z (/World/Cell/Mech/ClipSpring; 0 to 3.5 mm up from where it rests on the pocket's floor level with no cell, and a
spring drive whose force at a cell's height is the hidden clip force). Its front (+x) edge is chamfered, so a cell pushed
in from the front lifts it.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "swap-the-coin-cell"
TITLE = "Swap the coin cell"
GOAL = "Push the old coin cell out of its holder and slide the new one in under the spring clip."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 51000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · spring clip = declared prismatic spring (its force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the holder's clip presses the cell."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.10, -0.70, 1.20), (0.48, 0.0, 0.80), 30.0)
PIP_OFF = (0.08, -0.10, 0.07)
PIP_FOCAL = 50.0
PARTS = {"old_cell": ROOT + "/OldCell", "new_cell": ROOT + "/NewCell", "clip": ROOT + "/Mech/ClipPad"}
SEALABLE = {"old_cell": False, "new_cell": False, "clip": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
CLIP_J = ROOT + "/Mech/ClipSpring"
CLIP = ROOT + "/Mech/ClipPad"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BOARD = (0.100, 0.080, 0.0016)                # the circuit board
STANDOFF = 0.008
BASE_T = 0.0                                  # the holder's floor: the board's top (a contact pad)
POCKET_R, WALL_R, WALL_H = 0.0103, 0.0120, 0.0050   # the wall: inner and outer radius, height above the floor (above a cell)
LIP_R, LIP_Z0 = 0.0088, 0.0037                # the wall's inward lip over a seated cell's back edge: inner radius, underside
NOTCH_DEG = 12.0                              # the back notch: +-12 deg round -x
CELL_R, CELL_T, CELL_MASS, CELL_MU = 0.010, 0.0032, 0.010, 0.10
PAD = (-0.005, 0.0005, 0.0030, 0.0085, 0.0020) # the clip's pad: x0 (back edge), x1 (front edge, before its chamfer), y0, y1, thickness
PAD_CHAMFER = (0.0030, 0.0015)                # its front lower edge's chamfer: along x, along z
PAD_DROP = 0.0004                             # with no cell under it, it rests this far below a cell's top
PAD_TRAVEL = 0.0035
NEW_OFF = (0.030, -0.025)                     # the new cell: where it lies, from the holder's centre


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.48 + j(0.015), 0.03 + j(0.020)
    nx, ny = NEW_OFF[0] + j(0.003), NEW_OFF[1] + j(0.003)
    clip = float(rng.uniform(8.0, 14.0))      # hidden (N, at a cell's height)
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    btop = BT + STANDOFF + BOARD[2]
    floor = btop + BASE_T
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": floor + 0.05,
        "board": {"center_xy": r5([bx, by]), "size": list(BOARD), "top_z": round(btop, 5)},
        "holder": {"center_xy": r5([bx, by]), "floor_z": round(floor, 5), "pocket_r": POCKET_R, "wall_r": WALL_R,
                   "wall_top_z": round(floor + WALL_H, 5), "lip_r": LIP_R, "lip_underside_z": round(floor + LIP_Z0, 5),
                   "notch_deg": NOTCH_DEG},
        "old_cell": {"center_xy": r5([bx, by]), "bottom_z": round(floor, 5)},
        "new_cell": {"center_xy": r5([bx + nx, by + ny]), "bottom_z": round(btop, 5)},
        "clip": {"force_N": round(clip, 3), "pad_local": list(PAD), "rest_z": round(floor + CELL_T - PAD_DROP, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["clip.force_N (how hard the holder's clip presses a cell)"],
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


# --------------------------------------------------------------------------------------------------- the task parts
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0004):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _sector(cx, cy, r_in, r_out, a0, a1, z0, z1):
    return [[cx + r * math.cos(a), cy + r * math.sin(a), z] for a in (a0, a1) for r in (r_in, r_out) for z in (z0, z1)]


def pad_pts(x0, x1, y0, y1, t, ch):
    """The clip's pad in its own frame (z = 0 its lower face): a box from x0 to x1 + ch[0], its front lower edge
    chamfered (ch[0] along x, ch[1] up)."""
    return [[x0, y, z] for y in (y0, y1) for z in (0.0, t)] + [[x1, y, 0.0] for y in (y0, y1)] + \
           [[x1 + ch[0], y, ch[1]] for y in (y0, y1)] + [[x1 + ch[0], y, t] for y in (y0, y1)]


def _cell(A, path, xy, z0, label_col):
    p = S._rigid(A, path, (float(xy[0]), float(xy[1]), float(z0)), 0.0, CELL_MASS)
    pm = A.pmat("cell_nickel", CELL_MU, CELL_MU, "min")
    _hull(A, path + "/Col", [[x, y, z] for x, y in _poly(CELL_R, 24) for z in (0.0, CELL_T)], pm=pm, offset=0.0003)
    nickel = A.mat("CellNickel", (.78, .79, .80), .22, .95)
    A.prism(path + "/Can", (0, 0, CELL_T / 2), CELL_R, CELL_T, nickel, 48)
    A.prism(path + "/Top", (0, 0, CELL_T + 0.00005), CELL_R - 0.0012, 0.0001, A.mat("CellTop", (.84, .85, .86), .18, .95), 48)
    A.prism(path + "/Seal", (0, 0, 0.0005), CELL_R - 0.0008, 0.0010, A.mat("CellSeal", (.12, .12, .13), .6), 48)
    A.box(path + "/Label", (0.0, 0.0, CELL_T + 0.00012), (0.008, 0.0025, 0.00005), A.mat("CellLabel" + label_col[0], label_col[1], .5), .00002)
    return p


def add_task(A, spec):
    bd = spec["board"]; bx, by = bd["center_xy"]; btop = bd["top_z"]; h = spec["holder"]; floor = h["floor_z"]
    green = A.mat("PCBGreen", (.06, .30, .16), .5); gold = A.mat("PadGold", (.80, .62, .25), .3, .9)
    black = A.mat("HolderBlack", (.05, .05, .06), .55); steel = A.mat("ClipSteel", (.72, .73, .75), .25, .95)
    pm_pcb = A.pmat("pcb", .4, .35); pm_hold = A.pmat("holder_pbt", .4, .35)
    P = ROOT + "/Board"
    bz = BT + STANDOFF + BOARD[2] / 2
    A.box(P + "/PCB", (bx, by, bz), BOARD, green, .0005)
    A.collider_box(P + "/PCBCol", (bx, by, bz), BOARD, pm_pcb, .0003)
    for k, (dx, dy) in enumerate([(-0.045, -0.035), (0.045, -0.035), (-0.045, 0.035), (0.045, 0.035)]):
        A.prism(P + f"/Standoff{k}", (bx + dx, by + dy, BT + STANDOFF / 2), 0.0025, STANDOFF, A.mat("StandoffBrass", (.72, .58, .30), .35, .9), 6)
        A.collider_box(P + f"/StandoffCol{k}", (bx + dx, by + dy, BT + STANDOFF / 2), (0.005, 0.005, STANDOFF), pm_pcb, .0003)
    for k in range(6):                                                 # chips and traces (visual)
        A.box(P + f"/Chip{k}", (bx - 0.035 + 0.014 * (k % 3), by + 0.018 + 0.012 * (k // 3), btop + 0.0006), (0.010, 0.007, 0.0012), black, .0003)
    for k in range(5):
        A.box(P + f"/Trace{k}", (bx + 0.010, by - 0.026 + 0.004 * k, btop + 0.00004), (0.050, 0.0006, 0.00005), gold, .00002)
    # the holder: its floor (a disc) and the wall round its back half, with the notch at its back
    H = ROOT + "/Holder"
    A.prism(H + "/Floor", (bx, by, btop + 0.00005), POCKET_R + 0.0005, 0.0001, gold, 48)   # the + contact pad (visual)
    n = 0
    a_lo, a_hi = math.radians(90.0), math.radians(270.0)               # the back half (from +y round -x to -y)
    nd = math.radians(NOTCH_DEG)
    edges = list(np.linspace(a_lo, math.pi - nd, 7)) + [None] + list(np.linspace(math.pi + nd, a_hi, 7))
    segs = [(edges[i], edges[i + 1]) for i in range(len(edges) - 1) if edges[i] is not None and edges[i + 1] is not None]
    for a0, a1 in segs:
        pts = _sector(bx, by, POCKET_R, WALL_R, a0, a1, btop, floor + WALL_H)
        _hull(A, H + f"/WallCol{n:02d}", pts, pm=pm_hold, offset=0.0003)
        _hull(A, H + f"/Wall{n:02d}", pts, black)
        lip = _sector(bx, by, LIP_R, POCKET_R + 0.0002, a0, a1, floor + LIP_Z0, floor + WALL_H)
        _hull(A, H + f"/LipCol{n:02d}", lip, pm=pm_hold, offset=0.0003)
        _hull(A, H + f"/Lip{n:02d}", lip, black)
        n += 1
    A.box(H + "/Contact", (bx + 0.004, by, floor + 0.00005), (0.006, 0.006, 0.0001), gold, .00002)   # the - contact (visual)
    # the clip: its arm (visual, from the wall's back over the pad) and the pad (a body on the declared spring)
    c = spec["clip"]; x0, x1, y0, y1, t = PAD
    A.box(H + "/ClipArm", (bx + (x0 - WALL_R) / 2, by + (y0 + y1) / 2, c["rest_z"] + PAD_DROP + t + 0.0004),
          (WALL_R + x0 + 0.004, 0.004, 0.0004), steel, .0001)
    A.box(H + "/ClipFoot", (bx - WALL_R - 0.001, by + (y0 + y1) / 2, (btop + c["rest_z"] + PAD_DROP + t + 0.0006) / 2),
          (0.002, 0.004, c["rest_z"] + PAD_DROP + t + 0.0006 - btop), steel, .0001)
    UsdGeom.Scope.Define(A.stage, ROOT + "/Mech")
    pp = S._rigid(A, CLIP, (float(bx), float(by), float(c["rest_z"] + PAD_DROP)), 0.0, 0.004)
    UsdPhysics.MassAPI(pp).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-7, 2e-7, 2e-7))
    pm_clip = A.pmat("clip_steel", .1, .1, "min")
    ppts = pad_pts(x0, x1, y0, y1, t, PAD_CHAMFER)
    _hull(A, CLIP + "/Col", ppts, pm=pm_clip, offset=0.0003)
    _hull(A, CLIP + "/Pad", ppts, steel)
    # the cells
    _cell(A, PARTS["old_cell"], spec["old_cell"]["center_xy"], spec["old_cell"]["bottom_z"], ("Old", (.55, .12, .10)))
    _cell(A, PARTS["new_cell"], spec["new_cell"]["center_xy"], spec["new_cell"]["bottom_z"], ("New", (.10, .45, .20)))
    return {"board": P, "holder": H, "clip": CLIP}


def post_build(H, spec):
    """Declared mechanism: the clip's spring = a prismatic joint world -> pad along z (0 at a cell's height, -PAD_DROP at
    rest with no cell, +3.1 mm up), a spring drive (target its rest, stiffness = the hidden force / PAD_DROP) and some
    damping."""
    stage = H["stage"]; c = spec["clip"]; bx, by = spec["holder"]["center_xy"]
    jt = UsdPhysics.PrismaticJoint.Define(stage, CLIP_J)
    jt.CreateBody1Rel().SetTargets([Sdf.Path(CLIP)])
    jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
    z_cell = c["rest_z"] + PAD_DROP
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(float(bx), float(by), float(z_cell))); jt.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    jt.CreateLowerLimitAttr(-PAD_DROP); jt.CreateUpperLimitAttr(PAD_TRAVEL - PAD_DROP)
    dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "linear")
    k = float(c["force_N"]) / PAD_DROP
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(k); dr.CreateDampingAttr(40.0); dr.CreateTargetPositionAttr(-PAD_DROP)
    dr.CreateMaxForceAttr(200.0)
    PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim())
    return {"clip": CLIP_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Holder" in p: return "holder"
    if "/Board" in p: return "board"
    if "/Bench/" in p: return "bench"
    return None


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def cell_geom(spec, st):
    """A cell's centre from the holder's centre (mm, its distance in the plane), its tilt (deg) and its bottom's centre
    above the holder's floor (mm)."""
    p = np.asarray(st["pos"], float); R = _rotm(st["quat_wxyz"])
    c = p + R @ np.array([0.0, 0.0, CELL_T / 2])
    hx, hy = spec["holder"]["center_xy"]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    return 1000.0 * math.hypot(c[0] - hx, c[1] - hy), tilt, 1000.0 * (p[2] - spec["holder"]["floor_z"])


def pad_lift_mm(env):
    """How far the clip's pad stands above its rest (mm): 0.4 with a cell under it."""
    return 1000.0 * (float(env.part_state("clip")["pos"][2]) - env.spec["clip"]["rest_z"])


def extra_state(env):
    """30 Hz: old_r_mm / new_r_mm (each cell's centre from the holder's centre), old_tilt_deg / new_tilt_deg, new_up_mm
    (the new cell's bottom above the holder's floor), pad_lift_mm (the clip's pad above its rest), old_out (latched: the old
    cell's centre has been 22 mm or more from the holder's centre); the event old_cell_out."""
    st = getattr(env, "_cc", None)
    if st is None:
        st = env._cc = {"out": False}
    o = cell_geom(env.spec, env.part_state("old_cell")); n = cell_geom(env.spec, env.part_state("new_cell"))
    if not st["out"] and o[0] >= 22.0:
        st["out"] = True
        env.event("old_cell_out", old_r_mm=round(o[0], 2), label="the old cell is out of the holder")
    pl = pad_lift_mm(env)
    return {"old_r_mm": round(o[0], 2), "old_tilt_deg": round(o[1], 2), "new_r_mm": round(n[0], 2), "new_tilt_deg": round(n[1], 2),
            "new_up_mm": round(n[2], 3), "pad_lift_mm": round(pl, 3), "old_out": bool(st["out"])}


def hud(env):
    try:
        o = cell_geom(env.spec, env.part_state("old_cell")); n = cell_geom(env.spec, env.part_state("new_cell"))
        return f"Measured: old cell {o[0]:.1f} mm from the holder's centre · new cell {n[0]:.1f} mm"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; h = sp["holder"]
    objs = {}
    for k in ("old_cell", "new_cell"):
        s = env.part_state(k)
        objs[k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "r_m": CELL_R,
                   "thickness_m": CELL_T, "mass_kg": CELL_MASS,
                   "note": "pos = the middle of the cell's underside; smooth nickel (mu 0.1)"}
    pl = round(pad_lift_mm(env), 3)
    x0, x1, y0, y1, t = PAD
    fx = {"board": {"center_xy": sp["board"]["center_xy"], "size_m": list(BOARD), "top_z": sp["board"]["top_z"]},
          "holder": {"center_xy": h["center_xy"], "floor_z": h["floor_z"], "pocket_r_m": POCKET_R, "wall_r_m": WALL_R,
                     "wall_top_z": h["wall_top_z"], "open_side": "+x (the front half has no wall)",
                     "lip": {"inner_r_m": LIP_R, "underside_z": h["lip_underside_z"],
                             "note": "the wall's top bends inward over a seated cell's back edge (not at the notch)"},
                     "notch": {"center_deg": 180.0, "half_width_deg": NOTCH_DEG, "note": "in the wall's back, at -x from the centre, from the board up"}},
          "clip_pad": {"local_box_m": {"x": [x0, x1 + PAD_CHAMFER[0]], "y": [y0, y1], "thickness": t}, "front_chamfer_m": list(PAD_CHAMFER),
                       "lift_mm": pl, "note": "the pad presses a cell down from above; it rests 0.4 mm below a cell's top with no cell "
                                              "under it; how hard it presses is not reported"},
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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    t = BT + STANDOFF + BOARD[2]
    return {
        "overview": MAIN_CAM,
        "holder_top": ((0.56, -0.05, t + 0.22), (0.49, 0.02, t), 30.0),      # from above, onto the holder
        "holder_side": ((0.50, -0.16, t + 0.05), (0.49, 0.03, t + 0.002), 34.0),   # low from the side
    }
