"""Scene module of the RoboDIY Exam task swap-the-flashlight-battery.

Take the dead cell out of the flashlight into the bin and put the new cell in, its + end down.

An electronics service cell in a warehouse bay (the ESD bench of the CPU task). On the bench a flashlight stands head
down in a stand, its tail cap off: an aluminium tube 24 mm across whose bore (17 mm) runs 95 mm down to the contact
in the head. In it the dead AA cell (14.5 mm across, 50.5 mm long, + end down) stands on the contact, its top 44.5 mm
below the rim, stuck by corrosion (hidden: 1.5-4.0 N). Beside it a small bin, and a stand in which the new cell
stands, its - end up.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool or
a cell can touch is a real PhysX collider (the bench, the stand, the flashlight's head and bore (16 sectors, a lead-in
at the rim), the cell stand, the bin: static; the two cells: rigid bodies); the bay around the cell is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the corrosion, a fixed joint world -> dead cell at its pose,
breakForce = the hidden hold, breakTorque = the hold x 20 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "swap-the-flashlight-battery"
TITLE = "Swap the flashlight battery"
GOAL = "Take the dead cell out of the flashlight into the bin, then put the new cell in, its + end down."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 97000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · corrosion = declared joint (its hold hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the dead cell is stuck."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.15, -0.78, 1.20), (0.50, -0.04, 0.86), 30.0)
PIP_OFF = (0.06, -0.10, 0.10)
PIP_FOCAL = 55.0
PARTS = {"dead_cell": ROOT + "/DeadCell", "new_cell": ROOT + "/NewCell"}
SEALABLE = {"dead_cell": True, "new_cell": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
STUCK_J = ROOT + "/Mech/Corrosion"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

CELL_R, CELL_L, NUB = 0.00725, 0.0505, (0.00275, 0.0010)   # the AA cell: radius, length over all; its + nub: radius, tall
CELL_MASS, CELL_MU = 0.023, 0.45
STAND = (0.090, 0.090, 0.015)                 # the flashlight's stand: x, y, tall
HEAD = (0.019, 0.045, 0.040)                  # the head: radius, tall, the contact (the bore's bottom) this high in it
TUBE = (0.0120, 0.0085, 0.090, 0.0100)        # the body tube: outer radius, bore radius, tall (above the head), the lead-in's top radius
BORE_DEPTH = HEAD[1] - HEAD[2] + TUBE[2]      # rim above the contact (95 mm)
RACK = (0.040, 0.040, 0.004, 0.0085, 0.0125, 0.018)  # the new cell's stand: plate x, y, thick; its ring: inner, outer radius, tall
BIN = (0.070, 0.060, 0.045, 0.002)            # the bin: x, y, tall, wall
STUCK = (1.5, 4.0)                            # the corrosion's hold (N; hidden)


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    fx, fy = 0.50 + j(0.012), 0.04 + j(0.012)                    # the flashlight's axis
    rx, ry = 0.46 + j(0.010), -0.14 + j(0.010)                   # the new cell's stand
    kx, ky = 0.62 + j(0.010), -0.12 + j(0.010)                   # the bin
    stuck = float(rng.uniform(*STUCK))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    zs = BT + STAND[2]                                           # the head's bottom (on the stand)
    zb = zs + HEAD[2]                                            # the contact: the bore's bottom
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": zb + BORE_DEPTH + 0.10,
        "flashlight": {"axis_xy": r5([fx, fy]), "contact_z": round(zb, 5), "rim_z": round(zb + BORE_DEPTH, 5), "bore_r": TUBE[1],
                       "tube_r": TUBE[0], "head_z": [round(zs, 5), round(zs + HEAD[1], 5)], "head_r": HEAD[0]},
        "dead_cell": {"pos": r5([fx, fy, zb + CELL_L / 2]), "stuck_N": round(stuck, 3)},
        "rack": {"center_xy": r5([rx, ry]), "plate_top_z": round(BT + RACK[2], 5), "ring_top_z": round(BT + RACK[2] + RACK[5], 5)},
        "new_cell": {"pos": r5([rx, ry, BT + RACK[2] + CELL_L / 2])},
        "bin": {"center_xy": r5([kx, ky]), "size": list(BIN[:3]), "wall": BIN[3], "top_z": round(BT + BIN[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["dead_cell.stuck_N (how hard the corrosion holds the dead cell)"],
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
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_pts(poly_xy, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly_xy for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0004):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _ring(A, path, cx, cy, r_in, r_out, z0, z1, n=16, pm=None, look=None, r_in_top=None):
    """A ring of n convex sectors (a bore or a cup's wall) about (cx, cy), r_in..r_out, z0..z1; with r_in_top, the bore
    widens to that radius at z1 (a lead-in)."""
    half = math.pi / n
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            cs, sn = math.cos(a + da), math.sin(a + da)
            for rr, z in ((r_in, z0), (r_in if r_in_top is None else r_in_top, z1), (r_out, z0), (r_out, z1)):
                pts.append([cx + rr / math.cos(half) * cs, cy + rr / math.cos(half) * sn, z])
        _hull(A, f"{path}{k:02d}", pts, look=look, pm=pm)


def _cell(A, path, xyz, look_body, mass):
    """An AA cell, + end down: a rigid body, its frame at its middle on its axis (its centre of mass, so that the cup's
    suction joint, whose frame is the part's, carries no lever from the cell's own inertia), z toward the - end."""
    S._rigid(A, path, tuple(float(v) for v in xyz), 0.0, mass)
    pm = A.pmat("cell_wrap", CELL_MU, CELL_MU - 0.05); h = CELL_L / 2
    _hull(A, path + "/BodyCol", _prism_pts(_poly(CELL_R, 24), NUB[1] - h, h), pm=pm, offset=0.0003)
    _hull(A, path + "/NubCol", _prism_pts(_poly(NUB[0], 12), -h, NUB[1] - h + 0.0002), pm=pm, offset=0.0003)
    steel = A.mat("CellSteel", (.78, .78, .80), .25, .95)
    A.prism(path + "/Body", (0.0, 0.0, NUB[1] + 0.0015 + (CELL_L - NUB[1] - 0.003) / 2 - h), CELL_R, CELL_L - NUB[1] - 0.003, look_body, 32)
    A.prism(path + "/PlusCap", (0.0, 0.0, NUB[1] + 0.00075 - h), CELL_R - 0.0004, 0.0015, steel, 32)
    A.prism(path + "/MinusCap", (0.0, 0.0, h - 0.00075), CELL_R - 0.0004, 0.0015, steel, 32)
    A.prism(path + "/Nub", (0.0, 0.0, NUB[1] / 2 + 0.0001 - h), NUB[0], NUB[1] + 0.0002, steel, 16)
    A.prism(path + "/PlusBand", (0.0, 0.0, NUB[1] + 0.006 - h), CELL_R + 0.00005, 0.004, A.mat("CellBand", (.92, .92, .90), .5), 32)


def add_task(A, spec):
    """The flashlight's stand and the flashlight (static: its head, contact and bore), the new cell's stand and the bin
    (static), the two cells (rigid bodies)."""
    f = spec["flashlight"]; fx, fy = f["axis_xy"]; zb = f["contact_z"]; zs = f["head_z"][0]
    P = ROOT + "/Flashlight"; pm = A.pmat("flashlight_alu", .4, .35)
    stand = A.mat("StandGrey", (.30, .31, .33), .55); anod = A.mat("AnodisedBlack", (.05, .05, .06), .35, .6)
    A.box(ROOT + "/Stand/Block", (fx, fy, BT + STAND[2] / 2), STAND, stand, .004)
    A.collider_box(ROOT + "/Stand/BlockCol", (fx, fy, BT + STAND[2] / 2), STAND, A.pmat("stand", .5, .45))
    _ring(A, ROOT + "/Stand/Collar", fx, fy, HEAD[0] + 0.0005, HEAD[0] + 0.008, zs, zs + 0.020, n=24, look=stand)
    A.prism(P + "/Head", (fx, fy, zs + HEAD[1] / 2), HEAD[0], HEAD[1], anod, 48)
    _hull(A, P + "/HeadCol", _prism_pts(_poly(HEAD[0], 24), zs, zb, fx, fy), pm=pm)
    A.prism(P + "/Contact", (fx, fy, zb + 0.0002), 0.003, 0.0004, A.mat("ContactBrass", (.80, .62, .25), .3, .9), 24)
    A.prism(P + "/BoreFloor", (fx, fy, zb + 0.0001), TUBE[1], 0.0002, A.mat("BoreDark", (.02, .02, .02), .8), 32)
    rim = zb + BORE_DEPTH
    A.prism(P + "/Tube", (fx, fy, zs + HEAD[1] + TUBE[2] / 2), TUBE[0], TUBE[2], anod, 48)
    for k in range(6):                                    # knurl rings on the tube (visual)
        A.prism(P + f"/Knurl{k}", (fx, fy, zs + HEAD[1] + 0.020 + 0.006 * k), TUBE[0] + 0.0004, 0.003, A.mat("Knurl", (.12, .12, .13), .6, .5), 48)
    A.prism(P + "/BoreDark", (fx, fy, rim - 0.0002), TUBE[1] - 0.0001, 0.0002, A.mat("BoreDark", (.02, .02, .02), .8), 32)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(P + "/BoreDark")).MakeInvisible()
    _ring(A, P + "/Bore", fx, fy, TUBE[1], TUBE[0], zb, rim - 0.002, n=16, pm=pm)
    _ring(A, P + "/LeadIn", fx, fy, TUBE[1], TUBE[0], rim - 0.002, rim, n=16, pm=pm, r_in_top=TUBE[3])
    A.prism(P + "/RimRing", (fx, fy, rim - 0.0005), TUBE[0] + 0.0002, 0.001, A.mat("RimAlu", (.70, .71, .73), .3, .9), 48)
    # the new cell's stand: a plate and a ring
    r = spec["rack"]; rx, ry = r["center_xy"]
    rk = A.mat("RackBlue", (.12, .30, .62), .5)
    A.box(ROOT + "/Rack/Plate", (rx, ry, BT + RACK[2] / 2), (RACK[0], RACK[1], RACK[2]), rk, .002)
    A.collider_box(ROOT + "/Rack/PlateCol", (rx, ry, BT + RACK[2] / 2), (RACK[0], RACK[1], RACK[2]), A.pmat("rack", .5, .45))
    _ring(A, ROOT + "/Rack/Ring", rx, ry, RACK[3], RACK[4], BT + RACK[2], BT + RACK[2] + RACK[5], n=16, pm=A.pmat("rack", .5, .45))
    _ring(A, ROOT + "/Rack/RingVis", rx, ry, RACK[3], RACK[4], BT + RACK[2], BT + RACK[2] + RACK[5], n=16, look=rk)
    # the bin
    b = spec["bin"]; bx, by = b["center_xy"]; X, Y, H, W = BIN
    bm = A.mat("BinRed", (.62, .10, .08), .55); pb = A.pmat("bin", .5, .45)
    for name, c, sz in (("Floor", (bx, by, BT + W / 2), (X, Y, W)),
                        ("WallXm", (bx - X / 2 + W / 2, by, BT + H / 2), (W, Y, H)), ("WallXp", (bx + X / 2 - W / 2, by, BT + H / 2), (W, Y, H)),
                        ("WallYm", (bx, by - Y / 2 + W / 2, BT + H / 2), (X, W, H)), ("WallYp", (bx, by + Y / 2 - W / 2, BT + H / 2), (X, W, H))):
        A.box(ROOT + "/Bin/" + name, c, sz, bm, .001)
        A.collider_box(ROOT + "/Bin/" + name + "Col", c, sz, pb)
    # the cells
    _cell(A, PARTS["dead_cell"], spec["dead_cell"]["pos"], A.mat("DeadWrap", (.45, .40, .30), .6), CELL_MASS)
    A.prism(PARTS["dead_cell"] + "/Crust", (0.0, 0.0, CELL_L / 2 - 0.0002), 0.004, 0.0004, A.mat("Corrosion", (.85, .85, .78), .9), 16)
    _cell(A, PARTS["new_cell"], spec["new_cell"]["pos"], A.mat("FreshWrap", (.10, .42, .20), .4, .2), CELL_MASS)
    for p in PARTS.values():
        PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(p)).CreateAngularDampingAttr(0.5)
    return {"flashlight": P, "dead_cell": PARTS["dead_cell"], "new_cell": PARTS["new_cell"]}


def post_build(H, spec):
    """Declared mechanism: the corrosion = a fixed joint world -> dead cell at its pose, breakForce = the hidden hold,
    breakTorque = the hold x 20 mm."""
    stage = H["stage"]; c = spec["dead_cell"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, STUCK_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["dead_cell"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in c["pos"]])); k.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(c["stuck_N"])); k.CreateBreakTorqueAttr(float(c["stuck_N"]) * 0.020)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"corrosion": STUCK_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Flashlight" in p: return "flashlight"
    if "/Stand/" in p: return "stand"
    if "/Rack/" in p: return "cell stand"
    if "/Bin/" in p: return "bin"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def cell_geom(spec, st):
    """A cell: its + nub's tip (pos), its axis (+ to -), how far its axis is off the bore's axis (m, at the nub and at
    the top), its nub above the contact, its tilt from upright (- end up), and whether it lies in the bin."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); ax = R[:, 2]
    f = spec["flashlight"]; a = np.array(f["axis_xy"], float)
    p = c - ax * CELL_L / 2; top = c + ax * CELL_L / 2
    off = max(float(np.linalg.norm(p[:2] - a)), float(np.linalg.norm(top[:2] - a)))
    up = math.degrees(math.acos(max(-1.0, min(1.0, float(ax[2])))))
    b = spec["bin"]; X, Y, H, W = BIN; mid = c
    in_bin = bool(abs(mid[0] - b["center_xy"][0]) < X / 2 - W and abs(mid[1] - b["center_xy"][1]) < Y / 2 - W and mid[2] < b["top_z"])
    return {"off": off, "depth": float(p[2] - f["contact_z"]), "tilt": up, "in_bin": in_bin, "low": float(min(p[2], top[2])),
            "out": bool(min(p[2], top[2]) > f["rim_z"])}


def extra_state(env):
    """30 Hz: dead_out (latched: the dead cell's lower end rose above the rim), dead_in_bin, new_off_mm (the new cell's
    axis off the bore's axis, the larger of its two ends), new_depth_mm (its + nub's tip above the contact), new_tilt_deg
    (0 = upright, - end up). Events: dead_cell_free (the corrosion gave way), dead_cell_out, dead_cell_in_bin,
    new_cell_in."""
    st = getattr(env, "_fl", None)
    if st is None:
        st = env._fl = {"free": False, "out": False, "bin": False, "in": False}
    sp = env.spec; d = cell_geom(sp, env.part_state("dead_cell")); n = cell_geom(sp, env.part_state("new_cell"))
    if not st["free"] and d["depth"] > 0.002:
        st["free"] = True
        env.event("dead_cell_free", label="the corrosion gives way: the dead cell comes up")
    if not st["out"] and d["out"]:
        st["out"] = True
        env.event("dead_cell_out", label="the dead cell is out of the flashlight")
    if not st["bin"] and d["in_bin"]:
        st["bin"] = True
        env.event("dead_cell_in_bin", label="the dead cell is in the bin")
    if not st["in"] and n["off"] < 0.001 and abs(n["depth"]) < 0.0015 and n["tilt"] < 3.0:
        st["in"] = True
        env.event("new_cell_in", label="the new cell is in the flashlight")
    return {"dead_out": bool(st["out"]), "dead_in_bin": d["in_bin"], "dead_depth_mm": round(1000 * d["depth"], 2),
            "new_off_mm": round(1000 * n["off"], 3), "new_depth_mm": round(1000 * n["depth"], 2), "new_tilt_deg": round(n["tilt"], 2),
            "new_in_bin": n["in_bin"], "dead_low_z": round(d["low"], 5), "new_low_z": round(n["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the corrosion is a fixed joint world -> dead cell, breakForce = the hidden hold, breakTorque = the hold x 20 mm; "
                    "nothing changes it at run time. No pose writes to parts."}


def hud(env):
    try:
        d = cell_geom(env.spec, env.part_state("dead_cell")); n = cell_geom(env.spec, env.part_state("new_cell"))
        return (f"Measured: dead cell {1000 * d['depth']:+.0f} mm off the contact{' (in the bin)' if d['in_bin'] else ''} · new cell "
                f"{1000 * n['depth']:+.0f} mm, {1000 * n['off']:.1f} mm off the axis")
    except Exception:
        return ""


def _cell_obs(env, key):
    st = env.part_state(key); g = cell_geom(env.spec, st); R = _R(st["quat_wxyz"]); c = np.asarray(st["pos"], float)
    top = c + R[:, 2] * CELL_L / 2; nub = c - R[:, 2] * CELL_L / 2
    return {"pos": np.round(c, 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
            "minus_end_center_xyz": np.round(top, 5).tolist(), "plus_nub_tip_xyz": np.round(nub, 5).tolist(),
            "axis_xyz": np.round(R[:, 2], 5).tolist(),
            "r_m": CELL_R, "length_m": CELL_L, "nub_m": list(NUB), "mass_kg": CELL_MASS, "friction": CELL_MU,
            "tilt_deg": round(g["tilt"], 3), "above_contact_m": round(g["depth"], 5), "in_bin": g["in_bin"],
            "note": "pos = its middle, on its axis; its axis points from the + end (a nub) to the - end (whose face is flat, "
                    "14.5 mm across)"}


def privileged_observation(env):
    sp = env.spec; f = sp["flashlight"]
    objs = {"dead_cell": dict(_cell_obs(env, "dead_cell"), note2="stuck in the flashlight until pulled harder than the corrosion holds (not reported)"),
            "new_cell": _cell_obs(env, "new_cell")}
    fx = {"flashlight": {"axis_xy": f["axis_xy"], "contact_z": f["contact_z"], "rim_z": f["rim_z"], "bore_r": f["bore_r"], "tube_r": f["tube_r"],
                         "lead_in_r_at_rim": TUBE[3], "head_r": f["head_r"], "head_z": f["head_z"]},
          "cell_stand": {"center_xy": sp["rack"]["center_xy"], "plate_top_z": sp["rack"]["plate_top_z"], "ring_top_z": sp["rack"]["ring_top_z"],
                         "ring_r": [RACK[3], RACK[4]]},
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
    f = env.spec["flashlight"]
    return np.array([f["axis_xy"][0], f["axis_xy"][1], f["rim_z"]])


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    rim = BT + STAND[2] + HEAD[2] + BORE_DEPTH
    return {
        "overview": MAIN_CAM,
        "flashlight": ((0.66, -0.12, rim + 0.10), (0.50, 0.04, rim - 0.01), 30.0),   # from above and in front, onto the rim
        "bench": ((0.55, -0.55, BT + 0.25), (0.53, -0.08, BT + 0.03), 34.0),          # the cell stand and the bin
    }
