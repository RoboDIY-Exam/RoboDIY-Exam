"""Scene module of the RoboDIY Exam task drive-out-of-the-bay.

Pull the failed drive (its amber light on) out of the server's front bay onto the service tray.

An electronics service cell in a warehouse bay (the ESD bench of the CPU task). On the bench, its front toward the robot,
stands a 2U server with four drive bays in a row; one drive shows an amber light: it has failed. Each drive sits in a
sled (120 x 76 x 18 mm, 300 g) flush with the server's front, held by its latch (hidden: 8-14 N). The sled's pull tab is
a small flat lever (10 mm wide, 2 mm thick) standing out 12 mm from its top edge, with a slot 4 x 6 mm through it, its
top slippery (coated); two guards on the server's front stand beside it, 3 mm off its sides, so the fingers cannot
pinch it. In front of the server a service tray, level with the bays' floors, takes the sled when it comes out.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool or
the sled can touch is a real PhysX collider (the bench, the tray, the server's front round the failed drive's bay, the
bay (floor, roof, sides, back), the guards: static; the sled: its body and its tab round the slot, a rigid body); the
other drives, the server's body and the bay around the cell are visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the latch, a fixed joint world -> sled at its pose,
breakForce = the hidden hold, breakTorque = the hold x 30 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "drive-out-of-the-bay"
TITLE = "Drive out of the bay"
GOAL = "Pull the failed drive (its amber light on) out of the server's front bay onto the service tray."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 107000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · sled latch = declared joint (its hold hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the sled's latch holds."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.05, -0.85, 1.25), (0.52, 0.02, 0.86), 30.0)
PIP_OFF = (-0.10, -0.12, 0.08)
PIP_FOCAL = 45.0
PARTS = {"sled": ROOT + "/Sled"}
SEALABLE = {"sled": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
LATCH_J = ROOT + "/Mech/Latch"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

SERVER = (0.300, 0.440, 0.090)                # the server: deep (x), wide (y), tall; on feet 10 mm
FEET = 0.010
BAY_Z0 = 0.030                                # the bays' floors above the worktop
BAY_W, BAY_H, BAY_PITCH = 0.078, 0.020, 0.092
SLED = (0.120, 0.076, 0.018)                  # a sled: long (x, into the bay), wide, tall
SLED_MASS, SLED_MU = 0.30, 0.30
TAB = (0.012, 0.010, 0.002)                   # its pull tab: out from its front, wide, thick (its top flush with the sled's top)
SLOT = (0.004, 0.006, 0.005)                  # the slot through the tab: along x, along y, its middle this far out from the sled's front
TAB_MU = 0.05                                 # the tab's coated top (friction combine: min)
GUARD = (0.014, 0.012, 0.013, 0.008, 0.0015)  # a guard: out from the front, wide, tall, its inner face off the tab's middle, above the sled's top
TRAY = (0.190, 0.400, 0.006)                  # the service tray: x (out from the server's front), y, thick
HOLD = (8.0, 14.0)                            # the latch's hold (N; hidden)
OUT_TOL = {"clear_mm": 5.0, "z_mm": 1.5, "tilt_deg": 3.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    xf, yc = 0.60 + j(0.010), 0.06 + j(0.015)                   # the server's front face, its middle
    bay = int(rng.integers(0, 4))                               # the failed drive's bay (0 = the robot's right)
    hold = float(rng.uniform(*HOLD))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    zf = BT + BAY_Z0                                            # the bays' floors
    yb = yc + (bay - 1.5) * BAY_PITCH
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": round(BT + FEET + SERVER[2] + 0.08, 5),
        "server": {"front_x": round(xf, 5), "center_y": round(yc, 5), "top_z": round(BT + FEET + SERVER[2], 5),
                   "bays_y": [round(yc + (k - 1.5) * BAY_PITCH, 5) for k in range(4)], "bay_floor_z": round(zf, 5),
                   "failed_bay": bay},
        "sled": {"pos": r5([xf + SLED[0] / 2, yb, zf]), "hold_N": round(hold, 3)},
        "tray": {"x": r5([xf - TRAY[0], xf]), "center_y": round(yc, 5), "top_z": round(zf, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["sled.hold_N (how hard the sled's latch holds)"],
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


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _vbox(A, path, lo, hi, look):
    A.box(path, tuple((a + b) / 2 for a, b in zip(lo, hi)), tuple(b - a for a, b in zip(lo, hi)), look, .0005)


def tab_pieces():
    """The sled's pull tab round its slot, in the sled's frame (origin at its front bottom edge's middle, x into the bay,
    z up): a front bar, a back bar and two side bars; each (lo, hi)."""
    tx, tw, tt = TAB; sx, sw, so = SLOT; z0, z1 = SLED[2] - tt, SLED[2]
    return [((-tx, -tw / 2, z0), (-(so + sx / 2), tw / 2, z1)),                 # front bar
            ((-(so - sx / 2), -tw / 2, z0), (0.0005, tw / 2, z1)),              # back bar (into the sled's face)
            ((-(so + sx / 2), sw / 2, z0), (-(so - sx / 2), tw / 2, z1)),       # side bars
            ((-(so + sx / 2), -tw / 2, z0), (-(so - sx / 2), -sw / 2, z1))]


def add_task(A, spec):
    """The service tray, the server (its front round the failed drive's bay, that bay and the guards: static colliders;
    the rest visual), the other three drives (visual), the failed drive's sled (a rigid body)."""
    sv = spec["server"]; xf, yc = sv["front_x"], sv["center_y"]; zf = sv["bay_floor_z"]; bay = sv["failed_bay"]
    yb = sv["bays_y"][bay]; zt = BT + FEET + SERVER[2]
    P = ROOT + "/Server"; pm = A.pmat("server_steel", .35, .3)
    body = A.mat("ServerBody", (.16, .17, .19), .45, .6); bezel = A.mat("ServerBezel", (.08, .08, .09), .5, .3)
    vent = A.mat("VentDark", (.02, .02, .025), .7); steel = A.mat("BayMetal", (.55, .57, .60), .35, .85)
    # body (visual), feet, rack ears
    _vbox(A, P + "/Body", (xf + 0.002, yc - SERVER[1] / 2, BT + FEET), (xf + SERVER[0], yc + SERVER[1] / 2, zt), body)
    for sx in (0.03, SERVER[0] - 0.03):
        for sy in (-1, 1):
            A.prism(P + f"/Foot{int(sx * 100)}{'NP'[sy > 0]}", (xf + sx, yc + sy * (SERVER[1] / 2 - 0.03), BT + FEET / 2), 0.012, FEET, vent, 16)
    for sy in (-1, 1):
        _vbox(A, P + f"/Ear{'NP'[sy > 0]}", (xf - 0.004, yc + sy * SERVER[1] / 2 - (0.0 if sy > 0 else 0.018), BT + FEET),
              (xf + 0.002, yc + sy * SERVER[1] / 2 + (0.018 if sy > 0 else 0.0), zt), bezel)
    # the front panel: visual all round the bays; colliders round the failed bay's opening
    y0, y1 = yc - SERVER[1] / 2, yc + SERVER[1] / 2
    _vbox(A, P + "/FrontTop", (xf, y0, zf + BAY_H), (xf + 0.002, y1, zt), bezel)
    _vbox(A, P + "/FrontLow", (xf, y0, BT + FEET), (xf + 0.002, y1, zf), bezel)
    for k in range(7):
        _vbox(A, P + f"/Vent{k}", (xf - 0.0003, yc - 0.20 + 0.0625 * k, zf + BAY_H + 0.012), (xf, yc - 0.20 + 0.0625 * k + 0.05, zt - 0.010), vent)
    edges = [y0] + [y for k in range(4) for y in (sv["bays_y"][k] - BAY_W / 2, sv["bays_y"][k] + BAY_W / 2)] + [y1]
    for k in range(5):
        _vbox(A, P + f"/Mullion{k}", (xf, edges[2 * k], zf), (xf + 0.002, edges[2 * k + 1], zf + BAY_H), bezel)
    _hull(A, P + "/FaceTopCol", _box((xf, yb - 0.10, zf + BAY_H), (xf + 0.004, yb + 0.10, zt)), pm=pm)
    _hull(A, P + "/FaceLowCol", _box((xf, yb - 0.10, BT + FEET), (xf + 0.004, yb + 0.10, zf)), pm=pm)
    for sy in (-1, 1):
        _hull(A, P + f"/FaceSideCol{'NP'[sy > 0]}", _box((xf, yb + sy * BAY_W / 2 + (0.0 if sy > 0 else -0.02), zf),
                                                          (xf + 0.004, yb + sy * BAY_W / 2 + (0.02 if sy > 0 else 0.0), zf + BAY_H)), pm=pm)
    # the failed bay: floor, roof, sides, back (static colliders) and its dark inside (visual)
    D = SLED[0]
    _hull(A, P + "/BayFloorCol", _box((xf, yb - BAY_W / 2 - 0.002, zf - 0.004), (xf + D + 0.01, yb + BAY_W / 2 + 0.002, zf)), pm=pm)
    _hull(A, P + "/BayRoofCol", _box((xf, yb - BAY_W / 2 - 0.002, zf + BAY_H), (xf + D + 0.01, yb + BAY_W / 2 + 0.002, zf + BAY_H + 0.004)), pm=pm)
    for sy in (-1, 1):
        _hull(A, P + f"/BaySideCol{'NP'[sy > 0]}", _box((xf, yb + sy * BAY_W / 2 + (0.0 if sy > 0 else -0.003), zf),
                                                         (xf + D + 0.01, yb + sy * BAY_W / 2 + (0.003 if sy > 0 else 0.0), zf + BAY_H)), pm=pm)
    _hull(A, P + "/BayBackCol", _box((xf + D, yb - BAY_W / 2, zf), (xf + D + 0.01, yb + BAY_W / 2, zf + BAY_H)), pm=pm)
    _vbox(A, P + "/BayInside", (xf + D - 0.001, yb - BAY_W / 2, zf), (xf + D, yb + BAY_W / 2, zf + BAY_H), vent)
    _vbox(A, P + "/BayFloor", (xf + 0.002, yb - BAY_W / 2, zf - 0.001), (xf + D, yb + BAY_W / 2, zf), steel)
    # the guards beside the failed sled's tab (static)
    gx, gw, gh, gi, gz = GUARD
    for sy in (-1, 1):
        lo = (xf - gx, yb + (gi if sy > 0 else -gi - gw), zf + SLED[2] + gz); hi = (xf, yb + (gi + gw if sy > 0 else -gi), zf + SLED[2] + gz + gh)
        _vbox(A, P + f"/Guard{'NP'[sy > 0]}", lo, hi, bezel)
        _hull(A, P + f"/GuardCol{'NP'[sy > 0]}", _box(lo, hi), pm=pm)
    # the other three drives (visual: their sled fronts, tabs and green lights)
    grey = A.mat("SledGrey", (.30, .31, .33), .45, .5); tabc = A.mat("TabBlue", (.10, .30, .62), .35, .2)
    green = A.mat("LedGreen", (.1, .5, .1), .3, 0, emissive=(0.2, 3.0, 0.4)); amber = A.mat("LedAmber", (.6, .35, .0), .3, 0, emissive=(4.0, 1.9, 0.1))
    for k in range(4):
        if k == bay:
            continue
        y = sv["bays_y"][k]
        _vbox(A, P + f"/Drive{k}/Front", (xf - 0.001, y - SLED[1] / 2, zf), (xf + 0.002, y + SLED[1] / 2, zf + SLED[2]), grey)
        _vbox(A, P + f"/Drive{k}/Tab", (xf - TAB[0], y - TAB[1] / 2, zf + SLED[2] - TAB[2]), (xf, y + TAB[1] / 2, zf + SLED[2]), tabc)
        _vbox(A, P + f"/Drive{k}/Led", (xf - 0.0015, y + SLED[1] / 2 - 0.010, zf + 0.004), (xf - 0.0005, y + SLED[1] / 2 - 0.006, zf + 0.008), green)
        for sy in (-1, 1):
            _vbox(A, P + f"/Drive{k}/Guard{'NP'[sy > 0]}", (xf - gx, y + (gi if sy > 0 else -gi - gw), zf + SLED[2] + gz),
                  (xf, y + (gi + gw if sy > 0 else -gi), zf + SLED[2] + gz + gh), bezel)
    # the service tray (static), level with the bays' floors
    t = spec["tray"]; tx0, tx1 = t["x"]; ty = t["center_y"]; T = ROOT + "/Tray"
    tray = A.mat("TrayESD", (.12, .20, .18), .8); leg = A.mat("TrayLeg", (.60, .62, .64), .35, .85)
    _vbox(A, T + "/Top", (tx0, ty - TRAY[1] / 2, zf - TRAY[2]), (tx1 - 0.001, ty + TRAY[1] / 2, zf), tray)
    _hull(A, T + "/TopCol", _box((tx0, ty - TRAY[1] / 2, zf - TRAY[2]), (tx1 - 0.001, ty + TRAY[1] / 2, zf)), pm=A.pmat("tray_esd", .4, .35))
    for sx in (tx0 + 0.02, tx1 - 0.02):
        for sy in (-1, 1):
            A.box(T + f"/Leg{int(sx * 1000)}{'NP'[sy > 0]}", (sx, ty + sy * (TRAY[1] / 2 - 0.02), (BT + zf - TRAY[2]) / 2), (0.012, 0.012, zf - TRAY[2] - BT), leg, .002)
    # the failed drive's sled: a rigid body, its frame at its front bottom edge's middle
    s = spec["sled"]; PS = PARTS["sled"]; px, py, pz = s["pos"]
    S._rigid(A, PS, (float(px - SLED[0] / 2), float(py), float(pz)), 0.0, SLED_MASS)
    UsdPhysics.MassAPI(A.stage.GetPrimAtPath(PS)).CreateCenterOfMassAttr(Gf.Vec3f(SLED[0] / 2, 0.0, SLED[2] / 2))
    pm_s = A.pmat("sled_body", SLED_MU, SLED_MU - 0.05); pm_t = A.pmat("tab_coated", TAB_MU, TAB_MU, combine="min")
    _hull(A, PS + "/BodyCol", _box((0.0, -SLED[1] / 2, 0.0), (SLED[0], SLED[1] / 2, SLED[2])), pm=pm_s)
    for k, (lo, hi) in enumerate(tab_pieces()):
        _hull(A, PS + f"/TabCol{k}", _box(lo, hi), pm=pm_t, offset=0.0002)
        _vbox(A, PS + f"/Tab{k}", lo, hi, tabc)
    _vbox(A, PS + "/Body", (0.002, -SLED[1] / 2, 0.0), (SLED[0], SLED[1] / 2, SLED[2]), A.mat("DriveAlu", (.62, .64, .66), .3, .85))
    _vbox(A, PS + "/Front", (0.0, -SLED[1] / 2, 0.0), (0.002, SLED[1] / 2, SLED[2]), grey)
    _vbox(A, PS + "/Led", (-0.0005, SLED[1] / 2 - 0.010, 0.004), (0.0, SLED[1] / 2 - 0.006, 0.008), amber)
    _vbox(A, PS + "/Label", (0.030, -0.025, SLED[2]), (0.090, 0.025, SLED[2] + 0.0002), A.mat("DriveLabel", (.92, .92, .90), .5))
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PS)).CreateAngularDampingAttr(0.5)
    return {"server": P, "tray": T, "sled": PS}


def post_build(H, spec):
    """Declared mechanism: the latch, a fixed joint world -> sled at its pose (breakForce = the hidden hold, breakTorque =
    the hold x 30 mm)."""
    stage = H["stage"]; s = spec["sled"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, LATCH_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["sled"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(float(s["pos"][0] - SLED[0] / 2), float(s["pos"][1]), float(s["pos"][2])))
    k.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(s["hold_N"])); k.CreateBreakTorqueAttr(float(s["hold_N"]) * 0.030)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"latch": LATCH_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.40, -0.05, 1.40), (0.30, 0.20), 320., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Server/Guard" in p: return "guard"
    if "/Server/" in p: return "server"
    if "/Tray/" in p: return "tray"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def sled_geom(spec, st):
    """The sled: how far its front has come out of the server's front (m), its back edge in front of the server's front
    (m, > 0: clear of the bay), its bottom's middle above the tray (m), its tilt (deg), the slot's middle (world), its
    lowest corner (z)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); xf = spec["server"]["front_x"]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    back = c + R @ np.array([SLED[0], 0.0, 0.0])
    mid = c + R @ np.array([SLED[0] / 2, 0.0, 0.0])
    slot = c + R @ np.array([-SLOT[2], 0.0, SLED[2]])
    corners = [c + R @ np.array([x, y, 0.0]) for x in (0.0, SLED[0]) for y in (-SLED[1] / 2, SLED[1] / 2)]
    return {"out": float(xf - c[0]), "clear": float(xf - max(back[0], c[0])), "above_tray": float(mid[2] - spec["tray"]["top_z"]),
            "tilt": tilt, "slot": slot, "low": float(min(p[2] for p in corners))}


def extra_state(env):
    """30 Hz: sled_free (latched: it came 3 mm out), sled_out_mm (its front out of the server's front), sled_clear_mm (its
    back edge in front of the server's front), sled_above_tray_mm (its bottom's middle above the tray), sled_tilt_deg,
    sled_low_z. Events: latch_released, sled_out."""
    st = getattr(env, "_dv", None)
    if st is None:
        st = env._dv = {"free": False, "out": False}
    g = sled_geom(env.spec, env.part_state("sled"))
    if not st["free"] and g["out"] > 0.003:
        st["free"] = True
        env.event("latch_released", label="the latch let go: the sled moves")
    if not st["out"] and g["clear"] * 1000 >= OUT_TOL["clear_mm"]:
        st["out"] = True
        env.event("sled_out", label="the sled is out of the bay")
    return {"sled_free": bool(st["free"]), "sled_out_mm": round(1000 * g["out"], 2), "sled_clear_mm": round(1000 * g["clear"], 2),
            "sled_above_tray_mm": round(1000 * g["above_tray"], 3), "sled_tilt_deg": round(g["tilt"], 3), "sled_low_z": round(g["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the latch is a fixed joint world -> sled, breakForce = the hidden hold, breakTorque = the hold x 30 mm; "
                    "nothing changes it at run time. No pose writes to parts."}


def hud(env):
    try:
        g = sled_geom(env.spec, env.part_state("sled"))
        return f"Measured: sled {1000 * g['out']:.0f} mm out of the bay · {1000 * g['above_tray']:+.1f} mm above the tray · tilt {g['tilt']:.1f}°"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("sled"); g = sled_geom(sp, st)
    objs = {"sled": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                     "size_m": list(SLED), "mass_kg": SLED_MASS, "slot_center_xyz": np.round(g["slot"], 5).tolist(),
                     "slot_size_m": [SLOT[0], SLOT[1], TAB[2]], "tab_size_m": list(TAB), "tab_friction": TAB_MU,
                     "out_of_bay_m": round(g["out"], 5), "back_edge_clear_m": round(g["clear"], 5),
                     "bottom_above_tray_m": round(g["above_tray"], 5), "tilt_deg": round(g["tilt"], 3),
                     "note": "pos = its front bottom edge's middle; x runs into the bay; slot_center_xyz = the middle of the "
                             "slot's top (through the tab, 2 mm thick, its top flush with the sled's top); held by its latch "
                             "until pulled harder than it holds (not reported)"}}
    sv = sp["server"]; t = sp["tray"]
    fx = {"server": {"front_x": sv["front_x"], "center_y": sv["center_y"], "top_z": sv["top_z"], "bays_y": sv["bays_y"],
                     "bay_floor_z": sv["bay_floor_z"], "bay_size_m": [SLED[0], BAY_W, BAY_H], "failed_bay": sv["failed_bay"],
                     "guards": {"out_m": GUARD[0], "wide_m": GUARD[1], "tall_m": GUARD[2], "inner_face_off_tab_m": GUARD[3],
                                "bottom_above_sled_top_m": GUARD[4]}},
          "tray": {"x": t["x"], "center_y": t["center_y"], "top_z": t["top_z"], "size_m": list(TRAY)},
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
    sv = env.spec["server"]
    return np.array([sv["front_x"], sv["bays_y"][sv["failed_bay"]], sv["bay_floor_z"] + SLED[2]])


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "front": ((0.38, 0.06, BT + 0.16), (0.60, 0.06, BT + 0.045), 30.0),          # the server's front and its bays
        "tray": ((0.50, -0.30, BT + 0.25), (0.50, 0.06, BT + 0.03), 30.0),           # the tray, from the side
    }
