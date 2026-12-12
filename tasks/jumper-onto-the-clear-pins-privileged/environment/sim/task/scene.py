"""Scene module of the RoboDIY Exam task jumper-onto-the-clear-pins.

Clear the CMOS: move the jumper cap from pins 1-2 of the header to pins 2-3.

An electronics service cell in a warehouse bay (the ESD bench of the CPU task). On the bench lies a motherboard. Near
its edge stands a 3-pin header (2.54 mm pitch, its pins 6 mm above its plastic base) with a jumper cap on pins 1-2
(5.0 x 2.5 x 6.0 mm). The header stands in an 11 mm wide lane between a VRM heatsink (25 mm tall) and a row of
capacitors (12 mm tall). The cap's contacts grip the pins (hidden: 1.0-2.5 N). The fingertips (9 mm thick each) do not
fit into the lane beside the cap.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool or
the cap can touch is a real PhysX collider (the bench, the board, the heatsink, the capacitors, the header's base:
static; the cap: one box, a rigid body); the pins (inside the cap), the bay and the rest of the board are visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the cap's grip on the pins, a fixed joint world -> cap at its
pose, breakForce = the hidden grip, breakTorque = the grip x 5 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "jumper-onto-the-clear-pins"
TITLE = "Jumper onto the clear pins"
GOAL = "Clear the CMOS: move the jumper cap from pins 1-2 of the header to pins 2-3."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 119000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the cap's grip on the pins = declared joint (hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the jumper cap grips the pins."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.84, -0.34, 1.02), (0.57, -0.03, 0.80), 28.0)
PIP_OFF = (0.03, -0.05, 0.05)
PIP_FOCAL = 55.0
PARTS = {"cap": ROOT + "/JumperCap"}
SEALABLE = {"cap": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
GRIP_J = ROOT + "/Mech/PinGrip"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BOARD = (0.300, 0.240, 0.012)                 # the board (on its standoffs): x, y, its top above the bench
PITCH = 0.00254
BASE = (0.0025, 0.0075, 0.0025)               # the header's plastic base: x, y, tall
PIN_W, PIN_UP = 0.00064, 0.006                # a pin: square, its height above the base
CAP = (0.0025, 0.0050, 0.0060)                # the cap: x, y, tall
CAP_MASS, CAP_MU = 0.002, 0.45
LANE = 0.011                                  # the lane between the heatsink (+x) and the capacitors (-x)
SINK = (0.020, 0.060, 0.025)                  # the VRM heatsink: x, y, tall
CAPS_R, CAPS_H, CAPS_N = 0.004, 0.012, 5      # the capacitors: radius, tall, how many (along y, 10 mm apart)
GRIP = (1.0, 2.5)                             # the cap's grip (N; hidden)
ON_TOL = {"xy_mm": 0.5, "z_mm": 0.5, "turn_deg": 10.0, "tilt_deg": 5.0, "off_mm": 6.5}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.48 + j(0.012), 0.02 + j(0.015)                   # the board's middle
    hx, hy = bx + 0.10 + j(0.004), by - 0.05 + j(0.006)         # the header's middle (its pins along y)
    grip = float(rng.uniform(*GRIP))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    zb = BT + BOARD[2]; zbase = zb + BASE[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": round(zb + SINK[2] + 0.06, 5),
        "board": {"center_xy": r5([bx, by]), "top_z": round(zb, 5)},
        "header": {"center_xy": r5([hx, hy]), "base_top_z": round(zbase, 6), "pins_y": r5([hy - PITCH, hy, hy + PITCH]),
                   "pin_top_z": round(zbase + PIN_UP, 6)},
        "lane": {"x": r5([hx - LANE / 2, hx + LANE / 2]), "top_z": round(zb + SINK[2], 5)},
        "cap": {"pos": r5([hx, hy - PITCH / 2, zbase]), "grip_N": round(grip, 3)},
        "target_xy": r5([hx, hy + PITCH / 2]),
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cap.grip_N (how hard the jumper cap grips the pins)"],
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


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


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


def add_task(A, spec):
    """The board (static, with visual parts), the heatsink and the capacitors (static), the header's base (static) and
    its pins (visual), the cap (a rigid body)."""
    b = spec["board"]; bx, by = b["center_xy"]; zb = b["top_z"]; P = ROOT + "/Board"
    pm = A.pmat("board", .5, .45)
    pcb = A.mat("BoardBlack", (.04, .05, .05), .5); slot = A.mat("RamSlot", (.15, .16, .18), .5); latch = A.mat("RamLatch", (.85, .85, .82), .5)
    sock = A.mat("SocketGrey", (.55, .56, .58), .35, .7); gold = A.mat("PinGold", (.85, .68, .25), .25, .9)
    lo, hi = (bx - BOARD[0] / 2, by - BOARD[1] / 2, BT), (bx + BOARD[0] / 2, by + BOARD[1] / 2, zb)
    _hull(A, P + "/Col", _box(lo, hi), pm=pm)
    _vbox(A, P + "/PCB", (lo[0], lo[1], zb - 0.0016), hi, pcb)
    _vbox(A, P + "/Tray", (lo[0] + 0.005, lo[1] + 0.005, BT), (hi[0] - 0.005, hi[1] - 0.005, zb - 0.0016), A.mat("Standoffs", (.6, .6, .55), .4, .8))
    for k in range(4):                                        # RAM slots, the CPU socket, the I/O shield (visual)
        y = by + 0.03 + 0.012 * k
        _vbox(A, P + f"/Ram{k}", (bx - 0.10, y - 0.003, zb), (bx + 0.03, y + 0.003, zb + 0.008), slot)
        _vbox(A, P + f"/RamLatch{k}", (bx + 0.03, y - 0.003, zb), (bx + 0.036, y + 0.003, zb + 0.012), latch)
    _vbox(A, P + "/Socket", (bx - 0.06, by - 0.08, zb), (bx - 0.015, by - 0.035, zb + 0.006), sock)
    _vbox(A, P + "/IOShield", (bx - 0.14, by - 0.11, zb), (bx - 0.12, by - 0.02, zb + 0.04), A.mat("IOShield", (.70, .72, .74), .35, .8))
    _vbox(A, P + "/Battery", (bx + 0.035, by - 0.02, zb), (bx + 0.055, by, zb + 0.004), A.mat("CoinCell", (.78, .80, .82), .25, .95))
    # the lane: the VRM heatsink (+x) and the capacitor row (-x), static
    h = spec["header"]; hx, hy = h["center_xy"]
    alu = A.mat("SinkAlu", (.30, .32, .36), .35, .8); fin = A.mat("SinkFin", (.42, .44, .48), .3, .85)
    can = A.mat("CapCan", (.10, .12, .30), .35, .6); top = A.mat("CapTop", (.75, .76, .78), .3, .9)
    slo, shi = (hx + LANE / 2, hy - SINK[1] / 2, zb), (hx + LANE / 2 + SINK[0], hy + SINK[1] / 2, zb + SINK[2])
    _hull(A, P + "/SinkCol", _box(slo, shi), pm=pm); _vbox(A, P + "/Sink", slo, (shi[0], shi[1], shi[2] - 0.004), alu)
    for k in range(10):
        _vbox(A, P + f"/Fin{k}", (slo[0] + 0.001, slo[1] + 0.003 + 0.006 * k, shi[2] - 0.004), (shi[0] - 0.001, slo[1] + 0.005 + 0.006 * k, shi[2]), fin)
    for k in range(CAPS_N):
        cy = hy + (k - (CAPS_N - 1) / 2) * 0.010; cx = hx - LANE / 2 - CAPS_R
        _hull(A, P + f"/CapCol{k}", _prism(_poly(CAPS_R, 16), zb, zb + CAPS_H, cx, cy), pm=pm)
        A.prism(P + f"/CapCan{k}", (cx, cy, zb + CAPS_H / 2), CAPS_R, CAPS_H - 0.0006, can, 24)
        A.prism(P + f"/CapTop{k}", (cx, cy, zb + CAPS_H - 0.0003), CAPS_R - 0.0003, 0.0006, top, 24)
    # the header: its base (static) and its three pins (visual)
    blk = A.mat("HeaderBlack", (.03, .03, .03), .5)
    zbase = h["base_top_z"]
    blo, bhi = (hx - BASE[0] / 2, hy - BASE[1] / 2, zb), (hx + BASE[0] / 2, hy + BASE[1] / 2, zbase)
    _hull(A, P + "/HeaderCol", _box(blo, bhi), pm=A.pmat("header", .4, .35)); _vbox(A, P + "/Header", blo, bhi, blk)
    for k, py in enumerate(h["pins_y"]):
        _vbox(A, P + f"/Pin{k + 1}", (hx - PIN_W / 2, py - PIN_W / 2, zbase), (hx + PIN_W / 2, py + PIN_W / 2, zbase + PIN_UP), gold)
    white = A.mat("SilkWhite", (.92, .92, .90), .6)
    for k, py in enumerate((hy - PITCH, hy + PITCH)):           # silkscreen ticks: "1" and "3" ends
        _vbox(A, P + f"/Silk{k}", (hx - 0.0045, py - 0.0003, zb), (hx - 0.0025, py + 0.0003, zb + 0.00005), white)
    # the cap: a rigid body, its frame at its bottom's middle, its long side along y
    c = spec["cap"]; PC = PARTS["cap"]
    cp = S._rigid(A, PC, tuple(float(v) for v in c["pos"]), 0.0, CAP_MASS)
    UsdPhysics.MassAPI(cp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, CAP[2] / 2))
    UsdPhysics.MassAPI(cp).CreateDiagonalInertiaAttr(Gf.Vec3f(1.1e-8, 7.0e-9, 5.2e-9))
    pts = _box((-CAP[0] / 2, -CAP[1] / 2, 0.0), (CAP[0] / 2, CAP[1] / 2, CAP[2]))
    _hull(A, PC + "/Col", pts, pm=A.pmat("cap_plastic", CAP_MU, CAP_MU - 0.05), offset=0.0002)
    _hull(A, PC + "/Body", pts, A.mat("JumperBlue", (.10, .25, .70), .45))
    _vbox(A, PC + "/Tab", (-CAP[0] / 2 + 0.0004, -CAP[1] / 2 + 0.0008, CAP[2]), (CAP[0] / 2 - 0.0004, CAP[1] / 2 - 0.0008, CAP[2] + 0.0003), A.mat("JumperTab", (.14, .30, .78), .45))
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PC)).CreateAngularDampingAttr(1.0)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PC)).CreateLinearDampingAttr(0.5)
    return {"board": P, "cap": PC}


def post_build(H, spec):
    """Declared mechanism: the cap's grip on the pins, a fixed joint world -> cap at its pose (breakForce = the hidden
    grip, breakTorque = the grip x 5 mm)."""
    stage = H["stage"]; c = spec["cap"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, GRIP_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["cap"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in c["pos"]])); k.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(c["grip_N"])); k.CreateBreakTorqueAttr(float(c["grip_N"]) * 0.005)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"pin_grip": GRIP_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.40, -0.05, 1.40), (0.30, 0.20), 320., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Board" in p: return "board"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])




def cap_geom(spec, st):
    """The cap: its bottom's middle, its turn from the header's line (deg, 0-90), its tilt (deg), its bottom above the
    header's base (m), its middle's distance from pins 2-3's middle and from pins 1-2's (m)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    ly = R[:, 1]; turn = math.degrees(math.atan2(abs(ly[0]), abs(ly[1])))
    h = spec["header"]; t = spec["target_xy"]; s = spec["cap"]["pos"]
    return {"c": c, "turn": turn, "tilt": tilt, "up": float(c[2] - h["base_top_z"]),
            "to_target": float(math.hypot(c[0] - t[0], c[1] - t[1])), "to_start": float(math.hypot(c[0] - s[0], c[1] - s[1]))}


def seated(g):
    return (g["to_target"] * 1000 <= ON_TOL["xy_mm"] and abs(g["up"]) * 1000 <= ON_TOL["z_mm"] and g["turn"] <= ON_TOL["turn_deg"]
            and g["tilt"] <= ON_TOL["tilt_deg"])


def extra_state(env):
    """30 Hz: cap_free (latched: it rose 1 mm), cap_off_pins (latched: its bottom rose 6.5 mm above the base, clear of
    the pins' tops), cap_on_target (seated on pins 2-3: its middle within 0.5 mm of theirs, its bottom within 0.5 mm of
    the base, turned within 10 deg of the header's line, tilted at most 5 deg), cap_target_mm, cap_up_mm, cap_turn_deg.
    Events: cap_free, cap_off_pins, cap_on_target."""
    st = getattr(env, "_jc", None)
    if st is None:
        st = env._jc = {"free": False, "off": False, "on": False}
    g = cap_geom(env.spec, env.part_state("cap"))
    if not st["free"] and g["up"] > 0.001:
        st["free"] = True
        env.event("cap_free", label="the cap lets go of the pins")
    if not st["off"] and g["up"] * 1000 > ON_TOL["off_mm"]:
        st["off"] = True
        env.event("cap_off_pins", label="the cap is off the pins")
    on = seated(g)
    if not st["on"] and on and st["off"]:
        st["on"] = True
        env.event("cap_on_target", label="the cap sits on pins 2-3")
    return {"cap_free": bool(st["free"]), "cap_off_pins": bool(st["off"]), "cap_on_target": bool(on), "cap_target_mm": round(1000 * g["to_target"], 3),
            "cap_up_mm": round(1000 * g["up"], 3), "cap_turn_deg": round(g["turn"], 2), "cap_tilt_deg": round(g["tilt"], 2)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the cap's grip on the pins is a fixed joint world -> cap, breakForce = the hidden grip, breakTorque = the "
                    "grip x 5 mm; nothing changes it at run time. The pins are visual (inside the cap); seating is judged by "
                    "the cap's pose on the header (within 0.5 mm), after it has been lifted clear of the pins' tops."}


def hud(env):
    try:
        g = cap_geom(env.spec, env.part_state("cap"))
        return f"Measured: cap {1000 * g['to_target']:.2f} mm from pins 2-3 · {1000 * g['up']:+.1f} mm above the base · turned {g['turn']:.0f}°"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("cap"); g = cap_geom(sp, st); R = _R(st["quat_wxyz"])
    objs = {"jumper_cap": {"pos": np.round(st["pos"], 6).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                           "long_axis_xyz": np.round(R[:, 1], 4).tolist(), "size_m": list(CAP), "mass_kg": CAP_MASS,
                           "bottom_above_base_m": round(g["up"], 6), "off_target_m": round(g["to_target"], 6),
                           "note": "pos = its bottom's middle; its long side (5.0 mm) along long_axis_xyz; it grips the pins it "
                                   "sits on until pulled harder than it grips (not reported); the pins stand 6 mm above the base"}}
    h = sp["header"]; ln = sp["lane"]
    fx = {"header": {"center_xy": h["center_xy"], "pins_y": h["pins_y"], "pins_x": h["center_xy"][0], "base_top_z": h["base_top_z"],
                     "pin_top_z": h["pin_top_z"], "pitch_m": PITCH, "target_xy": sp["target_xy"],
                     "note": "three pins along y (pin 1 at the lowest y); target_xy = the middle between pins 2 and 3"},
          "lane": {"x": ln["x"], "top_z": ln["top_z"], "note": "between the VRM heatsink (+x, 25 mm tall) and the capacitors (-x, 12 mm tall)"},
          "board_top_z": sp["board"]["top_z"], "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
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
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "header_top": ((0.585, -0.04, BT + 0.25), (0.58, -0.03, BT + 0.012), 30.0),
        "header_side": ((0.50, -0.16, BT + 0.10), (0.58, -0.03, BT + 0.015), 45.0),
    }
