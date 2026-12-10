"""Scene module of the RoboDIY Exam task chip-out-of-the-socket.

Pull the microcontroller chip out of its socket on the circuit board, straight and level so that no pin bends, and lay
it on the anti-static foam.

An electronics service cell in a warehouse bay (the ESD bench of the reset task). On the bench a circuit board stands
on four 10 mm standoffs; in the middle of a crowded row of chips, a DIP-28 microcontroller (35.6 x 7.6 x 3.5 mm) sits in
its socket: two more chips in sockets 5.4 mm away along its long sides, and a tall capacitor 5 mm from each end. The
socket has a notch under each end of the chip (8 mm wide, 3 mm deep). How hard the 28 pins grip the socket is hidden.
The stock fingertips (9 mm thick, 26 mm wide) fit neither the gaps beside the chip nor those at its ends. A black
anti-static foam pad lies on the bench.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool
can touch is a real PhysX collider (board, sockets with their end notches, the neighbouring chips, the capacitors, the
chip, the foam); the bay around the cell is visual only. Board, sockets, neighbours, capacitors and foam are static; the
chip is a free rigid body (its mass raised to 10 g and its inertia to 1e-6 kg m2 for solver stability).

Declared mechanism (DECLARED_JOINTS: /World/Cell/Retention/): the pins' grip in the socket is a breakable D6 joint
between the world and the chip at its seated pose: it holds the chip's centre in place sideways and resists lifting
(transZ limits -0.001 .. 0); it leaves the chip free to tilt (a chip pried up at one end pivots: its pins bend); PhysX
breaks it when the pull exceeds the hidden force (10-20 N).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "chip-out-of-the-socket"
TITLE = "Pull the chip out of its socket"
GOAL = "Pull the microcontroller chip out of its socket on the circuit board, straight and level so that no pin bends, and lay it on the anti-static foam."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 29000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · pin grip = declared breakable joint (pull-out force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the pins grip the socket."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.30), (0.42, -0.04, 0.82), 30.0)
PIP_OFF = (0.08, -0.10, 0.07)
PIP_FOCAL = 60.0
PARTS = {"chip": ROOT + "/Chip"}
SEALABLE = {"chip": True}
DECLARED_JOINTS = [ROOT + "/Retention/"]
PIN_J = ROOT + "/Retention/pins"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BOARD = (0.160, 0.110, 0.0016)                # circuit board (local x along the chips)
STANDOFF = 0.010
CHIP = (0.0356, 0.0076, 0.0035)               # DIP-28 body
CHIP_MASS, CHIP_I = 0.010, 1e-6
SOCKET = (0.0386, 0.0100, 0.0040)             # socket body
NOTCH_W, NOTCH_D, NOTCH_IN = 0.008, 0.003, 0.002   # end notch: width, depth, how far it reaches under the chip
ROW_DY = 0.013                                # the neighbouring sockets' centres, either side
CAP_R, CAP_H, CAP_GAP = 0.004, 0.012, 0.005   # capacitors: radius, height, gap to the chip's ends
FOAM = (0.080, 0.060, 0.010)
BENT_DEG, BENT_MM = 8.0, 3.0                  # tilted more than this while less than this out: the pins bend


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by, byaw = 0.46 + j(0.020), 0.06 + j(0.030), j(15.0)
    off = j(0.012)                            # the chip's socket along the board
    fx, fy, fyaw = 0.40 + j(0.020), -0.24 + j(0.030), j(10.0)
    pull_N = float(rng.uniform(10.0, 20.0))   # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    btop = BT + STANDOFF + BOARD[2]
    ox, oy = _rot(byaw, off, 0.0)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": btop + CAP_H + 0.05,
        "board": {"center_xy": r5([bx, by]), "yaw_deg": round(byaw, 3), "size": list(BOARD), "top_z": round(btop, 5)},
        "socket": {"center_xy": r5([bx + ox, by + oy]), "size": list(SOCKET), "top_z": round(btop + SOCKET[2], 5), "local_x": round(off, 5)},
        "chip": {"center_xy": r5([bx + ox, by + oy]), "yaw_deg": round(byaw, 3), "size": list(CHIP), "mass": CHIP_MASS, "mu": 0.5,
                 "bottom_z": round(btop + SOCKET[2], 5), "pull_out_force_N": round(pull_N, 4)},
        "foam": {"center_xy": r5([fx, fy]), "yaw_deg": round(fyaw, 3), "size": list(FOAM), "top_z": round(BT + FOAM[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["chip.pull_out_force_N (how hard the pins grip the socket)"],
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
def _chip_visual(A, path, mat_body, mat_pin, z0, dip=True):
    """A DIP-28 body (centred on the local origin, its underside at z0) with its two rows of 14 bent pins."""
    L, W, H = CHIP
    A.box(path + "/Body", (0, 0, z0 + H / 2), (L, W, H), mat_body, .0004)
    A.prism(path + "/Mark", (-L / 2 + 0.0025, 0, z0 + H + 0.00002), 0.0009, 0.00004, A.mat("ChipMark", (.25, .25, .27), .5), 12)
    if dip:
        for side in (-1, 1):
            for k in range(14):
                x = (k - 6.5) * 0.00254
                A.box(path + f"/Pin{'N' if side < 0 else 'P'}{k:02d}", (x, side * (W / 2 + 0.0004), z0 + 0.0006), (0.0005, 0.0008, 0.0012), mat_pin, .0001)


def _socket(A, path, cx, z0, mat, pm, notches=True):
    """A DIP socket body on the board (local x along it), with a notch under each end of the chip when `notches`."""
    L, W, H = SOCKET; c = CHIP[0] / 2 - NOTCH_IN
    parts = [("Core", (cx, 0, z0 + H / 2), (2 * c, W, H))] if notches else [("Core", (cx, 0, z0 + H / 2), (L, W, H))]
    if notches:
        e = L / 2 - c
        for s, nm_ in ((-1, "N"), (1, "P")):
            xe = cx + s * (c + e / 2)
            parts += [(f"End{nm_}Floor", (xe, 0, z0 + (H - NOTCH_D) / 2), (e, NOTCH_W, H - NOTCH_D)),
                      (f"End{nm_}SideA", (xe, (W + NOTCH_W) / 4, z0 + H / 2), (e, (W - NOTCH_W) / 2, H)),
                      (f"End{nm_}SideB", (xe, -(W + NOTCH_W) / 4, z0 + H / 2), (e, (W - NOTCH_W) / 2, H))]
    for nm_, ctr, sz in parts:
        A.box(path + "/" + nm_, ctr, sz, mat, .0003)
        A.collider_box(path + "/Col" + nm_, ctr, sz, pm, .0005)


def add_task(A, spec):
    b = spec["board"]; bx, by = b["center_xy"]; yaw = b["yaw_deg"]; BX, BY, BZ = BOARD
    green = A.mat("PCBGreen", (.05, .30, .14), .45, .1)
    silk = A.mat("SilkWhite", (.90, .90, .86), .6)
    brass = A.mat("StandoffBrass", (.75, .62, .30), .3, .9)
    black = A.mat("SocketBlack", (.04, .04, .045), .55)
    epoxy = A.mat("ChipEpoxy", (.06, .06, .07), .35)
    tin = A.mat("PinTin", (.78, .79, .80), .25, .95)
    pm_b = A.pmat("pcb", .5, .45); pm_s = A.pmat("socket_pbt", .45, .4)
    PB = ROOT + "/Board"
    A.xform(PB, (bx, by, BT), yaw)
    zt = STANDOFF + BZ                                                    # the board's top, above the worktop
    A.box(PB + "/PCB", (0, 0, STANDOFF + BZ / 2), (BX, BY, BZ), green, .0005)
    A.collider_box(PB + "/ColPCB", (0, 0, STANDOFF + BZ / 2), (BX, BY, BZ), pm_b)
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.prism(PB + f"/Standoff{sx + 1}{sy + 1}", (sx * (BX / 2 - 0.006), sy * (BY / 2 - 0.006), STANDOFF / 2), 0.0025, STANDOFF, brass, 6)
    off = spec["socket"]["local_x"]
    _socket(A, PB + "/Socket", off, zt, black, pm_s)
    for k, dy in enumerate((-ROW_DY, ROW_DY)):                           # the neighbouring sockets and their chips
        P = PB + f"/Row{k}"
        A.xform(P, (0, dy, 0), 0.0)
        _socket(A, P + "/Socket", off, zt, black, pm_s, notches=False)
        _chip_visual(A, P + "/Chip", epoxy, tin, zt + SOCKET[2])
        A.collider_box(P + "/ColChip", (off, 0, zt + SOCKET[2] + CHIP[2] / 2), CHIP, pm_s, .0005)
    blue = A.mat("CapSleeveBlue", (.08, .18, .55), .4); alu = A.mat("CapTopAlu", (.75, .76, .78), .25, .9)
    for s in (-1, 1):                                                      # the electrolytic capacitors at the chip's ends
        cx = off + s * (CHIP[0] / 2 + CAP_GAP + CAP_R)
        p = A.prism(PB + f"/Cap{'N' if s < 0 else 'P'}", (cx, 0, zt + CAP_H / 2), CAP_R, CAP_H, blue, 24)
        A.make_collider(p, pm_s, .0005)
        A.prism(PB + f"/Cap{'N' if s < 0 else 'P'}Top", (cx, 0, zt + CAP_H + 0.0001), CAP_R * 0.9, 0.0002, alu, 24)
    # visual detail away from the chip: resistors, a pin header, silkscreen
    beige = A.mat("ResistorBeige", (.80, .70, .52), .5)
    for k in range(6):
        A.box(PB + f"/R{k}", (-0.060 + 0.010 * k, -0.040, zt + 0.0012), (0.0062, 0.0024, 0.0024), beige, .0008)
    A.box(PB + "/Header", (0.050, 0.042, zt + 0.0042), (0.040, 0.0025, 0.0085), black, .0003)
    A.box(PB + "/Silk", (off, -0.0075, zt + 0.00002), (CHIP[0], 0.0004, 0.00004), silk, .00001)
    # the chip: a free body seated on its socket (post_build holds it by its pins)
    c = spec["chip"]; cx, cy = c["center_xy"]
    prim = S.rigid(A, PARTS["chip"], (cx, cy, c["bottom_z"]), c["yaw_deg"], c["mass"])
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(CHIP_I, CHIP_I, CHIP_I))
    _chip_visual(A, PARTS["chip"], epoxy, tin, 0.0)
    A.box(PARTS["chip"] + "/Label", (0.002, 0, CHIP[2] + 0.00003), (0.018, 0.003, 0.00005), A.mat("ChipLabel", (.70, .70, .70), .6), .00001)
    A.collider_box(PARTS["chip"] + "/Col", (0, 0, CHIP[2] / 2), CHIP, A.pmat("chip_epoxy", c["mu"], c["mu"] - .1), .0004)
    # the anti-static foam pad (static)
    f = spec["foam"]; fx, fy = f["center_xy"]
    A.xform(ROOT + "/Foam", (fx, fy, BT), f["yaw_deg"])
    A.box(ROOT + "/Foam/Pad", (0, 0, FOAM[2] / 2), FOAM, A.mat("FoamBlack", (.03, .03, .035), .95), .002)
    A.collider_box(ROOT + "/Foam/Col", (0, 0, FOAM[2] / 2), FOAM, A.pmat("foam", .8, .7))
    return {"board": PB, "chip": PARTS["chip"], "foam": ROOT + "/Foam"}


def post_build(H, spec):
    """Declared mechanism: the pins' grip = a breakable D6 joint between the world and the chip at its seated pose: it
    holds the chip's centre sideways (transX, transY locked) and resists lifting (transZ -0.001 .. 0); rotation is
    free, so a chip pried up at one end pivots; PhysX breaks it when its constraint force exceeds the hidden force."""
    stage = H["stage"]; c = spec["chip"]; cx, cy = c["center_xy"]; yaw = math.radians(c["yaw_deg"])
    UsdGeom.Scope.Define(stage, ROOT + "/Retention")
    j = UsdPhysics.Joint.Define(stage, PIN_J)
    j.GetBody1Rel().SetTargets([Sdf.Path(PARTS["chip"])])
    prim = j.GetPrim()
    for ax, lo, hi in (("transX", 0.0, 0.0), ("transY", 0.0, 0.0), ("transZ", -0.001, 0.0)):
        la = UsdPhysics.LimitAPI.Apply(prim, ax); la.CreateLowAttr(lo); la.CreateHighAttr(hi)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    q = Gf.Quatf(float(math.cos(yaw / 2)), 0.0, 0.0, float(math.sin(yaw / 2)))
    j.CreateLocalPos0Attr(Gf.Vec3f(float(cx), float(cy), float(c["bottom_z"]))); j.CreateLocalRot0Attr(q)
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateBreakForceAttr(float(c["pull_out_force_N"])); j.CreateBreakTorqueAttr(1.0e4)
    j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
    return {"pins": PIN_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Board" in p: return "board"
    if "/Foam" in p: return "foam"
    if "/Bench/" in p: return "bench_mat"
    return None


def _tilt(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def _up_mm(env):
    return 1000.0 * (float(env.part_state("chip")["pos"][2]) - env.spec["chip"]["bottom_z"])


def extra_state(env):
    """30 Hz: how far the chip's underside has come up off the socket (chip_up_mm); its tilt; pins_bent once it has
    tilted more than 8 deg while less than 3 mm out (event pins_bent)."""
    st = getattr(env, "_cp", None)
    if st is None:
        st = env._cp = {"bent": False, "freed": False}
    s = env.part_state("chip"); up = _up_mm(env); tl = _tilt(s["quat_wxyz"])
    if not st["freed"] and up > 0.5:
        st["freed"] = True
        env.event("pins_released", up_mm=round(up, 2), label="declared: the pins let go of the socket")
    so = env.spec["socket"]["center_xy"]; over = math.hypot(float(s["pos"][0]) - so[0], float(s["pos"][1]) - so[1]) < 0.010
    if not st["bent"] and over and up < BENT_MM and tl > BENT_DEG:
        st["bent"] = True
        env.event("pins_bent", up_mm=round(up, 2), tilt_deg=round(tl, 2), label="the chip tilted in its socket: its pins bend")
    return {"chip_up_mm": round(up, 2), "chip_tilt_deg": round(tl, 2), "pins_bent": bool(st["bent"])}


def hud(env):
    try:
        st = getattr(env, "_cp", None) or {}
        return (f"Measured: chip {_up_mm(env):+.1f} mm off its socket, tilted {_tilt(env.part_state('chip')['quat_wxyz']):.1f} deg"
                f"{' · PINS BENT' if st.get('bent') else ''}")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; c = sp["chip"]; b = sp["board"]; so = sp["socket"]; f = sp["foam"]
    st = env.part_state("chip")
    objs = {"chip": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(), "size_m": list(CHIP),
                     "mass_kg": c["mass"],
                     "note": "pos = the centre of the chip's underside; local x along its 35.6 mm length (its 28 pins along its long "
                             "sides go down into the socket); tilted more than 8 deg while less than 3 mm out, its pins bend"}}
    fx = {"board": {"center_xy": b["center_xy"], "yaw_deg": b["yaw_deg"], "size_m": list(BOARD), "top_z": b["top_z"],
                    "note": "fixed on its standoffs; local x along the row of chips"},
          "socket": {"center_xy": so["center_xy"], "size_m": list(SOCKET), "top_z": so["top_z"],
                     "end_notches": {"width_m": NOTCH_W, "depth_m": NOTCH_D, "under_chip_m": NOTCH_IN,
                                     "note": "under each end of the chip the socket is cut away 8 mm wide, 3 mm deep, reaching 2 mm under the chip"}},
          "neighbours": {"note": "a chip in a socket 13 mm either side of it (5.4 mm gaps between the chips), and a capacitor "
                                 "(8 mm across, 12 mm tall) 5 mm beyond each end of the chip, on its long axis"},
          "pins": {"note": "the pins grip the socket: pulled straight up the chip comes free above a force that is not reported"},
          "foam": {"center_xy": f["center_xy"], "yaw_deg": f["yaw_deg"], "size_m": list(FOAM), "top_z": f["top_z"]},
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
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a service cell would have them; they do not follow
    the seed. The wrist camera on the hand is added by the platform."""
    t = BT + STANDOFF + BOARD[2]
    return {
        "overview": MAIN_CAM,
        "board": ((0.58, -0.14, t + 0.25), (0.46, 0.06, t), 30.0),          # from above, onto the board
        "socket": ((0.50, -0.06, t + 0.10), (0.46, 0.06, t + 0.004), 45.0),  # close, onto the chip and its neighbours
    }
