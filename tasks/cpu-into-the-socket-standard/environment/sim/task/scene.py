"""Scene module of the RoboDIY Exam task cpu-into-the-socket.

Set the CPU into the motherboard's socket, its gold triangle on the socket's marked corner, and close the load plate.

An electronics service cell in a warehouse bay (the ESD bench of the fuse-holder task). A motherboard lies on an
anti-static foam pad on the bench; on it an LGA socket: a recess 45.6 x 38.1 mm, 2 mm deep over its pin bed, with two
keys on its long sides near its marked (-x) end, and a hinged load plate (a steel frame) standing open past vertical at
its +x end. In a two-pocket plastic tray beside it lies a CPU (45 x 37.5 mm, a 1.2 mm substrate with notches for the
keys, a 30 x 29 mm heat spreader 3 mm tall on it, 35 g): flush with the tray's top, 0.4 mm from its pocket's walls, so
there is nothing to pinch; turned either way in its pocket (its gold triangle toward -x or +x). Its pocket's foam grips
it until it is pulled harder than that (hidden: 2-5 N). In the socket it drops in only turned the right way (the keys
in its notches); turned the wrong way it sits on the keys.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool,
the CPU or the plate can touch is a real PhysX collider (the bench, the board, the socket's walls, keys and pin bed, the
tray: static; the CPU and the load plate: rigid bodies); the bay around the cell is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/): the tray's grip, a D6 joint world -> CPU (rotations locked,
x and y left to the pocket, z limited to 0..10 mm down: only a pull up loads it) breaking at the hidden grip plus the
CPU's weight; the load plate's hinge, a revolute joint world -> plate about y, -1 (closed, on
the socket's walls) to 110 deg (open).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "cpu-into-the-socket"
TITLE = "CPU into the socket"
GOAL = "Set the CPU into the motherboard's socket, its gold triangle on the socket's marked corner, and close the socket's load plate."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 85000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the tray's grip = declared joint (its strength hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the tray's foam grips the CPU."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.25, -0.80, 1.25), (0.44, -0.05, 0.82), 30.0)
PIP_OFF = (0.08, -0.10, 0.07)
PIP_FOCAL = 60.0
PARTS = {"cpu": ROOT + "/CPU", "plate": ROOT + "/LoadPlate"}
SEALABLE = {"cpu": True, "plate": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
GRIP_J = ROOT + "/Mech/TrayGrip"
HINGE_J = ROOT + "/Mech/PlateHinge"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BOARD = (0.305, 0.244, 0.0016)                # the motherboard
FOAM = 0.010                                  # the foam pad under it
SUB = (0.045, 0.0375, 0.0012)                 # the CPU's substrate
IHS = (0.030, 0.029, 0.0030)                  # its heat spreader
NOTCH = (0.0075, 0.0036, 0.0018)              # its notches: from its -x end, long (x), deep (y)
CPU_MASS, CPU_MU = 0.035, 0.4
REC = (0.0456, 0.0381, 0.002, 0.002)          # the socket's recess: x, y, its pin bed's height above the board, its walls above the bed
SOCK_W = 0.006                                # the socket's walls round the recess
KEY = (0.0081, 0.0030, 0.0015)                # its keys: from the recess's -x end, long (x), out of the wall (y)
PLATE = (0.050, 0.046, 0.0012)                # the load plate: x (from its hinge), y, thick
WINDOW = (0.032, 0.031)                       # its window (over the heat spreader)
HINGE_OUT = 0.0025                            # the hinge axis beyond the recess's +x end
PLATE_MASS, OPEN_DEG = 0.040, 110.0
TRAY = (0.130, 0.072, 0.0072)                 # the CPU tray: x, y, height
POCKET = (0.0458, 0.0383, 0.0042)             # its pockets: x, y, deep (the CPU's top flush with the tray's top)
GRIP = (2.0, 5.0)                             # the tray's grip on the CPU (N; hidden)


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.50 + j(0.015), 0.06 + j(0.015)                    # the board's middle
    tx, ty = 0.47 + j(0.010), -0.20 + j(0.010)                   # the tray's middle
    flip = bool(rng.uniform() < 0.5)                             # the CPU turned in its pocket (its triangle toward +x)
    grip = float(rng.uniform(*GRIP))                             # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    zb = BT + FOAM + BOARD[2]
    sx, sy = bx - 0.045, by + 0.020                              # the socket's middle (on the board)
    zh = zb + REC[2] + REC[3] + PLATE[2] / 2                     # the hinge axis (the closed plate's middle plane, on the walls)
    pk = tx - TRAY[0] / 4                                        # the CPU's pocket (the tray's -x one)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": BT + 0.15,
        "board": {"center_xy": r5([bx, by]), "size": list(BOARD), "top_z": round(zb, 5)},
        "socket": {"center_xy": r5([sx, sy]), "recess": list(REC[:2]), "bed_z": round(zb + REC[2], 5), "wall_top_z": round(zb + REC[2] + REC[3], 5),
                   "key": list(KEY), "marked_end": "-x", "hinge_xz": r5([sx + REC[0] / 2 + HINGE_OUT, zh]), "plate": list(PLATE),
                   "window": list(WINDOW), "open_deg": OPEN_DEG},
        "tray": {"center_xy": r5([tx, ty]), "size": list(TRAY), "top_z": round(BT + TRAY[2], 5), "pockets_x": r5([pk, tx + TRAY[0] / 4]),
                 "pocket": list(POCKET), "floor_z": round(BT + TRAY[2] - POCKET[2], 5)},
        "cpu": {"center_xy": r5([pk, ty]), "yaw_deg": 180.0 if flip else 0.0, "substrate": list(SUB), "ihs": list(IHS), "notch": list(NOTCH),
                "mass": CPU_MASS, "grip_N": round(grip, 3)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cpu.grip_N (how hard the tray's foam grips the CPU)"],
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
def _cpu_boxes():
    """The CPU's colliders in its own frame (origin = the middle of its underside; x along its 45 mm, the notches and
    the gold triangle at its -x end): the substrate as five boxes round the two notches, the heat spreader."""
    L, W, T = SUB; n0, nl, nd = NOTCH; x0, x1 = -L / 2 + n0, -L / 2 + n0 + nl
    out = [((0.0, 0.0, T / 2), (L, W - 2 * nd, T))]
    for s_ in (-1, 1):
        yc = s_ * (W / 2 - nd / 2)
        out.append((((-L / 2 + x0) / 2, yc, T / 2), (x0 + L / 2, nd, T)))
        out.append((((x1 + L / 2) / 2, yc, T / 2), (L / 2 - x1, nd, T)))
    out.append(((0.0, 0.0, T + IHS[2] / 2), IHS))
    return out


def add_task(A, spec):
    """The board on its foam pad (static; its furniture visual), the socket (static: the pin bed, the walls round the
    recess, the two keys), the load plate (a rigid body on its hinge, origin = the hinge axis: a frame round a window;
    its tongue and the socket's lever visual), the CPU tray (static: a block with two pockets), the CPU (a rigid body,
    origin = the middle of its underside; its gold triangle and label visual)."""
    b = spec["board"]; bx, by = b["center_xy"]; zb = b["top_z"]
    P = ROOT + "/Board"
    A.box(P + "/Foam", (bx, by, BT + FOAM / 2), (BOARD[0] + 0.02, BOARD[1] + 0.02, FOAM), A.mat("FoamPink", (.80, .45, .55), .95), .002)
    A.box(P + "/PCB", (bx, by, zb - BOARD[2] / 2), BOARD, A.mat("MoboBlack", (.06, .07, .08), .5, .2), .0005)
    A.collider_box(P + "/BoardCol", (bx, by, (BT + zb) / 2), (BOARD[0], BOARD[1], zb - BT), A.pmat("board", .5, .45), .0004)
    dark = A.mat("SlotBlack", (.04, .04, .045), .45); alu = A.mat("HeatsinkAlu", (.62, .64, .66), .35, .8)
    for k in range(4):                                                  # RAM slots, VRM heatsinks, chipset, PCIe slots (visual)
        A.box(P + f"/DIMM{k}", (bx + 0.035 + 0.009 * k, by + 0.02, zb + 0.004), (0.004, 0.135, 0.008), dark, .0005)
    A.box(P + "/VRM_A", (bx - 0.045, by + 0.085, zb + 0.012), (0.08, 0.02, 0.024), alu, .002)
    A.box(P + "/VRM_B", (bx - 0.105, by + 0.020, zb + 0.012), (0.02, 0.09, 0.024), alu, .002)
    A.box(P + "/Chipset", (bx + 0.06, by - 0.07, zb + 0.004), (0.04, 0.04, 0.008), alu, .002)
    for k in range(2):
        A.box(P + f"/PCIe{k}", (bx - 0.03, by - 0.055 - 0.04 * k, zb + 0.005), (0.09, 0.008, 0.010), dark, .0005)
    # the socket
    s = spec["socket"]; sx, sy = s["center_xy"]; bed = s["bed_z"]; wt = s["wall_top_z"]; rx, ry = REC[0] / 2, REC[1] / 2
    Sk = ROOT + "/Socket"; ps = A.pmat("socket", .4, .35); body = A.mat("SocketBeige", (.80, .74, .60), .55)
    A.box(Sk + "/Bed", (sx, sy, (zb + bed) / 2), (REC[0], REC[1], bed - zb), A.mat("PinBed", (.75, .62, .30), .3, .8), .0002)
    A.collider_box(Sk + "/BedCol", (sx, sy, (zb + bed) / 2), (REC[0], REC[1], bed - zb), ps, .0003)
    walls = [("WallXM", (sx - rx - SOCK_W / 2, sy), (SOCK_W, REC[1] + 2 * SOCK_W)), ("WallXP", (sx + rx + SOCK_W / 2, sy), (SOCK_W, REC[1] + 2 * SOCK_W)),
             ("WallYM", (sx, sy - ry - SOCK_W / 2), (REC[0], SOCK_W)), ("WallYP", (sx, sy + ry + SOCK_W / 2), (REC[0], SOCK_W))]
    for n_, (cx_, cy_), (wx, wy) in walls:
        A.box(Sk + "/" + n_, (cx_, cy_, (zb + wt) / 2), (wx, wy, wt - zb), body, .0005)
        A.collider_box(Sk + "/" + n_ + "Col", (cx_, cy_, (zb + wt) / 2), (wx, wy, wt - zb), ps, .0003)
    k0, kl, kd = KEY
    for s_ in (-1, 1):
        kc = (sx - rx + k0 + kl / 2, sy + s_ * (ry - kd / 2), (bed + wt) / 2)
        A.box(Sk + f"/Key{'P' if s_ > 0 else 'M'}", kc, (kl, kd, wt - bed), body, .0002)
        A.collider_box(Sk + f"/Key{'P' if s_ > 0 else 'M'}Col", kc, (kl, kd, wt - bed), ps, .0002)
    A.box(Sk + "/Mark", (sx - rx - SOCK_W / 2, sy - ry - SOCK_W / 2, wt + 0.0002), (0.004, 0.004, 0.0004), A.mat("MarkGold", (.95, .75, .20), .3, .8), .0001)
    hx, hz = s["hinge_xz"]
    A.prism(Sk + "/HingeBarrel", (hx, sy, hz), 0.0016, REC[1] + 0.006, A.mat("HingeSteel", (.70, .71, .72), .3, .9), 16, axis="Y")
    A.box(Sk + "/Lever", (sx, sy - ry - SOCK_W - 0.004, wt + 0.002), (0.060, 0.002, 0.002), A.mat("LeverSteel", (.75, .76, .77), .3, .9), .0005)
    A.box(Sk + "/LeverHook", (sx - 0.032, sy - ry - SOCK_W - 0.004, wt + 0.006), (0.004, 0.002, 0.010), A.mat("LeverSteel", (.75, .76, .77), .3, .9), .0005)
    # the load plate (origin = the hinge axis; closed it lies along -x)
    Pl = PARTS["plate"]; L, Wp, Tp = PLATE; wx_, wy_ = WINDOW[0] / 2, WINDOW[1] / 2; xc = -(hx - sx)     # the window's middle (plate frame)
    pr = S._rigid(A, Pl, (hx, sy, hz), 0.0, PLATE_MASS)
    UsdGeom.XformCommonAPI(pr).SetRotate(Gf.Vec3f(0.0, float(OPEN_DEG), 0.0))   # open: its free end up, past vertical (+x)
    PhysxSchema.PhysxRigidBodyAPI(pr).CreateAngularDampingAttr(2.0)
    steel = A.mat("PlateSteel", (.72, .73, .75), .3, .9); pp = A.pmat("plate", .4, .35)
    bars = [("BarXM", ((-L + (xc - wx_)) / 2, 0.0), (xc - wx_ + L, Wp)), ("BarXP", (((xc + wx_) + 0.0) / 2, 0.0), (-(xc + wx_), Wp)),
            ("BarYM", (xc, -(wy_ + Wp / 2) / 2), (2 * wx_, Wp / 2 - wy_)), ("BarYP", (xc, (wy_ + Wp / 2) / 2), (2 * wx_, Wp / 2 - wy_))]
    for n_, (cx_, cy_), (sx_, sy_) in bars:
        A.box(Pl + "/" + n_, (cx_, cy_, 0.0), (sx_, sy_, Tp), steel, .0003)
        A.collider_box(Pl + "/" + n_ + "Col", (cx_, cy_, 0.0), (sx_, sy_, Tp), pp, .0002)
    A.box(Pl + "/Tongue", (-L - 0.004, 0.0, 0.0), (0.008, 0.012, Tp), steel, .0003)
    # the CPU tray
    t = spec["tray"]; tx, ty = t["center_xy"]; ttop = t["top_z"]; fl = t["floor_z"]; Tx, Ty, Th = TRAY; px_, py_ = POCKET[0] / 2, POCKET[1] / 2
    Tr = ROOT + "/Tray"; tm = A.mat("TrayBlack", (.08, .08, .09), .6); pt = A.pmat("tray", .5, .45)
    A.collider_box(Tr + "/BaseCol", (tx, ty, (BT + fl) / 2), (Tx, Ty, fl - BT), pt, .0004)
    A.box(Tr + "/Base", (tx, ty, (BT + fl) / 2), (Tx, Ty, fl - BT), tm, .001)
    xs = [tx - Tx / 2] + sum([[p - px_, p + px_] for p in t["pockets_x"]], []) + [tx + Tx / 2]
    for k in range(0, len(xs), 2):                                     # the bars across between the pockets
        if xs[k + 1] - xs[k] > 1e-6:
            c_ = ((xs[k] + xs[k + 1]) / 2, ty, (fl + ttop) / 2); s_ = (xs[k + 1] - xs[k], Ty, ttop - fl)
            A.box(Tr + f"/BarX{k}", c_, s_, tm, .0005); A.collider_box(Tr + f"/BarX{k}Col", c_, s_, pt, .0003)
    for s_ in (-1, 1):                                                  # the long sides
        c_ = (tx, ty + s_ * (py_ + (Ty / 2 - py_) / 2), (fl + ttop) / 2); sz = (Tx, Ty / 2 - py_, ttop - fl)
        A.box(Tr + f"/Side{'P' if s_ > 0 else 'M'}", c_, sz, tm, .0005); A.collider_box(Tr + f"/Side{'P' if s_ > 0 else 'M'}Col", c_, sz, pt, .0003)
    for p in t["pockets_x"]:
        A.box(Tr + f"/Foam{int(round(p * 1e4))}", (p, ty, fl + 0.0002), (POCKET[0] - 0.001, POCKET[1] - 0.001, 0.0004), A.mat("TrayFoam", (.15, .15, .17), .95), .0001)
    # the CPU
    c = spec["cpu"]; C = PARTS["cpu"]; cx, cy = c["center_xy"]
    S._rigid(A, C, (cx, cy, fl), float(c["yaw_deg"]), CPU_MASS)
    green = A.mat("SubstrateGreen", (.10, .35, .18), .5, .2); ihs = A.mat("IHSNickel", (.78, .79, .80), .25, .9); pc = A.pmat("cpu", CPU_MU, CPU_MU - 0.05)
    for i, (cen, sz) in enumerate(_cpu_boxes()):
        A.box(C + f"/Part{i}", cen, sz, ihs if i == len(_cpu_boxes()) - 1 else green, .0002)
        A.collider_box(C + f"/Part{i}Col", cen, sz, pc, .0002)
    A.prism(C + "/Triangle", (-SUB[0] / 2 + 0.003, -SUB[1] / 2 + 0.003, SUB[2] + 0.0001), 0.0018, 0.0002, A.mat("TriangleGold", (.95, .75, .20), .3, .8), 3)
    A.box(C + "/Etch", (0.0, 0.0, SUB[2] + IHS[2] + 0.0001), (0.018, 0.012, 0.0002), A.mat("IHSEtch", (.55, .56, .58), .4, .6), .0001)
    return {"board": P, "socket": Sk, "plate": Pl, "tray": Tr, "cpu": C}


def post_build(H, spec):
    """Declared mechanisms: the tray's grip = a D6 joint world -> CPU (rotations locked, x and y left to the pocket, z
    limited to 0..10 mm down: only a pull up loads it) breaking at the hidden grip plus the CPU's weight; the load plate's
    hinge = a revolute joint world -> plate about y at the hinge axis, -1 to 110 deg (0 = closed, on the socket's walls),
    the plate set open at 110 deg (its xform turned about y)."""
    stage = H["stage"]; c = spec["cpu"]; s = spec["socket"]; t = spec["tray"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.Joint.Define(stage, GRIP_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["cpu"])])
    kp = k.GetPrim()
    for ax in ("rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    la = UsdPhysics.LimitAPI.Apply(kp, "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    h = math.radians(float(c["yaw_deg"])) / 2
    k.CreateLocalPos0Attr(Gf.Vec3f(float(c["center_xy"][0]), float(c["center_xy"][1]), float(t["floor_z"])))
    k.CreateLocalRot0Attr(Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h))))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(c["grip_N"]) + CPU_MASS * 9.81); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    hx, hz = s["hinge_xz"]; sy = s["center_xy"][1]
    r = UsdPhysics.RevoluteJoint.Define(stage, HINGE_J)
    r.GetBody1Rel().SetTargets([Sdf.Path(PARTS["plate"])])
    r.CreateAxisAttr("Y"); r.CreateLowerLimitAttr(-1.0); r.CreateUpperLimitAttr(OPEN_DEG)
    r.CreateLocalPos0Attr(Gf.Vec3f(float(hx), float(sy), float(hz))); r.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    r.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); r.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    r.CreateCollisionEnabledAttr(False); r.CreateJointEnabledAttr(True)
    return {"tray_grip": GRIP_J, "plate_hinge": HINGE_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Socket" in p: return "socket"
    if "/Board" in p: return "board"
    if "/Tray" in p: return "tray"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def cpu_geom(spec, st):
    """The CPU from the socket: its middle's offset, its underside above the pin bed, its yaw (0 = the triangle on the
    marked corner), its tilt; its height above the tray's floor."""
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); s = spec["socket"]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    yaw = math.degrees(math.atan2(float(R[1, 0]), float(R[0, 0])))
    return {"dx": float(p[0] - s["center_xy"][0]), "dy": float(p[1] - s["center_xy"][1]), "bed": float(p[2] - s["bed_z"]), "yaw": yaw,
            "tilt": tilt, "up": float(p[2] - spec["tray"]["floor_z"])}


def plate_deg(spec, st):
    """How far the load plate is open (deg; 0 = closed on the socket's walls)."""
    R = _R(st["quat_wxyz"])
    return math.degrees(math.atan2(float(R[0, 2]), float(R[0, 0])))


def extra_state(env):
    """30 Hz: cpu_dx_mm, cpu_dy_mm (its middle from the socket's middle), cpu_bed_mm (its underside above the pin bed),
    cpu_yaw_deg (0 = the triangle on the marked corner), cpu_tilt_deg, cpu_up_mm (above the tray's floor), plate_deg
    (0 = closed). Events: cpu_lifted (10 mm), cpu_seated, plate_closed."""
    st = getattr(env, "_cp", None)
    if st is None:
        st = env._cp = {"lifted": False, "seated": False, "closed": False}
    sp = env.spec; g = cpu_geom(sp, env.part_state("cpu")); pd = plate_deg(sp, env.part_state("plate"))
    if not st["lifted"] and g["up"] > 0.010:
        st["lifted"] = True
        env.event("cpu_lifted", label="the CPU is out of its tray")
    if not st["seated"] and abs(g["dx"]) < 0.0005 and abs(g["dy"]) < 0.0005 and abs(g["bed"]) < 0.0003 and abs(g["yaw"]) < 2.0:
        st["seated"] = True
        env.event("cpu_seated", label="the CPU is in the socket")
    if not st["closed"] and pd < 3.0:
        st["closed"] = True
        env.event("plate_closed", label="the load plate is closed")
    return {"cpu_dx_mm": round(1000 * g["dx"], 3), "cpu_dy_mm": round(1000 * g["dy"], 3), "cpu_bed_mm": round(1000 * g["bed"], 3),
            "cpu_yaw_deg": round(g["yaw"], 2), "cpu_tilt_deg": round(g["tilt"], 2), "cpu_up_mm": round(1000 * g["up"], 2), "plate_deg": round(pd, 2)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the tray's grip is a D6 joint world -> CPU (rotations locked, z 0..10 mm down) breaking at the hidden grip plus "
                    "the CPU's weight; the load plate turns on a revolute "
                    "joint (-1..110 deg); nothing changes them at run time. No pose writes to parts."}


def hud(env):
    try:
        g = cpu_geom(env.spec, env.part_state("cpu")); pd = plate_deg(env.spec, env.part_state("plate"))
        return f"Measured: CPU {1000 * g['bed']:.1f} mm over the pins · plate {pd:.0f} deg open"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; s = sp["socket"]; t = sp["tray"]
    cs = env.part_state("cpu"); g = cpu_geom(sp, cs); ps = env.part_state("plate"); pd = plate_deg(sp, ps)
    objs = {"cpu": {"pos": np.round(cs["pos"], 5).tolist(), "quat_wxyz": np.round(cs["quat_wxyz"], 5).tolist(), "yaw_deg": round(g["yaw"], 3),
                    "substrate_m": list(SUB), "ihs_m": list(IHS), "notch_m": list(NOTCH), "mass_kg": CPU_MASS, "friction": CPU_MU,
                    "bed_m": round(g["bed"], 5),
                    "note": "pos = the middle of its underside; yaw 0 = its 45 mm along x with its gold triangle and its notches at its "
                            "-x end, as the socket wants it; held in its pocket by the foam until pulled harder than that (not reported)"},
            "plate": {"pos": np.round(ps["pos"], 5).tolist(), "open_deg": round(pd, 2), "size_m": list(PLATE), "window_m": list(WINDOW),
                      "mass_kg": PLATE_MASS,
                      "note": "pos = on its hinge axis (along y); 0 deg = closed over the socket toward -x, resting on its walls; it opens "
                              "about the hinge up to 110 deg (past vertical, toward +x)"}}
    fx = {"board": {"center_xy": sp["board"]["center_xy"], "top_z": sp["board"]["top_z"]},
          "socket": {"center_xy": s["center_xy"], "recess_m": list(REC[:2]), "bed_z": s["bed_z"], "wall_top_z": s["wall_top_z"],
                     "keys": "two, on its long sides 8.1-11.1 mm from its -x end, 1.5 mm out of the walls", "marked_end": "-x",
                     "hinge_xz": s["hinge_xz"]},
          "tray": {"center_xy": t["center_xy"], "top_z": t["top_z"], "pockets_x": t["pockets_x"], "pocket_m": list(POCKET), "floor_z": t["floor_z"]},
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
    return np.asarray(env.part_state("cpu")["pos"], float)


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    zb = BT + FOAM + BOARD[2]
    return {
        "overview": MAIN_CAM,
        "socket": ((0.38, -0.10, zb + 0.22), (0.455, 0.08, zb), 32.0),
        "socket_side": ((0.455, -0.20, zb + 0.06), (0.455, 0.08, zb + 0.01), 30.0),
        "tray": ((0.30, -0.38, BT + 0.25), (0.47, -0.20, BT + 0.01), 30.0),
    }
