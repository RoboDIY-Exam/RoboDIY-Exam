"""Scene module of the RoboDIY Exam task knobless-lid-onto-the-pot.

Put the saucepan's lid, whose knob broke off, from the wet draining board onto the saucepan.

A kitchen (the kitchen of the carafe task). On the counter in front of the robot stands a steel saucepan (static: 200 mm
across, 110 mm tall, its long handle pointing away to the left). To the robot's right, on a wet draining board, lies its
lid: a thin aluminium lid 208 mm across and 220 g, a low dome rising 24.5 mm to a flat patch 44 mm across in its middle,
where the knob was; the knob snapped off flush. The lid lies flat on its rim, wider than the stock fingers open, with
nothing to pinch, and the film of water under its rim holds it to the board (hidden: 2.5-4.5 N).

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything the lid and the
tools can touch is a real PhysX collider (the counter top, the draining board, the saucepan: its bottom, a ring of wall
sectors and its handle, all static; the lid: one convex piece, its rim's underside flat, a rigid body); the kitchen
around is visual only, and so is the water on the board.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the water film, a fixed joint world -> lid at its pose,
breakForce = the hidden stick, breakTorque = the stick x 50 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "knobless-lid-onto-the-pot"
TITLE = "Knobless lid onto the pot"
GOAL = "Put the saucepan's lid, whose knob broke off, from the wet draining board onto the saucepan."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 106000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · water film = declared joint (its stick hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the water film holds the lid to the board."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.00, -0.85, 1.40), (0.46, -0.04, 0.90), 28.0)
PIP_OFF = (0.12, -0.14, 0.08)
PIP_FOCAL = 40.0
PARTS = {"lid": ROOT + "/Lid"}
SEALABLE = {"lid": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
FILM_J = ROOT + "/Mech/WaterFilm"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
PAN_R, PAN_T, PAN_H, PAN_FLOOR = 0.100, 0.003, 0.110, 0.005   # the saucepan: outer radius, wall, height, bottom
HANDLE_L, HANDLE_W, HANDLE_T = 0.170, 0.024, 0.008            # its handle (toward +y), level, its top 20 mm under the rim
LID_R, LID_RIM_T = 0.104, 0.0025              # the lid: radius, its rim's thickness (the underside is flat)
PATCH_R, LID_TOP = 0.022, 0.0245              # the flat patch in its middle (where the knob was): radius, its top
LID_MASS, LID_MU = 0.220, 0.35
LID_COM = 0.008                               # its centre of mass above its underside
BOARD = (0.300, 0.260, 0.012)                 # the draining board: x, y, thick
STICK = (2.5, 4.5)                            # the water film's stick (N; hidden)
ON_TOL = {"z_mm": 1.0, "tilt_deg": 1.5, "off_mm": 3.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    px, py = 0.50 + j(0.012), 0.14 + j(0.012)                   # the saucepan
    bx, by, byaw = 0.40 + j(0.010), -0.22 + j(0.010), j(5.0)    # the draining board
    lx, ly = j(0.025), j(0.020)                                 # the lid on the board (from its middle)
    stick = float(rng.uniform(*STICK))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    btop = BT + BOARD[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(BT + PAN_H + LID_TOP + 0.06, 5),
        "counter": {"top_z": BT, "x": [COUNTER_X0, COUNTER_X1], "y": [COUNTER_Y0, COUNTER_Y1]},
        "pan": {"center_xy": r5([px, py]), "rim_z": round(BT + PAN_H, 5), "outer_r": PAN_R, "inner_r": PAN_R - PAN_T},
        "board": {"center_xy": r5([bx, by]), "yaw_deg": round(byaw, 4), "top_z": round(btop, 5)},
        "lid": {"pos": r5([bx + lx, by + ly, btop]), "yaw_deg": 0.0, "stick_N": round(stick, 3), "mass_kg": LID_MASS},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["lid.stick_N (how hard the water film holds the lid to the board)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 1.05], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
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
    A.prism(P + "/Kettle", (0.80, 0.60, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (0.20, 0.60, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.20 + dx, 0.60 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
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


def lid_hull(n=64):
    """The lid's one convex piece in its own frame (origin at its underside's middle): its rim's flat underside (r 104
    mm), the rim's edge 2.5 mm thick, the dome rising (15 deg) to the flat patch 44 mm across at z 24.5 mm."""
    pts = [[x, y, 0.0] for x, y in _poly(LID_R, n)] + [[x, y, LID_RIM_T] for x, y in _poly(LID_R, n)]
    pts += [[x, y, LID_TOP] for x, y in _poly(PATCH_R, max(24, n * 3 // 4))]
    return pts


def dome_z(r):
    """The lid's top surface at radius r (m, its own frame)."""
    if r <= PATCH_R:
        return LID_TOP
    return LID_TOP - (LID_TOP - LID_RIM_T) * (r - PATCH_R) / (LID_R - PATCH_R)


def add_task(A, spec):
    """The draining board (static), the saucepan (static: bottom, wall, handle), the lid (a rigid body)."""
    # ---- the draining board, wet
    b = spec["board"]; bx, by = b["center_xy"]; byaw = b["yaw_deg"]; PB = ROOT + "/Board"
    A.xform(PB, (bx, by, BT), byaw)
    white = A.mat("BoardWhite", (.90, .91, .92), .35); ridge = A.mat("BoardRidge", (.82, .84, .86), .35)
    wet = A.mat("BoardWater", (.70, .80, .88), .03, opacity=0.35)
    _hull(A, PB + "/Slab", _prism([[-BOARD[0] / 2, -BOARD[1] / 2], [BOARD[0] / 2, -BOARD[1] / 2], [BOARD[0] / 2, BOARD[1] / 2],
                                   [-BOARD[0] / 2, BOARD[1] / 2]], 0.0, BOARD[2] - 0.0006), white)
    _hull(A, PB + "/SlabCol", _prism([[-BOARD[0] / 2, -BOARD[1] / 2], [BOARD[0] / 2, -BOARD[1] / 2], [BOARD[0] / 2, BOARD[1] / 2],
                                      [-BOARD[0] / 2, BOARD[1] / 2]], 0.0, BOARD[2]), pm=A.pmat("board_wet", .25, .2))
    for k in range(9):                                     # shallow ridges (visual, 0.6 mm)
        y = -0.10 + 0.025 * k
        _hull(A, PB + f"/Ridge{k}", _prism([[-0.13, y - 0.004], [0.13, y - 0.004], [0.13, y + 0.004], [-0.13, y + 0.004]], BOARD[2] - 0.0006, BOARD[2]), ridge)
    rng = np.random.default_rng(7)
    for k in range(14):                                    # puddles and drops (visual)
        x, y = float(rng.uniform(-0.13, 0.13)), float(rng.uniform(-0.11, 0.11)); r = float(rng.uniform(0.004, 0.016))
        _hull(A, PB + f"/Water{k}", _prism(_poly(r, 16), BOARD[2], BOARD[2] + 0.0004, x, y), wet)
    # ---- the saucepan: static
    p = spec["pan"]; px, py = p["center_xy"]; PP = ROOT + "/Pan"
    A.xform(PP, (px, py, BT), 0.0)
    steel = A.mat("PanSteel", (.74, .75, .77), .22, .95); inside = A.mat("PanInside", (.62, .63, .65), .3, .9)
    black = A.mat("PanHandleBlack", (.06, .06, .07), .5)
    pm_p = A.pmat("pan_steel", .4, .35)
    ri = PAN_R - PAN_T
    _hull(A, PP + "/BottomCol", _prism(_poly(PAN_R, 32), 0.0, PAN_FLOOR), pm=pm_p)
    _hull(A, PP + "/Bottom", _prism(_poly(PAN_R, 64), 0.0, PAN_FLOOR), inside)
    _shell(A, PP + "/WallCol", [(ri, PAN_R, PAN_FLOOR), (ri, PAN_R, PAN_H)], 32, pm=pm_p)
    _shell(A, PP + "/Wall", [(ri, PAN_R, PAN_FLOOR), (ri, PAN_R, PAN_H - 0.002)], 64, look=steel)
    _shell(A, PP + "/Rim", [(ri, PAN_R, PAN_H - 0.002), (ri - 0.0003, PAN_R + 0.0006, PAN_H)], 64, look=steel)
    hz = PAN_H - 0.020 - HANDLE_T / 2
    hb = [[-HANDLE_W / 2, PAN_R - 0.004], [HANDLE_W / 2, PAN_R - 0.004], [HANDLE_W / 2 * 0.8, PAN_R + HANDLE_L], [-HANDLE_W / 2 * 0.8, PAN_R + HANDLE_L]]
    _hull(A, PP + "/HandleCol", _prism(hb, hz - HANDLE_T / 2, hz + HANDLE_T / 2), pm=pm_p)
    _hull(A, PP + "/Handle", _prism(hb[:2] + [[HANDLE_W / 2 * 0.95, PAN_R + 0.04], [-HANDLE_W / 2 * 0.95, PAN_R + 0.04]], hz - HANDLE_T / 2, hz + HANDLE_T / 2), steel)
    _hull(A, PP + "/Grip", _prism([[-HANDLE_W / 2 * 0.97, PAN_R + 0.04], [HANDLE_W / 2 * 0.97, PAN_R + 0.04], [HANDLE_W / 2 * 0.82, PAN_R + HANDLE_L],
                                   [-HANDLE_W / 2 * 0.82, PAN_R + HANDLE_L]], hz - HANDLE_T / 2 - 0.001, hz + HANDLE_T / 2 + 0.001), black)
    # ---- the lid: a rigid body, its frame at its underside's middle
    l = spec["lid"]; PL = PARTS["lid"]
    lp = S._rigid(A, PL, tuple(float(v) for v in l["pos"]), float(l["yaw_deg"]), LID_MASS)
    UsdPhysics.MassAPI(lp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, LID_COM))
    UsdPhysics.MassAPI(lp).CreateDiagonalInertiaAttr(Gf.Vec3f(0.5 * LID_MASS * LID_R ** 2 * 0.5, 0.5 * LID_MASS * LID_R ** 2 * 0.5, 0.5 * LID_MASS * LID_R ** 2))
    alu = A.mat("LidAluminium", (.80, .81, .83), .28, .95); bead = A.mat("LidBead", (.70, .71, .73), .25, .95)
    stub = A.mat("KnobStub", (.10, .10, .11), .5)
    _hull(A, PL + "/Col", lid_hull(), pm=A.pmat("lid_alu", LID_MU, LID_MU - 0.05), offset=0.0002)
    _hull(A, PL + "/Body", lid_hull(96), alu)
    _shell(A, PL + "/Bead", [(LID_R - 0.005, LID_R, 0.0), (LID_R - 0.005, LID_R, LID_RIM_T + 0.0006)], 64, look=bead)
    _hull(A, PL + "/Stub", _prism(_poly(0.006, 20), LID_TOP - 0.0002, LID_TOP + 0.0002), stub)
    for k in range(3):                                     # the snapped knob's screw holes (visual marks, flush)
        a = 2 * math.pi * k / 3 + 0.4
        _hull(A, PL + f"/Mark{k}", _prism(_poly(0.0018, 10), LID_TOP - 0.0002, LID_TOP + 0.0002, 0.013 * math.cos(a), 0.013 * math.sin(a)), stub)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PL)).CreateAngularDampingAttr(0.5)
    return {"board": PB, "pan": PP, "lid": PL}


def _quat_z(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))


def post_build(H, spec):
    """Declared mechanism: the water film, a fixed joint world -> lid at its pose (breakForce = the hidden stick,
    breakTorque = the stick x 50 mm)."""
    stage = H["stage"]; l = spec["lid"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, FILM_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["lid"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in l["pos"]])); k.CreateLocalRot0Attr().Set(_quat_z(l["yaw_deg"]))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(l["stick_N"])); k.CreateBreakTorqueAttr(float(l["stick_N"]) * 0.050)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"water_film": FILM_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.46, -0.04, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Board" in p: return "board"
    if "/Pan/" in p: return "pan"
    if "/Bench/" in p: return "counter"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def lid_geom(spec, st):
    """The lid: its underside's middle above the pan's rim and above the board (m), its middle's offset from the pan's
    axis (m), its tilt (deg), the middle of its flat patch (world), its lowest point (z)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    pc = np.asarray(spec["pan"]["center_xy"], float)
    top = c + R @ np.array([0.0, 0.0, LID_TOP])
    ring = [c + R @ np.array([LID_R * math.cos(a), LID_R * math.sin(a), 0.0]) for a in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
    return {"above_rim": float(c[2] - spec["pan"]["rim_z"]), "above_board": float(c[2] - spec["board"]["top_z"]),
            "off": float(np.linalg.norm(c[:2] - pc)), "tilt": tilt, "top": top, "low": float(min(p[2] for p in ring))}


def extra_state(env):
    """30 Hz: lid_free (latched: its underside rose 3 mm off the board), lid_above_rim_mm (its underside's middle above
    the pan's rim), lid_off_mm (its middle off the pan's axis), lid_tilt_deg, lid_low_z (its rim's lowest point).
    Events: lid_free, lid_on_pan."""
    st = getattr(env, "_ld", None)
    if st is None:
        st = env._ld = {"free": False, "on": False}
    g = lid_geom(env.spec, env.part_state("lid"))
    if not st["free"] and g["above_board"] > 0.003:
        st["free"] = True
        env.event("lid_free", label="the lid is off the draining board")
    on = abs(g["above_rim"]) * 1000 <= ON_TOL["z_mm"] and g["tilt"] <= ON_TOL["tilt_deg"] and g["off"] * 1000 <= ON_TOL["off_mm"]
    if not st["on"] and on:
        st["on"] = True
        env.event("lid_on_pan", label="the lid sits on the saucepan")
    return {"lid_free": bool(st["free"]), "lid_above_rim_mm": round(1000 * g["above_rim"], 3), "lid_off_mm": round(1000 * g["off"], 3),
            "lid_tilt_deg": round(g["tilt"], 3), "lid_low_z": round(g["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the water film is a fixed joint world -> lid, breakForce = the hidden stick, breakTorque = the stick x 50 mm; "
                    "nothing changes it at run time. No pose writes to parts."}


def hud(env):
    try:
        g = lid_geom(env.spec, env.part_state("lid"))
        return (f"Measured: lid {1000 * g['above_board']:+.0f} mm off the board · {1000 * g['above_rim']:+.1f} mm above the rim · "
                f"{1000 * g['off']:.1f} mm off the pan's axis · tilt {g['tilt']:.1f}°")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("lid"); g = lid_geom(sp, st)
    objs = {"lid": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                    "top_center_xyz": np.round(g["top"], 5).tolist(), "radius_m": LID_R, "flat_patch_r_m": PATCH_R,
                    "dome_height_m": LID_TOP, "dome_slope_deg": round(math.degrees(math.atan2(LID_TOP - LID_RIM_T, LID_R - PATCH_R)), 2),
                    "mass_kg": LID_MASS, "friction": LID_MU, "tilt_deg": round(g["tilt"], 3),
                    "underside_above_board_m": round(g["above_board"], 5), "underside_above_rim_m": round(g["above_rim"], 5),
                    "off_pan_axis_m": round(g["off"], 5),
                    "note": "pos = its underside's middle (its rim's underside is flat); a low dome (15 deg) rises to the flat "
                            "patch in its middle, where the knob was; held to the board by a water film until pulled harder "
                            "than it holds (not reported)"}}
    p = sp["pan"]; b = sp["board"]
    fx = {"pan": {"center_xy": p["center_xy"], "rim_z": p["rim_z"], "outer_r_m": PAN_R, "inner_r_m": PAN_R - PAN_T,
                  "handle": "level, toward +y, its top 20 mm under the rim"},
          "draining_board": {"center_xy": b["center_xy"], "yaw_deg": b["yaw_deg"], "top_z": b["top_z"], "size_m": list(BOARD)},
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
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "board": ((0.62, -0.48, BT + 0.32), (0.40, -0.22, BT + 0.02), 26.0),       # the draining board and the lid
        "pan": ((0.78, -0.10, BT + 0.36), (0.50, 0.14, BT + 0.10), 26.0),           # the saucepan
    }
