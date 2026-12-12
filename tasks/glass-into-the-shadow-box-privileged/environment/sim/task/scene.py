"""Scene module of the RoboDIY Exam task glass-into-the-shadow-box.

Put the new glass pane into the shadow-box frame, down on its ledge.

A home office. On the desk lies a shadow-box frame, face down (static: 221 x 171 mm outside, its walls 50 mm tall
round an opening 181 x 131 mm; inside, at the bottom, a ledge 10 mm wide all round, its top 8 mm above the desk), turned
some way. Beside it, on a felt mat, lies the new glass pane (178 x 128 x 3 mm, 170 g), just cleaned: a film of the
cleaning fluid holds it to the mat (hidden: 1.5-3.0 N). The pane is wider than the stock fingers open and lies flat;
in the box it has 1.5 mm to spare on each side, and the hand (200 x 63 mm) does not go in.

Coordinates: metres, Z up; desk top z = 0.78, robot base on a riser plate at z = 0.788. Everything the pane and the tools
can touch is a real PhysX collider (the desk top, the wall behind it, the felt mat, the box: its four walls and its
ledge, static; the pane: one box, a rigid body); the room around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the film, a fixed joint world -> pane at its pose, breakForce
= the hidden stick, breakTorque = the stick x 50 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "glass-into-the-shadow-box"
TITLE = "Glass into the shadow box"
GOAL = "Put the new glass pane into the shadow-box frame, down on its ledge."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 114000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the fluid film = declared joint (its stick hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the film of cleaning fluid holds the pane."
BT = 0.78                                     # desk top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.10, -1.05, 1.40), (0.46, 0.00, 0.84), 26.0)
PIP_OFF = (0.10, -0.14, 0.10)
PIP_FOCAL = 40.0
PARTS = {"pane": ROOT + "/Pane"}
SEALABLE = {"pane": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
FILM_J = ROOT + "/Mech/Film"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

DESK_X0, DESK_X1 = -0.40, 0.66               # desk top: x and y
DESK_Y0, DESK_Y1 = -0.45, 0.75
DESK_T = 0.030
WALL_X = 0.68                                 # the wall's face
BOX_IN = (0.181, 0.131)                       # the box's opening (inside its walls)
BOX_WALL, BOX_H = 0.020, 0.050                # its walls: thick, tall
LEDGE_W, LEDGE_T = 0.010, 0.008               # its ledge (the frame's front lip): wide, its top above the desk
PANE = (0.178, 0.128, 0.003)                  # the pane
PANE_MASS, PANE_MU = 0.170, 0.30
MAT = (0.240, 0.190, 0.005)                   # the felt mat
STICK = (1.5, 3.0)                            # the film's stick (N; hidden)
ON_TOL = {"z_mm": 1.0, "tilt_deg": 1.5}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by, byaw = 0.46 + j(0.012), 0.14 + j(0.015), float(rng.uniform(-30.0, 30.0))   # the box
    mx, my, myaw = 0.40 + j(0.010), -0.22 + j(0.010), j(10.0)                          # the felt mat
    px, py, pyaw = j(0.015), j(0.012), j(8.0)                                           # the pane on the mat
    stick = float(rng.uniform(*STICK))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    mtop = BT + MAT[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": round(BT + BOX_H + 0.08, 5),
        "box": {"center_xy": r5([bx, by]), "yaw_deg": round(byaw, 4), "ledge_z": round(BT + LEDGE_T, 5), "rim_z": round(BT + BOX_H, 5),
                "opening": list(BOX_IN)},
        "mat": {"center_xy": r5([mx, my]), "yaw_deg": round(myaw, 4), "top_z": round(mtop, 5)},
        "pane": {"pos": r5([mx + px, my + py, mtop + PANE[2] / 2]), "yaw_deg": round(myaw + pyaw, 4), "stick_N": round(stick, 3)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["pane.stick_N (how hard the film of cleaning fluid holds the pane to the mat)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.70], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}



# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only home office around the desk: a wooden floor, the room's other walls, a window, a bookcase, an office
    chair and a ceiling light. No task collision (the wall behind the desk is the task's own, in add_desk)."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.2, 0.0, -0.006), (7.0, 7.0, 0.012), A.mat("OakFloor", (.55, .40, .26), .55), .001, 2.0)
    for k in range(12):
        A.box(P + f"/Seam{k:02d}", (0.2, -3.2 + 0.58 * k, 0.0002), (7.0, 0.004, 0.0004), A.mat("FloorSeam", (.36, .25, .16), .6), .0001)
    wall = A.mat("RoomWallPaint", (.86, .85, .80), .85)
    A.box(P + "/SideWallL", (0.2, 2.2, 1.4), (7.0, 0.12, 2.8), wall, .002, 3.0)
    A.box(P + "/SideWallR", (0.2, -2.6, 1.4), (7.0, 0.12, 2.8), wall, .002, 3.0)
    A.box(P + "/BackWall", (-2.2, 0.0, 1.4), (0.12, 7.0, 2.8), wall, .002, 3.0)
    A.box(P + "/Ceiling", (0.2, 0.0, 2.82), (7.0, 7.0, 0.04), A.mat("Ceiling", (.94, .94, .92), .9), .002)
    A.box(P + "/Window", (0.20, 2.135, 1.55), (1.10, 0.01, 0.90), A.mat("WindowDay", (.75, .85, .95), .2, 0, emissive=(1.7, 1.9, 2.2)), .002)
    A.box(P + "/WindowFrame", (0.20, 2.13, 1.55), (1.18, 0.012, 0.98), A.mat("WindowFrame", (.95, .95, .93), .5), .002)
    shelf = A.mat("BookcaseWhite", (.90, .89, .86), .6)
    A.box(P + "/Bookcase", (-1.40, 1.90, 0.95), (0.80, 0.34, 1.90), shelf, .004)
    cols = [(.55, .12, .10), (.12, .28, .50), (.20, .45, .25), (.80, .62, .20), (.30, .30, .32), (.60, .40, .55)]
    for r in range(4):
        for k in range(9):
            h = 0.20 + 0.03 * ((k * 7 + r * 3) % 4)
            A.box(P + f"/Book{r}_{k}", (-1.72 + 0.075 * k, 1.78, 0.30 + 0.45 * r + h / 2), (0.05, 0.20, h), A.mat(f"Book{(r + k) % 6}", cols[(r + k) % 6], .6), .002)
    dark = A.mat("ChairFabric", (.12, .13, .15), .8); metal = A.mat("ChairMetal", (.55, .57, .60), .3, .9)
    A.box(P + "/ChairSeat", (-0.62, 0.42, 0.48), (0.48, 0.48, 0.07), dark, .02)
    A.box(P + "/ChairBack", (-0.86, 0.42, 0.82), (0.06, 0.46, 0.56), dark, .02)
    A.prism(P + "/ChairColumn", (-0.62, 0.42, 0.25), 0.025, 0.40, metal, 16)
    A.box(P + "/Rug", (-0.30, 0.10, 0.003), (1.80, 1.30, 0.006), A.mat("RugGrey", (.42, .44, .46), .95), .001)
    A.prism(P + "/CeilingLamp", (0.10, 0.0, 2.76), 0.22, 0.05, A.mat("CeilingLampGlow", (.95, .95, .95), .3, 0, emissive=(9.0, 8.8, 8.2)), 32)
    return info


def add_desk(A, spec):
    """A wooden desk (top 30 mm thick, four legs) against the wall, the robot's riser plate, the wall (a collider: the
    picture hangs on it), and the desk's things: a monitor, a keyboard, a mug (visual)."""
    P = ROOT + "/Desk"
    oak = A.mat("DeskOak", (.62, .45, .28), .45)
    leg = A.mat("DeskLeg", (.16, .16, .17), .4, .6)
    pm = A.pmat("desk_wood", .5, .45)
    x0, x1, y0, y1 = DESK_X0, DESK_X1, DESK_Y0, DESK_Y1
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    A.box(P + "/Top", (cx, cy, BT - DESK_T / 2), (x1 - x0, y1 - y0, DESK_T), oak, .002, .6)
    A.collider_box(P + "/TopCol", (cx, cy, BT - DESK_T / 2), (x1 - x0, y1 - y0, DESK_T), pm)
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            nm = f"/Leg{'B' if x > 0 else 'F'}{'L' if y > 0 else 'R'}"
            A.box(P + nm, (x, y, (BT - DESK_T) / 2), (0.05, 0.05, BT - DESK_T), leg, .004)
    A.box(P + "/RobotPlate", (0, 0, BT + 0.004), (0.26, 0.26, 0.008), A.mat("RiserSteel", (.10, .11, .12), .4, .6), .002)
    wall = A.mat("WallPaint", (.88, .87, .82), .85)
    A.box(ROOT + "/Wall/Face", (WALL_X + 0.06, 0.0, 1.4), (0.12, 4.8, 2.8), wall, .002, 3.0)
    A.collider_box(ROOT + "/Wall/Col", (WALL_X + 0.06, 0.0, 1.4), (0.12, 4.8, 2.8), A.pmat("wall_plaster", .5, .45))
    M = ROOT + "/DeskThings"; blk = A.mat("MonitorBlack", (.03, .03, .035), .45)
    A.box(M + "/MonitorFoot", (0.50, 0.55, BT + 0.006), (0.18, 0.22, 0.012), blk, .004)
    A.box(M + "/MonitorNeck", (0.52, 0.55, BT + 0.14), (0.03, 0.05, 0.26), blk, .004)
    A.box(M + "/Monitor", (0.50, 0.55, BT + 0.33), (0.03, 0.40, 0.30), blk, .006)
    A.box(M + "/Screen", (0.484, 0.55, BT + 0.33), (0.001, 0.37, 0.27), A.mat("ScreenBlue", (.05, .08, .14), .3, 0, emissive=(.10, .18, .35)), .0005)
    A.box(M + "/Keyboard", (0.10, 0.42, BT + 0.011), (0.14, 0.40, 0.022), A.mat("KeyboardGrey", (.20, .21, .23), .6), .004)
    A.prism(M + "/Mug", (0.22, 0.32, BT + 0.05), 0.04, 0.10, A.mat("MugTeal", (.10, .45, .50), .35), 24)
    return {"desk_top_z": BT, "desk_x": [x0, x1], "desk_y": [y0, y1], "wall_face_x": WALL_X}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("OakFloor", (.55, .40, .26), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["desk"] = add_desk(A, spec)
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


def _rbox(cx, cy, yaw, lo, hi):
    """A box lo..hi in a frame at (cx, cy) turned yaw deg (z as is), as 8 world points."""
    out = []
    for x in (lo[0], hi[0]):
        for y in (lo[1], hi[1]):
            dx, dy = _rot(yaw, x, y)
            for z in (lo[2], hi[2]):
                out.append([cx + dx, cy + dy, z])
    return out


def add_task(A, spec):
    """The shadow box (static: four walls and the ledge), the felt mat (static), the pane (a rigid body)."""
    b = spec["box"]; bx, by = b["center_xy"]; byaw = b["yaw_deg"]; PB = ROOT + "/ShadowBox"
    wood = A.mat("FrameWalnut", (.30, .19, .11), .45); back = A.mat("FrameInside", (.85, .82, .76), .7)
    pm = A.pmat("frame_wood", .45, .4)
    ix, iy = BOX_IN[0] / 2, BOX_IN[1] / 2; ox, oy = ix + BOX_WALL, iy + BOX_WALL
    walls = [("WallXN", (-ox, -oy, 0.0), (-ix, oy, BOX_H)), ("WallXP", (ix, -oy, 0.0), (ox, oy, BOX_H)),
             ("WallYN", (-ix, -oy, 0.0), (ix, -iy, BOX_H)), ("WallYP", (-ix, iy, 0.0), (ix, oy, BOX_H))]
    for name, lo, hi in walls:
        pts = _rbox(bx, by, byaw, (lo[0], lo[1], BT + lo[2]), (hi[0], hi[1], BT + hi[2]))
        _hull(A, PB + f"/{name}Col", pts, pm=pm); _hull(A, PB + f"/{name}", pts, wood)
    lx, ly = ix - LEDGE_W, iy - LEDGE_W
    ledges = [("LedgeXN", (-ix, -iy), (-lx, iy)), ("LedgeXP", (lx, -iy), (ix, iy)), ("LedgeYN", (-lx, -iy), (lx, -ly)), ("LedgeYP", (-lx, ly), (lx, iy))]
    for name, lo, hi in ledges:
        pts = _rbox(bx, by, byaw, (lo[0], lo[1], BT), (hi[0], hi[1], BT + LEDGE_T))
        _hull(A, PB + f"/{name}Col", pts, pm=pm); _hull(A, PB + f"/{name}", pts, wood)
    _hull(A, PB + "/Photo", _rbox(bx, by, byaw, (-lx, -ly, BT + 0.0002), (lx, ly, BT + 0.0006)), A.mat("PhotoPrint", (.35, .45, .55), .5))
    # the felt mat
    m = spec["mat"]; mx, my = m["center_xy"]; PM = ROOT + "/FeltMat"
    pts = _rbox(mx, my, m["yaw_deg"], (-MAT[0] / 2, -MAT[1] / 2, BT), (MAT[0] / 2, MAT[1] / 2, BT + MAT[2]))
    _hull(A, PM + "/Col", pts, pm=A.pmat("felt", .7, .6)); _hull(A, PM + "/Look", pts, A.mat("FeltGreen", (.12, .30, .20), .95))
    # the pane: a rigid body, its frame at its middle
    p = spec["pane"]; PP = PARTS["pane"]
    pp = S._rigid(A, PP, tuple(float(v) for v in p["pos"]), float(p["yaw_deg"]), PANE_MASS)
    gl = A.mat("PaneGlass", (.80, .90, .92), .03, opacity=0.35); edge = A.mat("PaneEdge", (.45, .65, .60), .1, opacity=0.8)
    L, W, T = PANE
    _hull(A, PP + "/Col", _box((-L / 2, -W / 2, -T / 2), (L / 2, W / 2, T / 2)), pm=A.pmat("pane_glass", PANE_MU, PANE_MU - 0.05), offset=0.0002)
    _hull(A, PP + "/Glass", _box((-L / 2 + 0.0005, -W / 2 + 0.0005, -T / 2), (L / 2 - 0.0005, W / 2 - 0.0005, T / 2)), gl)
    for name, lo, hi in (("EdgeXN", (-L / 2, -W / 2), (-L / 2 + 0.0006, W / 2)), ("EdgeXP", (L / 2 - 0.0006, -W / 2), (L / 2, W / 2)),
                         ("EdgeYN", (-L / 2, -W / 2), (L / 2, -W / 2 + 0.0006)), ("EdgeYP", (-L / 2, W / 2 - 0.0006), (L / 2, W / 2))):
        _hull(A, PP + f"/{name}", _box((lo[0], lo[1], -T / 2), (hi[0], hi[1], T / 2)), edge)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PP)).CreateAngularDampingAttr(0.5)
    return {"box": PB, "mat": PM, "pane": PP}


def _quat_z(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))


def post_build(H, spec):
    """Declared mechanism: the film, a fixed joint world -> pane at its pose (breakForce = the hidden stick, breakTorque =
    the stick x 50 mm)."""
    stage = H["stage"]; p = spec["pane"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, FILM_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["pane"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in p["pos"]])); k.CreateLocalRot0Attr().Set(_quat_z(p["yaw_deg"]))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(p["stick_N"])); k.CreateBreakTorqueAttr(float(p["stick_N"]) * 0.050)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"film": FILM_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("Ceiling", (0.2, 0.0, 2.6), (1.2, 1.2), 1300., 4300.),
                                 ("WindowFill", (0.4, 1.9, 1.6), (1.0, 0.8), 600., 6200.),
                                 ("KeyFront", (-0.6, -1.3, 1.9), (1.0, 0.8), 600., 5200.),
                                 ("WallWash", (0.30, 0.05, BT + 0.75), (0.40, 0.40), 260., 5000.)],
                             (0.4, 0.0, 0.9), dome=(HDRI, 320., 100.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/ShadowBox/" in p: return "shadow box"
    if "/FeltMat/" in p: return "felt mat"
    if "/Desk/" in p: return "desk"
    if "/Wall/" in p: return "wall"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def pane_geom(spec, st):
    """The pane: its middle, its turn (deg), its tilt (deg), its underside's middle above the box's ledge and above the
    felt mat (m), the turn of its edges from the box's (deg, -45..45), its middle's offset from the box's middle (m),
    in the box or not."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    b = spec["box"]
    turn = (yaw - b["yaw_deg"] + 90.0) % 180.0 - 90.0
    under = float(c[2] - PANE[2] / 2)
    off = float(math.hypot(c[0] - b["center_xy"][0], c[1] - b["center_xy"][1]))
    return {"c": c, "yaw": yaw, "tilt": tilt, "above_ledge": under - b["ledge_z"], "above_mat": under - spec["mat"]["top_z"],
            "turn": turn, "off": off, "in_box": bool(off < 0.02 and under < b["rim_z"])}


def extra_state(env):
    """30 Hz: pane_free (latched: it rose 3 mm off the mat), pane_above_ledge_mm (its underside above the box's ledge),
    pane_tilt_deg, pane_turn_deg (its edges' turn from the box's), pane_off_mm (its middle from the box's middle),
    pane_in_box. Events: pane_free, pane_in_box."""
    st = getattr(env, "_pn", None)
    if st is None:
        st = env._pn = {"free": False, "in": False}
    g = pane_geom(env.spec, env.part_state("pane"))
    if not st["free"] and g["above_mat"] > 0.003:
        st["free"] = True
        env.event("pane_free", label="the pane is off the felt mat")
    on = g["in_box"] and abs(g["above_ledge"]) * 1000 <= ON_TOL["z_mm"] and g["tilt"] <= ON_TOL["tilt_deg"]
    if not st["in"] and on:
        st["in"] = True
        env.event("pane_in_box", label="the pane lies on the box's ledge")
    return {"pane_free": bool(st["free"]), "pane_above_ledge_mm": round(1000 * g["above_ledge"], 3), "pane_tilt_deg": round(g["tilt"], 3),
            "pane_turn_deg": round(g["turn"], 3), "pane_off_mm": round(1000 * g["off"], 3), "pane_in_box": g["in_box"]}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the film is a fixed joint world -> pane, breakForce = the hidden stick, breakTorque = the stick x 50 mm; "
                    "nothing changes it at run time. The box and the mat are static. No pose writes to parts."}


def hud(env):
    try:
        g = pane_geom(env.spec, env.part_state("pane"))
        return (f"Measured: pane {1000 * g['off']:.0f} mm from the box's middle · {1000 * g['above_ledge']:+.1f} mm above its ledge · "
                f"turned {g['turn']:+.1f}° from it")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("pane"); g = pane_geom(sp, st)
    objs = {"pane": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                     "yaw_deg": round(g["yaw"], 3), "size_m": list(PANE), "mass_kg": PANE_MASS, "tilt_deg": round(g["tilt"], 3),
                     "underside_above_mat_m": round(g["above_mat"], 5), "underside_above_ledge_m": round(g["above_ledge"], 5),
                     "turn_from_box_deg": round(g["turn"], 3), "off_box_middle_m": round(g["off"], 5),
                     "note": "pos = its middle; its long side along its own x; held to the mat by a film of cleaning fluid until "
                             "pulled harder than the film holds (not reported)"}}
    b = sp["box"]; m = sp["mat"]
    fx = {"shadow_box": {"center_xy": b["center_xy"], "yaw_deg": b["yaw_deg"], "opening_m": list(BOX_IN), "ledge_z": b["ledge_z"],
                         "ledge_w_m": LEDGE_W, "rim_z": b["rim_z"], "wall_m": BOX_WALL},
          "felt_mat": {"center_xy": m["center_xy"], "yaw_deg": m["yaw_deg"], "top_z": m["top_z"], "size_m": list(MAT[:2])},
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
    """The office's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "box": ((0.62, -0.10, BT + 0.40), (0.46, 0.14, BT + 0.02), 28.0),
        "mat": ((0.58, -0.48, BT + 0.30), (0.40, -0.22, BT + 0.01), 28.0),
    }
