"""Scene module of the RoboDIY Exam task open-the-snap-cap-tube.

Flip open the lid of the red-lidded tube in the cooling block, so that it stays open.

A molecular-biology lab. On the bench in front of the robot stands an aluminium cooling block full of 1.5 mL snap-cap
tubes: 4 columns along x, 6 rows along y, 16 mm apart. Each tube's rim (12 mm across) stands 5 mm above the block; its
lid sits closed on the rim, hinged at the back (+x), with a thin tab (5 mm wide, 3 mm long, 0.8 mm thick) toward the
robot (-x). Between neighbouring rims only 4 mm are free, and the tab reaches 3 of them. One tube in the block's back
column (+x), with neighbours on three sides, has a red lid. Its lid is latched: it pops only when the tab is pushed up
hard enough (hidden: 2-5 N), then swings open on its hinge to a stop at 110 deg; past upright it stays open. The stock
fingertips (9 mm thick) do not enter the 4 mm gaps between the rims; nothing else of the lid sticks out.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool can touch
is a real PhysX collider (the block, the 24 tubes' bodies and rims, the 23 other lids with their tabs: static; the red
lid: a rigid body); the room around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the hinge: a revolute joint world -> red lid about the y axis at the back edge of the rim (0 to 110 deg);
  * the latch: a breakable D6 joint world -> red lid at the hinge that locks only the rotation about the hinge's axis;
    PhysX breaks it when its torque exceeds the hidden pop force x 13.5 mm (the tab's middle from the hinge).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "open-the-snap-cap-tube"
TITLE = "Open the snap-cap tube"
GOAL = "Flip open the lid of the red-lidded tube in the cooling block, so that it stays open."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 66000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the lid's latch = declared breakable joint (force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the red lid's latch holds."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.15, -0.70, 1.35), (0.44, 0.0, 0.88), 30.0)
PIP_OFF = (0.10, -0.14, 0.08)
PIP_FOCAL = 60.0
PARTS = {"lid": ROOT + "/Lid"}
SEALABLE = {"lid": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HINGE_J = ROOT + "/Mech/Hinge"
LATCH_J = ROOT + "/Mech/Latch"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

COLS, ROWS, PITCH = 4, 6, 0.016               # the block: columns along x, rows along y
BLOCK_H = 0.040                               # the block's top above the bench
BODY_R, RIM_R, RIM_T = 0.0054, 0.0060, 0.0010 # a tube: body radius, rim radius and thickness
RIM_UP = 0.005                                # the rim's underside above the block's top
LID_R, LID_T = 0.0060, 0.0020                 # a lid: radius, thickness (on the rim)
TAB = (0.003, 0.005, 0.0008)                  # the tab: length beyond the lid's edge (-x), width (y), thickness
OPEN_MAX = 110.0                              # the hinge's stop (deg)
LID_MASS = 0.005
R_TAB = 2 * LID_R + TAB[0] / 2                # the tab's middle from the hinge (13.5 mm)
OPEN_DEG, MAX_F_N = 100.0, 15.0


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.44 + j(0.015), 0.04 + j(0.030)
    row = int(rng.integers(1, ROWS - 1))      # in the back column (its lid opens over the block's edge), neighbours on 3 sides
    col = COLS - 1
    pop = float(rng.uniform(2.0, 5.0))       # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    tubes = [[bx + (c - (COLS - 1) / 2) * PITCH, by + (r - (ROWS - 1) / 2) * PITCH] for r in range(ROWS) for c in range(COLS)]
    t = tubes[row * COLS + col]
    rim_top = BT + BLOCK_H + RIM_UP + RIM_T
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": rim_top + LID_T + 0.06,
        "block": {"center_xy": r5([bx, by]), "cols": COLS, "rows": ROWS, "pitch": PITCH, "tubes_xy": [r5(w) for w in tubes],
                  "top_z": round(BT + BLOCK_H, 5), "size": [round(COLS * PITCH + 0.012, 4), round(ROWS * PITCH + 0.012, 4), BLOCK_H]},
        "tube": {"col": col, "row": row, "xy": r5(t), "rim_top_z": round(rim_top, 5), "body_r": BODY_R, "rim_r": RIM_R},
        "lid": {"r": LID_R, "t": LID_T, "tab": list(TAB), "mass": LID_MASS, "hinge_xyz": r5([t[0] + LID_R, t[1], rim_top]),
                "open_max_deg": OPEN_MAX, "pop_N": round(pop, 4), "latch_torque_Nm": round(pop * R_TAB, 6)},
        "limits": {"open_deg": OPEN_DEG, "max_force_N": MAX_F_N},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["lid.pop_N (how hard the tab must be pushed up for the red lid to pop)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only molecular-biology lab: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles,
    a benchtop centrifuge and a pipette stand. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 3.0)
    X0 = -1.10
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("LabWallBlue", (.62, .72, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, -1.65, 1.6), (6.0, 0.12, 3.2), A.mat("LabWallWhite", (.88, .89, .88), .85), .002, 3.0)
    cab = A.mat("LabCabinetWhite", (.90, .91, .90), .45); handle = A.mat("LabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-1.0, -0.4, 0.2, 0.8)):
        A.box(P + f"/WallCab{i}", (X0 + 0.18, yy, 2.05), (0.34, 0.58, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (X0 + 0.355, yy + 0.22, 1.80), (0.012, 0.012, 0.12), handle, .002)
    shelf = A.mat("ShelfSteel", (.70, .72, .74), .35, .8)
    A.box(P + "/ReagentShelf", (X0 + 0.12, 1.30, 1.30), (0.22, 0.70, 0.02), shelf, .003)
    for i in range(7):
        col = [(.55, .30, .10), (.85, .85, .80), (.20, .35, .70), (.80, .75, .20)][i % 4]
        A.prism(P + f"/Bottle{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.075), 0.032, 0.15, A.mat(f"Bottle{i % 4}", col, .2, opacity=None), 20)
        A.prism(P + f"/BottleCap{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.16), 0.016, 0.02, A.mat("BottleCapBlue", (.10, .20, .55), .5), 16)
    # centrifuge (right corner of the bench) and pipette stand (left corner): visual only
    grey = A.mat("CentrifugeGrey", (.78, .80, .82), .4, .2)
    A.box(P + "/Centrifuge/Body", (-0.18, 0.60, BENCH_Z + 0.11), (0.30, 0.34, 0.22), grey, .02)
    A.prism(P + "/Centrifuge/Lid", (-0.18, 0.60, BENCH_Z + 0.225), 0.13, 0.012, A.mat("CentrifugeLid", (.25, .45, .70), .3), 32)
    A.box(P + "/Pipettes/Base", (0.60, 0.62, BENCH_Z + 0.01), (0.16, 0.10, 0.02), A.mat("PipStand", (.15, .15, .17), .5), .004)
    for i in range(3):
        A.prism(P + f"/Pipettes/P{i}", (0.56 + 0.04 * i, 0.62, BENCH_Z + 0.16), 0.008, 0.26, A.mat("PipetteBody", (.88, .88, .86), .4), 12)
    lamp = A.mat("LabLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.2, 9.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    for name, asset, xy, yaw in [("Stool", "stool_a01", (1.25, -0.95), 30.0), ("Bin", "trashcan_a02", (1.35, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    return info


def add_bench(A, spec):
    """Epoxy lab bench (x -0.34..0.80, y -0.48..0.78; the tool station stands beyond its -y end) with white cabinets,
    the robot on a riser plate."""
    top = A.mat("EpoxyBenchGrey", (.20, .22, .24), .35, .05)
    frame = A.mat("BenchFrameWhite", (.86, .87, .86), .45, .2)
    x0, x1, y0, y1 = -0.34, 0.80, -0.48, 0.78
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BENCH_Z - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BENCH_Z - 0.16), frame, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for i, yy in enumerate((-0.30, 0.0, 0.30, 0.60)):
        A.box(ROOT + f"/Bench/Drawer{i}", (x1 - 0.018, yy, BENCH_Z - 0.16), (0.006, 0.26, 0.16), A.mat("DrawerFront", (.80, .82, .84), .4), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"bench_xy": [x0, x1, y0, y1]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the helpers
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_hull(A, path, poly_xy, z0, z1, mat=None, pm=None, offset=.0004, invisible=False):
    pts = [[x, y, z] for x, y in poly_xy for z in (z0, z1)]
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if invisible:
        UsdGeom.Imageable(h).MakeInvisible()
    return h



# --------------------------------------------------------------------------------------------------- the task parts
def _lid_shapes(A, P, x, y, z, mat, pm, visual=True, collide=True):
    """A lid at (x, y) on its rim (bottom at z): the disc and the tab toward -x (both world-frame when P is static)."""
    if collide:
        _prism_hull(A, P + "Disc", [(x + u, y + v) for u, v in _poly(LID_R, 20)], z, z + LID_T, None, pm, .0002, invisible=True)
        A.collider_box(P + "TabCol", (x - LID_R - TAB[0] / 2 + 0.0003, y, z + TAB[2] / 2), (TAB[0] + 0.0006, TAB[1], TAB[2]), pm, .0002)
    if visual:
        A.prism(P + "DiscVis", (x, y, z + LID_T / 2), LID_R, LID_T, mat, 24)
        A.prism(P + "DiscTop", (x, y, z + LID_T + 0.0001), LID_R * 0.8, 0.0002, mat, 24)
        A.box(P + "TabVis", (x - LID_R - TAB[0] / 2 + 0.0003, y, z + TAB[2] / 2), (TAB[0] + 0.0006, TAB[1], TAB[2]), mat, .0002)
        A.box(P + "Strap", (x + LID_R + 0.0006, y, z - 0.0015), (0.0012, 0.0030, 0.0035), mat, .0002)


def add_task(A, spec):
    """The cooling block (static) with 24 tubes (static bodies and rims), 23 closed static lids, and the red lid (a rigid
    body on the declared hinge and latch, post_build)."""
    bk = spec["block"]; bx, by = bk["center_xy"]; tb = spec["tube"]
    alu = A.mat("BlockAlu", (.70, .72, .74), .35, .85); dark = A.mat("WellDark", (.05, .06, .08), .7)
    tube_m = A.mat("TubePP", (.92, .93, .90), .15, opacity=0.6)
    lid_m = A.mat("LidPP", (.90, .90, .86), .35); red = A.mat("LidRed", (.80, .10, .08), .4)
    pm = A.pmat("tube_pp", .35, .3); pm_blk = A.pmat("block_alu", .3, .25)
    top = bk["top_z"]; W, D, H = bk["size"]
    P = ROOT + "/Block"
    A.box(P + "/Body", (bx, by, BT + H / 2), (W, D, H), alu, .002)
    A.collider_box(P + "/BodyCol", (bx, by, BT + H / 2), (W, D, H), pm_blk, .0003)
    for k in range(4):                                                 # a few grooves on the block's sides (visual)
        A.box(P + f"/Groove{k}", (bx - W / 2 - 0.0002, by, BT + 0.008 + 0.008 * k), (0.0006, D - 0.004, 0.002), dark, .0001)
    rz0 = top + RIM_UP; rim_top = rz0 + RIM_T
    for k, (x, y) in enumerate(bk["tubes_xy"]):
        Q = ROOT + f"/Tubes/T{k:02d}"
        A.prism(Q + "/Mouth", (x, y, top + 0.0002), BODY_R + 0.0006, 0.0004, dark, 20)
        A.prism(Q + "/Body", (x, y, top + RIM_UP / 2), BODY_R, RIM_UP, tube_m, 24)
        A.prism(Q + "/Rim", (x, y, rz0 + RIM_T / 2), RIM_R, RIM_T, tube_m, 24)
        _prism_hull(A, Q + "/BodyCol", [(x + u, y + v) for u, v in _poly(BODY_R, 20)], top, rz0, None, pm, .0002, invisible=True)
        _prism_hull(A, Q + "/RimCol", [(x + u, y + v) for u, v in _poly(RIM_R, 20)], rz0, rim_top, None, pm, .0002, invisible=True)
        if k == tb["row"] * COLS + tb["col"]:
            continue
        _lid_shapes(A, Q + "/Lid", x, y, rim_top, lid_m, pm)
    # ---- the red lid: a rigid body (origin = the middle of its underside), on the declared hinge and latch
    x, y = tb["xy"]
    L = PARTS["lid"]
    lp = S._rigid(A, L, (x, y, rim_top), 0.0, LID_MASS)
    UsdPhysics.MassAPI(lp).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-6, 1e-6, 1e-6))
    _prism_hull(A, L + "/Disc", _poly(LID_R, 20), 0.0, LID_T, None, pm, .0002, invisible=True)
    A.collider_box(L + "/TabCol", (-LID_R - TAB[0] / 2 + 0.0003, 0.0, TAB[2] / 2), (TAB[0] + 0.0006, TAB[1], TAB[2]), pm, .0002)
    A.prism(L + "/DiscVis", (0.0, 0.0, LID_T / 2), LID_R, LID_T, red, 24)
    A.prism(L + "/DiscTop", (0.0, 0.0, LID_T + 0.0001), LID_R * 0.8, 0.0002, red, 24)
    A.box(L + "/TabVis", (-LID_R - TAB[0] / 2 + 0.0003, 0.0, TAB[2] / 2), (TAB[0] + 0.0006, TAB[1], TAB[2]), red, .0002)
    A.box(ROOT + "/Tubes/RedStrap", (x + LID_R + 0.0006, y, rim_top - 0.0015), (0.0012, 0.0030, 0.0035), red, .0002)
    return {"block": P, "lid": L}


def post_build(H, spec):
    """Declared mechanisms: the hinge = a revolute joint world -> red lid about y at the rim's back edge (0 to 110 deg);
    the latch = a D6 joint world -> red lid at the hinge that locks only the rotation about y, breakable at the hidden
    pop force x 13.5 mm."""
    stage = H["stage"]; ld = spec["lid"]; hx, hy, hz = ld["hinge_xyz"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    h = UsdPhysics.RevoluteJoint.Define(stage, HINGE_J)
    h.GetBody1Rel().SetTargets([Sdf.Path(PARTS["lid"])])
    h.CreateAxisAttr("Y"); h.CreateLowerLimitAttr(0.0); h.CreateUpperLimitAttr(OPEN_MAX)
    h.CreateLocalPos0Attr(Gf.Vec3f(float(hx), float(hy), float(hz))); h.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    h.CreateLocalPos1Attr(Gf.Vec3f(LID_R, 0.0, 0.0)); h.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    PhysxSchema.PhysxJointAPI.Apply(h.GetPrim())
    h.CreateCollisionEnabledAttr(False); h.CreateJointEnabledAttr(True)
    k = UsdPhysics.Joint.Define(stage, LATCH_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["lid"])])
    kp = k.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(kp, "rotY"); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)          # locked
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(hx), float(hy), float(hz))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(LID_R, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(1.0e4); k.CreateBreakTorqueAttr(float(ld["latch_torque_Nm"]))
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"hinge": HINGE_J, "latch": LATCH_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Tubes/" in p and "/Lid" in p: return "other lid"
    if "/Tubes/" in p: return "tubes"
    if "/Block" in p: return "block"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def lid_angle(st):
    """How far the red lid is open (deg): the angle of its tab's direction above the -x axis, about the hinge."""
    d = _R(st["quat_wxyz"]) @ np.array([-1.0, 0.0, 0.0])
    return math.degrees(math.atan2(float(d[2]), float(-d[0])))


def extra_state(env):
    """30 Hz: lid_deg (how far the red lid is open), popped (latched: open more than 2 deg: the latch gave), open (latched:
    past upright, 90 deg); the events lid_popped, lid_past_upright."""
    st = getattr(env, "_ld", None)
    if st is None:
        st = env._ld = {"popped": False, "up": False}
    a = lid_angle(env.part_state("lid"))
    if not st["popped"] and a > 2.0:
        st["popped"] = True
        env.event("lid_popped", deg=round(a, 2), label="the red lid popped")
    if not st["up"] and a > 90.0:
        st["up"] = True
        env.event("lid_past_upright", deg=round(a, 2), label="the red lid is past upright")
    return {"lid_deg": round(a, 2), "popped": bool(st["popped"]), "past_upright": bool(st["up"])}


def hud(env):
    try:
        a = lid_angle(env.part_state("lid"))
        return f"Measured: red lid {a:.0f} deg open (it stays open past 90; counts from {OPEN_DEG:.0f})"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; tb = sp["tube"]; ld = sp["lid"]
    s = env.part_state("lid"); a = lid_angle(s)
    R = _R(s["quat_wxyz"]); p = np.asarray(s["pos"], float)
    tab_mid = p + R @ np.array([-LID_R - TAB[0] / 2, 0.0, 0.0])
    objs = {"lid": {"pos": np.round(p, 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "open_deg": round(a, 2),
                    "tab_mid_underside_xyz": np.round(tab_mid, 5).tolist(), "r_m": LID_R, "thickness_m": LID_T,
                    "tab_m": list(TAB), "mass_kg": LID_MASS, "col": tb["col"], "row": tb["row"],
                    "note": "pos = the middle of the lid's underside (on the rim while closed); its tab points -x; it turns about "
                            "hinge_xyz (axis y; opening lifts the tab); how hard its latch holds is not reported"}}
    fx = {"block": {"center_xy": sp["block"]["center_xy"], "cols": COLS, "rows": ROWS, "pitch_m": PITCH, "tubes_xy": sp["block"]["tubes_xy"],
                    "top_z": sp["block"]["top_z"], "size_m": sp["block"]["size"],
                    "note": "columns along x, rows along y; every tube static, every lid but the red one static and closed"},
          "red_tube": {"xy": tb["xy"], "rim_top_z": tb["rim_top_z"], "rim_r_m": RIM_R, "body_r_m": BODY_R},
          "hinge_xyz": ld["hinge_xyz"], "open_max_deg": OPEN_MAX,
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
    return env.tcp()


def CAMERAS(spec):
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "block_top": ((0.36, -0.02, BT + 0.35), (0.44, 0.04, BT + 0.045), 35.0),   # the block from above
        "block_side": ((0.44, -0.30, BT + 0.12), (0.44, 0.04, BT + 0.045), 40.0),   # from the side
    }
