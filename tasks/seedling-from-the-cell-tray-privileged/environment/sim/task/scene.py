"""Scene module of the RoboDIY Exam task seedling-from-the-cell-tray.

Move the marked seedling, with its plug of soil, from the cell tray into the pot.

A kitchen counter by the window with a small nursery on it. A cell tray of seedlings (4 x 6 square cells, 24 mm apart,
22 mm across and 35 mm deep, 2 mm walls) stands on a low wire rack, its underside 60 mm above the counter; every cell
holds a plug of soil 21.4 mm across and 30 mm tall, its top 5 mm below the cell's rim, with a seedling on it. One
seedling, in the second column from the front, has a red marker. Each cell's floor has a square drain hole 6 mm across
under the plug's middle. The plugs fill their cells: nothing of them can be gripped from above (the fingertips, 9 mm
thick, do not go down beside a plug), and the marked plug's roots hold it in its cell until it is pushed up from below
hard enough (hidden: 3-6 N); once loose it slides in its cell with a little friction and stays where it is pushed. A
pot of soil stands on the counter.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the
marked plug can touch is a real PhysX collider (the counter, the rack's rails and legs, the tray's walls and its cell
floors round the drain holes, the 23 other plugs: static; the pot's wall and its soil: static; the marked plug: a rigid
body); the kitchen around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the roots: a breakable D6 joint world -> plug that stops it rising (transZ -10..0 mm; rotations locked); PhysX breaks
    it when the push exceeds the hidden force;
  * the cell's friction: a D6 joint world -> plug that keeps it upright (rotX, rotY locked) with a linear drive along z
    (velocity target 0, damping 1e4, force capped at 0.8 N): it slides under more than 0.8 N and stays put under its
    weight (0.2 N); the runtime hook lowers this joint's break force and torque to 0.01 N / 1e-4 N m once the plug is out
    of the tray (it then breaks: the plug is free).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "seedling-from-the-cell-tray"
TITLE = "Seedling from the cell tray"
GOAL = "Move the marked seedling, with its plug of soil, from the cell tray into the pot."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 68000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the roots and the cell's friction = declared joints (the roots' hold is hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the marked seedling's roots hold its plug."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.95, -0.85, 1.40), (0.46, -0.04, 0.95), 28.0)
PIP_OFF = (0.12, -0.14, 0.06)
PIP_FOCAL = 40.0
PARTS = {"plug": ROOT + "/Plug"}
SEALABLE = {"plug": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
ROOTS_J = ROOT + "/Mech/Roots"
SLIDE_J = ROOT + "/Mech/CellFriction"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
COLS, ROWS, PITCH, WALL = 4, 6, 0.024, 0.002  # the tray: columns along x (from the front), rows along y
CELL_D, FLOOR_T, HOLE = 0.035, 0.002, 0.006   # cell depth above its floor, floor thickness, drain hole (square)
RACK_H = 0.060                                # the tray's underside above the counter
PLUG = (0.0214, 0.0214, 0.030)
PLUG_MASS = 0.020
SLIDE_N = 0.8
POT_R, POT_T, POT_H, SOIL_DOWN = 0.040, 0.004, 0.070, 0.020


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    cx, cy = 0.46 + j(0.015), 0.06 + j(0.020)
    row = int(rng.integers(1, ROWS - 1)); col = 1                      # second column from the front, never at a side
    px, py = 0.40 + j(0.010), -0.20 + j(0.010)
    stick = float(rng.uniform(3.0, 6.0))      # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    X, Y = COLS * PITCH + WALL, ROWS * PITCH + WALL
    x0, y0 = cx - X / 2, cy - Y / 2
    cells = [[x0 + WALL / 2 + PITCH / 2 + c * PITCH, y0 + WALL / 2 + PITCH / 2 + r * PITCH] for r in range(ROWS) for c in range(COLS)]
    t = cells[row * COLS + col]
    floor_top = BT + RACK_H + FLOOR_T
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": floor_top + CELL_D + 0.10,
        "tray": {"center_xy": r5([cx, cy]), "size": [round(X, 4), round(Y, 4), round(FLOOR_T + CELL_D, 4)], "cols": COLS, "rows": ROWS,
                 "pitch": PITCH, "wall": WALL, "cells_xy": [r5(c_) for c_ in cells], "bottom_z": round(BT + RACK_H, 5),
                 "floor_top_z": round(floor_top, 5), "top_z": round(floor_top + CELL_D, 5), "hole": HOLE},
        "plug": {"row": row, "col": col, "xy": r5(t), "size": list(PLUG), "mass": PLUG_MASS, "stick_N": round(stick, 4),
                 "slide_N": SLIDE_N},
        "pot": {"center_xy": r5([px, py]), "r": POT_R, "wall": POT_T, "top_z": round(BT + POT_H, 5),
                "soil_z": round(BT + POT_H - SOIL_DOWN, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["plug.stick_N (how hard the marked seedling's roots hold its plug in the cell)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------- the kitchen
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
    A.prism(P + "/Kettle", (0.62, 0.58, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (0.20, 0.55, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.20 + dx, 0.55 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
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



def _seedling(A, P, mat_leaf, mat_stem, marker=None):
    """A seedling on a plug (visual): a stem and two leaves; a red marker stake for the marked one."""
    A.prism(P + "/Stem", (0.0, 0.0, PLUG[2] + 0.012), 0.0012, 0.024, mat_stem, 8)
    A.box(P + "/LeafA", (0.006, 0.0, PLUG[2] + 0.024), (0.012, 0.006, 0.0008), mat_leaf, .0003)
    A.box(P + "/LeafB", (-0.006, 0.0, PLUG[2] + 0.026), (0.012, 0.006, 0.0008), mat_leaf, .0003)
    if marker is not None:
        A.box(P + "/Marker", (0.0, 0.008, PLUG[2] + 0.015), (0.0015, 0.0015, 0.030), marker, .0002)
        A.box(P + "/MarkerFlag", (0.0, 0.008, PLUG[2] + 0.028), (0.0016, 0.010, 0.006), marker, .0002)


def add_task(A, spec):
    """The wire rack (static rails and legs), the cell tray (static walls and cell floors round the drain holes), 23
    static plugs, the marked plug (a rigid body on the declared roots and friction joints, post_build), the pot (static
    wall and soil)."""
    tr = spec["tray"]; cx, cy = tr["center_xy"]; X, Y, _ = tr["size"]; x0, y0 = cx - X / 2, cy - Y / 2
    zb = tr["bottom_z"]; zf = tr["floor_top_z"]; zt = tr["top_z"]
    black = A.mat("TrayBlack", (.05, .05, .055), .6); wire = A.mat("RackWire", (.75, .76, .78), .3, .9)
    soil = A.mat("PlugSoil", (.24, .16, .10), .9); leaf = A.mat("Leaf", (.25, .55, .18), .5); stem = A.mat("Stem", (.40, .58, .25), .5)
    red = A.mat("MarkerRed", (.85, .08, .06), .4)
    pm = A.pmat("tray_pp", .45, .4); pm_soil = A.pmat("plug_soil", .7, .6)
    T = ROOT + "/Tray"
    # ---- the rack: two rails along x under the tray's side edges, four legs
    for s_, yr in (("N", y0 + 0.006), ("P", y0 + Y - 0.006)):
        A.collider_box(T + f"/Rail{s_}Col", (cx, yr, zb - 0.005), (X + 0.012, 0.010, 0.010), pm, .0003)
        A.box(T + f"/Rail{s_}", (cx, yr, zb - 0.005), (X + 0.012, 0.010, 0.010), wire, .002)
        for e, xr in (("F", x0 - 0.001), ("B", x0 + X + 0.001)):
            A.collider_box(T + f"/Leg{s_}{e}Col", (xr, yr, BT + (RACK_H - 0.010) / 2), (0.008, 0.008, RACK_H - 0.010), pm, .0003)
            A.box(T + f"/Leg{s_}{e}", (xr, yr, BT + (RACK_H - 0.010) / 2), (0.008, 0.008, RACK_H - 0.010), wire, .002)
    # ---- the tray: walls between the cells (full height), the cells' floors round the drain holes
    for k in range(COLS + 1):
        xw = x0 + WALL / 2 + k * PITCH
        A.collider_box(T + f"/WallX{k}", (xw, cy, (zb + zt) / 2), (WALL, Y, zt - zb), pm, .0002)
        A.box(T + f"/WallX{k}Vis", (xw, cy, (zb + zt) / 2), (WALL, Y, zt - zb), black, .0003)
    for k in range(ROWS + 1):
        yw = y0 + WALL / 2 + k * PITCH
        A.collider_box(T + f"/WallY{k}", (cx, yw, (zb + zt) / 2), (X, WALL, zt - zb), pm, .0002)
        A.box(T + f"/WallY{k}Vis", (cx, yw, (zb + zt) / 2), (X, WALL, zt - zb), black, .0003)
    inner = PITCH - WALL; h = HOLE / 2
    for k, (x, y) in enumerate(tr["cells_xy"]):
        for n, c, sz in (("S", (x, y - (h + inner / 2) / 2, (zb + zf) / 2), (inner, inner / 2 - h, FLOOR_T)),
                         ("N", (x, y + (h + inner / 2) / 2, (zb + zf) / 2), (inner, inner / 2 - h, FLOOR_T)),
                         ("W", (x - (h + inner / 2) / 2, y, (zb + zf) / 2), (inner / 2 - h, HOLE, FLOOR_T)),
                         ("E", (x + (h + inner / 2) / 2, y, (zb + zf) / 2), (inner / 2 - h, HOLE, FLOOR_T))):
            A.collider_box(T + f"/Floor{k:02d}{n}", c, sz, pm, .0002)
            A.box(T + f"/Floor{k:02d}{n}Vis", c, sz, black, .0002)
    # ---- the plugs: 23 static, the marked one a rigid body
    tk = spec["plug"]["row"] * COLS + spec["plug"]["col"]
    for k, (x, y) in enumerate(tr["cells_xy"]):
        if k == tk:
            continue
        Q = ROOT + f"/Plugs/P{k:02d}"
        A.collider_box(Q + "Col", (x, y, zf + PLUG[2] / 2), PLUG, pm_soil, .0002)
        A.xform(Q, (x, y, zf), 0.0)
        A.box(Q + "/Soil", (0.0, 0.0, PLUG[2] / 2), PLUG, soil, .002)
        _seedling(A, Q, leaf, stem)
    x, y = spec["plug"]["xy"]
    Pp = PARTS["plug"]
    S._rigid(A, Pp, (x, y, zf), 0.0, PLUG_MASS)
    A.collider_box(Pp + "/Col", (0.0, 0.0, PLUG[2] / 2), PLUG, pm_soil, .0002)
    A.box(Pp + "/Soil", (0.0, 0.0, PLUG[2] / 2), PLUG, soil, .002)
    _seedling(A, Pp, leaf, stem, marker=red)
    # ---- the pot: a wall of convex sectors and a soil disc
    pt = spec["pot"]; qx, qy = pt["center_xy"]; O = ROOT + "/Pot"
    terr = A.mat("Terracotta", (.72, .36, .22), .7); pm_pot = A.pmat("pot_clay", .6, .55)
    n = 24; half = math.pi / n
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c_, s_ = math.cos(a + da), math.sin(a + da)
            for rr in ((POT_R - POT_T) / math.cos(half), POT_R / math.cos(half)):
                for z in (BT, BT + POT_H):
                    pts.append([qx + rr * c_, qy + rr * s_, z])
        hh = A.hull(O + f"/Wall{k:02d}", pts, None); A.make_collider(hh, pm_pot, .0003); UsdGeom.Imageable(hh).MakeInvisible()
    A.prism(O + "/Vis", (qx, qy, BT + POT_H / 2), POT_R, POT_H, terr, 32)
    A.prism(O + "/Rim", (qx, qy, BT + POT_H - 0.003), POT_R + 0.003, 0.006, terr, 32)
    sp = [[qx + (POT_R - POT_T) * math.cos(2 * math.pi * k / 24), qy + (POT_R - POT_T) * math.sin(2 * math.pi * k / 24), z]
          for k in range(24) for z in (BT, pt["soil_z"])]
    hs = A.hull(O + "/Soil", sp, None); A.make_collider(hs, pm_soil, .0003); UsdGeom.Imageable(hs).MakeInvisible()
    A.prism(O + "/SoilVis", (qx, qy, pt["soil_z"] - 0.001), POT_R - POT_T, 0.002, soil, 32)
    return {"tray": T, "plug": Pp, "pot": O}


def post_build(H, spec):
    """Declared mechanisms: the roots = a breakable D6 joint world -> plug (transZ -10..0 mm: it cannot rise; rotations
    locked; break force = the hidden hold); the cell's friction = a D6 joint world -> plug, upright (rotX, rotY locked),
    with a capped linear drive along z (velocity target 0, damping 1e4, force cap 0.8 N), breakable at 1e4 N until the
    runtime hook lowers it."""
    stage = H["stage"]; pl = spec["plug"]; x, y = pl["xy"]; zf = spec["tray"]["floor_top_z"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.Joint.Define(stage, ROOTS_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["plug"])])
    kp = k.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(kp, "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(0.0)
    for ax in ("rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(x), float(y), float(zf))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(pl["stick_N"])); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    f = UsdPhysics.Joint.Define(stage, SLIDE_J)
    f.GetBody1Rel().SetTargets([Sdf.Path(PARTS["plug"])])
    fp = f.GetPrim()
    for ax in ("rotX", "rotY"):                                       # upright while in its cell
        la = UsdPhysics.LimitAPI.Apply(fp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    d = UsdPhysics.DriveAPI.Apply(fp, "transZ")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(1.0e4); d.CreateTargetVelocityAttr(0.0)
    d.CreateMaxForceAttr(float(pl["slide_N"]))
    PhysxSchema.PhysxJointAPI.Apply(fp)
    f.CreateLocalPos0Attr(Gf.Vec3f(float(x), float(y), float(zf))); f.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    f.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); f.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    f.CreateBreakForceAttr(1.0e4); f.CreateBreakTorqueAttr(1.0e4)
    f.CreateCollisionEnabledAttr(False); f.CreateJointEnabledAttr(True)
    return {"roots": ROOTS_J, "cell_friction": SLIDE_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Plugs/" in p: return "other plug"
    if "/Tray" in p: return "tray"
    if "/Pot" in p: return "pot"
    if "/Bench/" in p: return "counter"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def plug_geom(spec, st):
    """The plug now: its bottom's middle, its rise above the cell's floor, tilt, its middle from the pot's axis and its
    bottom above the pot's soil (m)."""
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    c = p + R @ np.array([0.0, 0.0, PLUG[2] / 2])
    tr = spec["tray"]; X, Y, _ = tr["size"]; cx, cy = tr["center_xy"]
    over = bool(abs(c[0] - cx) < X / 2 and abs(c[1] - cy) < Y / 2)
    pt = spec["pot"]
    return {"p": p, "rise": float(p[2] - tr["floor_top_z"]), "tilt": tilt, "over_tray": over,
            "pot_r": float(np.hypot(c[0] - pt["center_xy"][0], c[1] - pt["center_xy"][1])), "pot_up": float(p[2] - pt["soil_z"])}


def extra_state(env):
    """30 Hz: plug_rise_mm (the marked plug's bottom above its cell's floor), loose (latched: risen 2 mm: the roots gave),
    out (latched: its bottom above the tray's top, or it is off the tray: the runtime hook then lowers the cell-friction
    joint's break force and torque), pot_r_mm, pot_up_mm (its middle from the pot's axis, its bottom above the soil),
    plug_tilt_deg; the events plug_loose, plug_out."""
    st = getattr(env, "_sd", None)
    if st is None:
        st = env._sd = {"loose": False, "out": False, "changes": []}
    g = plug_geom(env.spec, env.part_state("plug")); tnow = round(float(env.world.current_time), 4)
    if not st["loose"] and g["rise"] > 0.002:
        st["loose"] = True
        env.event("plug_loose", rise_mm=round(1000 * g["rise"], 2), label="the marked plug came loose")
    if not st["out"] and (g["p"][2] > env.spec["tray"]["top_z"] + 0.001 or not g["over_tray"]):
        st["out"] = True
        jt = UsdPhysics.Joint(env.stage.GetPrimAtPath(SLIDE_J))
        jt.GetBreakForceAttr().Set(0.01); jt.GetBreakTorqueAttr().Set(0.0001)
        st["changes"].append({"joint": SLIDE_J, "change": "breakForce -> 0.01 N, breakTorque -> 1e-4 N m (the plug is out of the tray)", "t": tnow})
        env.event("plug_out", label="the marked plug is out of the tray")
    return {"plug_rise_mm": round(1000 * g["rise"], 2), "loose": bool(st["loose"]), "out": bool(st["out"]),
            "pot_r_mm": round(1000 * g["pot_r"], 2), "pot_up_mm": round(1000 * g["pot_up"], 2), "plug_tilt_deg": round(g["tilt"], 2)}


def audit_extra(env):
    st = getattr(env, "_sd", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the roots are a breakable D6 joint world -> plug (no rise; hidden break force); the cell's friction a D6 "
                    "joint world -> plug (upright) with a capped linear drive (0.8 N), whose break force and torque the "
                    "runtime hook lowers once the plug is out of the tray. No pose writes to parts."}


def hud(env):
    try:
        g = plug_geom(env.spec, env.part_state("plug"))
        return f"Measured: marked plug {1000 * g['rise']:.0f} mm up its cell; {1000 * g['pot_r']:.0f} mm from the pot's axis"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    p = np.asarray(env.part_state("plug")["pos"], float)
    return p + np.array([0.0, 0.0, PLUG[2]])


def privileged_observation(env):
    sp = env.spec; tr = sp["tray"]; pl = sp["plug"]; pt = sp["pot"]
    s = env.part_state("plug"); g = plug_geom(sp, s)
    x, y = pl["xy"]
    objs = {"plug": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "size_m": list(PLUG),
                     "mass_kg": PLUG_MASS, "rise_m": round(g["rise"], 5), "row": pl["row"], "col": pl["col"],
                     "note": "pos = the middle of the marked plug's underside; its roots hold it in its cell until it is pushed up "
                             "hard enough (not reported); loose, it slides with ~0.8 N of friction"}}
    fx = {"tray": {"center_xy": tr["center_xy"], "size_m": tr["size"], "cols": COLS, "rows": ROWS, "pitch_m": PITCH, "wall_m": WALL,
                   "cells_xy": tr["cells_xy"], "bottom_z": tr["bottom_z"], "floor_top_z": tr["floor_top_z"], "top_z": tr["top_z"],
                   "drain_hole_m": HOLE, "marked_cell_xy": [x, y],
                   "note": "columns along x (column 0 at the front, -x), rows along y; each cell's floor has a square drain hole "
                           "at its middle; the rack's rails run along x under the tray's two side edges (y), its legs at the corners"},
          "pot": {"center_xy": pt["center_xy"], "r_m": POT_R, "wall_m": POT_T, "top_z": pt["top_z"], "soil_z": pt["soil_z"]},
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


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "tray_top": ((0.36, -0.02, BT + 0.45), (0.46, 0.06, BT + 0.10), 30.0),     # the tray from above
        "tray_under": ((0.30, -0.25, BT + 0.05), (0.46, 0.06, BT + 0.05), 30.0),   # low, under the tray
        "pot": ((0.55, -0.45, BT + 0.35), (0.40, -0.20, BT + 0.04), 26.0),
    }
