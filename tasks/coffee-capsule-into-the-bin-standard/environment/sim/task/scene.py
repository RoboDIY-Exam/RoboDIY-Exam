"""Scene module of the RoboDIY Exam task coffee-capsule-into-the-bin.

Take the used capsule out of the coffee machine into the capsule bin, and close the machine's lever.

A home kitchen. On the counter stands a capsule coffee machine (160 x 120 x 240 mm). Its brew lever (a bar 150 mm long
along x, 60 mm wide, 30 mm thick, 0.25 kg; a handle 30 mm long, 40 mm wide and 8 mm thick sticks out of its front end)
lies shut on the machine's top, hinged at its back bottom edge: lifted by the handle round the hinge it opens up to
105 deg (past about 80 deg it stays open, short of that it falls shut, damped). Under it, in the brew chamber, sits
the used capsule (a rim 37.4 mm across, its body a cone from 30 to 24 mm, 28 mm long, 12 g): its rim lies flush in a
counterbore 0.3 mm wider all round and its foil lid is flat; the pierced capsule sticks in the chamber (hidden: 3-6 N
to pull it out). Nothing of it sticks out: the fingertips find no edge. A capsule bin (an open box) stands on the
counter in front of the robot.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool, the
lever or the capsule can touch is a real PhysX collider (the counter, the machine's case round the chamber, the
chamber's counterbore and bore, the bin: static; the lever and the capsule: rigid bodies); the kitchen around is
visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the lever's hinge: a revolute joint world -> lever about y at its back bottom edge (0 to 105 deg), with an angular
    damping drive (0.002 N m per deg/s): it falls shut gently;
  * the capsule's stick: a D6 joint world -> capsule, rotations locked, x and y left to the bore, z limited to 0..10
    mm down (only a pull up loads it: the counterbore carries its weight), breaking at the hidden stick force.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "coffee-capsule-into-the-bin"
TITLE = "Coffee capsule into the bin"
GOAL = "Take the used capsule out of the coffee machine into the capsule bin, and close the machine's lever."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 75000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · lever hinge and capsule stick = declared joints (the stick hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the used capsule sticks in the chamber."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.95, -0.85, 1.40), (0.48, 0.02, 0.98), 28.0)
PIP_OFF = (0.12, -0.14, 0.06)
PIP_FOCAL = 40.0
PARTS = {"capsule": ROOT + "/Capsule", "lever": ROOT + "/Lever"}
SEALABLE = {"capsule": True, "lever": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HINGE_J = ROOT + "/Mech/LeverHinge"
STICK_J = ROOT + "/Mech/CapsuleStick"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
MACH = (0.160, 0.120, 0.240)                  # the machine: x (deep), y (wide), height
CHAMBER_DX = -0.020                           # the chamber's axis from the machine's middle (along x)
RIM_R, RIM_T = 0.0187, 0.0015                 # the capsule's rim: radius, thickness
CB_R, CB_D = 0.0190, 0.0015                   # the chamber's counterbore (the rim lies flush in it)
BODY_R0, BODY_R1, BODY_L = 0.0150, 0.0120, 0.028   # the capsule's body: radius under the rim, at its end; length
BORE_R, BORE_D = 0.0165, 0.034                # the chamber's bore under the counterbore
CAP_MASS = 0.012
STICK = (3.0, 6.0)                            # the pierced capsule's stick (N; hidden)
LEVER = (0.150, 0.060, 0.030)                 # the lever: length (x), width (y), thickness
HANDLE = (0.030, 0.040, 0.008)                # its handle: beyond the lever's front, width, thickness
LEVER_MASS, LEVER_GAP, OPEN_MAX = 0.25, 0.0005, 105.0
BIN = (0.110, 0.110, 0.003, 0.060)            # the capsule bin: outside x, y; floor; walls' height above the floor


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    mx, my = 0.55 + j(0.012), 0.08 + j(0.020)
    kx, ky = 0.36 + j(0.010), -0.24 + j(0.010)
    stick = float(rng.uniform(*STICK))                                 # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + MACH[2]
    cx = mx + CHAMBER_DX
    hinge = [mx + MACH[0] / 2, my, top + LEVER_GAP]                     # the lever's back bottom edge, over the back face
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": top + 0.20,
        "machine": {"center_xy": r5([mx, my]), "size": list(MACH), "top_z": round(top, 5)},
        "chamber": {"xy": r5([cx, my]), "counterbore": [CB_R, CB_D], "bore": [BORE_R, BORE_D]},
        "capsule": {"xy": r5([cx, my]), "top_z": round(top, 5), "rim": [RIM_R, RIM_T], "body": [BODY_R0, BODY_R1, BODY_L], "mass": CAP_MASS,
                    "stick_N": round(stick, 3)},
        "lever": {"hinge_xyz": r5(hinge), "size": list(LEVER), "handle": list(HANDLE), "mass": LEVER_MASS, "open_max_deg": OPEN_MAX,
                  "front_x": round(mx - 0.070, 5)},
        "bin": {"center_xy": r5([kx, ky]), "size": list(BIN), "floor_z": round(BT + BIN[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["capsule.stick_N (how hard the pierced capsule sticks in the chamber)"],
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
def _circle(n, r, z, x=0.0, y=0.0):
    return [[x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n), z] for k in range(n)]


def _ring(A, P, x, y, ri, ro, z0, z1, pm, n=24, mat=None, invisible=True):
    """n convex segments of a ring (inner faces at ri, outer at ro)."""
    half = math.pi / n
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c_, s_ = math.cos(a + da), math.sin(a + da)
            for rr in (ri / math.cos(half), ro / math.cos(half)):
                for z in (z0, z1):
                    pts.append([x + rr * c_, y + rr * s_, z])
        h = A.hull(f"{P}/Seg{k:02d}", pts, mat); A.make_collider(h, pm, .0004)
        if invisible:
            UsdGeom.Imageable(h).MakeInvisible()


def add_task(A, spec):
    """The machine (its case a static collider round a square well under the chamber; the chamber's counterbore ring and
    bore ring, its floor), the drip tray and the water tank (visual), the lever (a rigid body, origin = its back bottom
    edge's middle: the bar and its handle), the capsule (a rigid body, origin = the middle of its foil lid: rim, body),
    the capsule bin."""
    m = spec["machine"]; mx, my = m["center_xy"]; top = m["top_z"]; X, Y, H = MACH
    c = spec["chamber"]; cx, cy = c["xy"]
    body = A.mat("MachineRed", (.55, .06, .07), .35, .2); black = A.mat("MachineBlack", (.04, .04, .045), .4, .3)
    chrome = A.mat("MachineChrome", (.80, .81, .83), .15, .95); pm = A.pmat("machine", .5, .45)
    P = ROOT + "/Machine"
    A.box(P + "/Case", (mx, my, BT + H / 2), (X, Y, H), body, .012)
    w = 0.022
    x0, x1, y0, y1 = mx - X / 2, mx + X / 2, my - Y / 2, my + Y / 2
    for n_, (cx_, cy_, sx, sy) in {"CaseA": ((x0 + cx - w) / 2, my, cx - w - x0, Y), "CaseB": ((cx + w + x1) / 2, my, x1 - cx - w, Y),
                                   "CaseC": (cx, (y0 + cy - w) / 2, 2 * w, cy - w - y0), "CaseD": (cx, (cy + w + y1) / 2, 2 * w, y1 - cy - w)}.items():
        A.collider_box(P + f"/{n_}", (cx_, cy_, BT + H / 2), (sx, sy, H), pm, .0005)
    zf = top - CB_D - BORE_D
    A.collider_box(P + "/WellFloor", (cx, cy, (BT + zf) / 2), (2 * w, 2 * w, zf - BT), pm, .0005)
    _ring(A, P + "/Counterbore", cx, cy, CB_R, 0.032, top - CB_D, top, pm, n=28)
    _ring(A, P + "/Bore", cx, cy, BORE_R, 0.032, zf, top - CB_D, pm, n=28)
    A.prism(P + "/ChamberShade", (cx, cy, top + 0.0001), CB_R, 0.0002, A.mat("ChamberShade", (.02, .02, .02), .7), 40)
    A.box(P + "/DripTray", (x0 - 0.020, my, BT + 0.010), (0.045, Y - 0.01, 0.020), chrome, .003)
    A.box(P + "/DripGrid", (x0 - 0.020, my, BT + 0.0205), (0.040, Y - 0.02, 0.001), black, .0005)
    A.box(P + "/Spout", (x0 - 0.010, my, BT + 0.12), (0.030, 0.030, 0.020), black, .003)
    A.box(P + "/Tank", (x1 + 0.025, my, BT + 0.11), (0.045, Y - 0.02, 0.20), A.mat("TankBlue", (.55, .70, .80), .1, 0.0, opacity=0.5), .004)
    A.box(P + "/Button", (x0 - 0.0005, my + 0.035, top - 0.03), (0.002, 0.016, 0.016), chrome, .001)
    # the lever
    lv = spec["lever"]; hx, hy, hz = lv["hinge_xyz"]; L = PARTS["lever"]; Lx, Ly, Lt = LEVER
    S._rigid(A, L, (hx, hy, hz), 0.0, LEVER_MASS)
    A.box(L + "/Bar", (-Lx / 2, 0.0, Lt / 2), (Lx, Ly, Lt), black, .006)
    A.collider_box(L + "/BarCol", (-Lx / 2, 0.0, Lt / 2), (Lx, Ly, Lt), pm, .0005)
    hz_ = Lt - 0.004 - HANDLE[2] / 2                                     # the handle's middle, 4 mm under the bar's top
    A.box(L + "/Handle", (-Lx - HANDLE[0] / 2, 0.0, hz_), HANDLE, chrome, .002)
    A.collider_box(L + "/HandleCol", (-Lx - HANDLE[0] / 2, 0.0, hz_), HANDLE, A.pmat("lever_handle", .6, .55), .0004)
    A.box(L + "/Badge", (-Lx / 2, 0.0, Lt + 0.0002), (0.04, 0.02, 0.0004), chrome, .0001)
    # the capsule
    C = PARTS["capsule"]
    S._rigid(A, C, (cx, cy, top), 0.0, CAP_MASS)
    alu = A.mat("CapsuleGold", (.78, .58, .20), .3, .85); foil = A.mat("CapsuleFoil", (.75, .70, .62), .35, .8)
    pc = A.pmat("capsule_alu", .4, .35)
    h = A.hull(C + "/Rim", _circle(32, RIM_R, -RIM_T) + _circle(32, RIM_R, 0.0), alu); A.make_collider(h, pc, .0003)
    h = A.hull(C + "/Body", _circle(32, BODY_R0, -RIM_T) + _circle(32, BODY_R1, -RIM_T - BODY_L), alu); A.make_collider(h, pc, .0003)
    A.prism(C + "/Foil", (0.0, 0.0, 0.0002), RIM_R - 0.0015, 0.0004, foil, 40)
    A.prism(C + "/Pierce", (0.0, 0.0, 0.0005), 0.002, 0.0004, A.mat("PierceDark", (.15, .1, .05), .6), 12)
    # the capsule bin
    b = spec["bin"]; bx, by = b["center_xy"]; Bx, By, Bf, Bw = BIN; bm = A.mat("BinGrey", (.25, .27, .29), .5); pb = A.pmat("bin", .6, .5)
    A.box(ROOT + "/Bin/Floor", (bx, by, BT + Bf / 2), (Bx, By, Bf), bm, .001)
    A.collider_box(ROOT + "/Bin/FloorCol", (bx, by, BT + Bf / 2), (Bx, By, Bf), pb, .0004)
    for n_, (cx_, cy_, sx_, sy_) in {"N": (bx, by + By / 2 - 0.0015, Bx, 0.003), "S": (bx, by - By / 2 + 0.0015, Bx, 0.003),
                                     "E": (bx + Bx / 2 - 0.0015, by, 0.003, By), "W": (bx - Bx / 2 + 0.0015, by, 0.003, By)}.items():
        A.box(ROOT + f"/Bin/Wall{n_}", (cx_, cy_, BT + Bf + Bw / 2), (sx_, sy_, Bw), bm, .0005)
        A.collider_box(ROOT + f"/Bin/Wall{n_}Col", (cx_, cy_, BT + Bf + Bw / 2), (sx_, sy_, Bw), pb, .0004)
    for k in range(3):                                                 # a few used capsules already in it (visual)
        A.prism(ROOT + f"/Bin/Old{k}", (bx - 0.03 + 0.03 * k, by + 0.02 * (k - 1), BT + Bf + 0.016), BODY_R0, 0.026,
                A.mat(f"OldCapsule{k}", [(.30, .25, .55), (.10, .35, .20), (.70, .45, .15)][k], .35, .8), 20)
    return {"machine": P, "lever": L, "capsule": C, "bin": ROOT + "/Bin"}


def post_build(H, spec):
    """Declared mechanisms: the lever's hinge (a revolute joint world -> lever about y at its back bottom edge, 0 to 105 deg,
    with an angular damping drive) and the capsule's stick (a D6 joint world -> capsule: rotations locked, z 0..10 mm
    down, breaking at the hidden stick force)."""
    stage = H["stage"]; lv = spec["lever"]; hx, hy, hz = lv["hinge_xyz"]; cp = spec["capsule"]; cx, cy = cp["xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    h = UsdPhysics.RevoluteJoint.Define(stage, HINGE_J)
    h.GetBody1Rel().SetTargets([Sdf.Path(PARTS["lever"])])
    h.CreateAxisAttr("Y"); h.CreateLowerLimitAttr(0.0); h.CreateUpperLimitAttr(OPEN_MAX)
    h.CreateLocalPos0Attr(Gf.Vec3f(float(hx), float(hy), float(hz))); h.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    h.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); h.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    d = UsdPhysics.DriveAPI.Apply(h.GetPrim(), "angular")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(0.002); d.CreateTargetVelocityAttr(0.0); d.CreateMaxForceAttr(5.0)
    PhysxSchema.PhysxJointAPI.Apply(h.GetPrim())
    h.CreateCollisionEnabledAttr(False); h.CreateJointEnabledAttr(True)
    k = UsdPhysics.Joint.Define(stage, STICK_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["capsule"])])
    kp = k.GetPrim()
    for ax in ("rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    la = UsdPhysics.LimitAPI.Apply(kp, "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(cx), float(cy), float(cp["top_z"]))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(cp["stick_N"]) + CAP_MASS * 9.81); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"lever_hinge": HINGE_J, "capsule_stick": STICK_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))




# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Machine" in p: return "machine"
    if "/Bin" in p: return "bin"
    if "/Bench/" in p: return "counter"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def lever_angle(st):
    d = _R(st["quat_wxyz"]) @ np.array([-1.0, 0.0, 0.0])
    return math.degrees(math.atan2(float(d[2]), float(-d[0])))


def capsule_geom(spec, st):
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); b = spec["bin"]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    mid = p + R @ np.array([0.0, 0.0, -(RIM_T + BODY_L) / 2])
    return {"p": p, "tilt": tilt, "up": float(p[2] - spec["capsule"]["top_z"]), "mid": mid,
            "bin_dx": float(mid[0] - b["center_xy"][0]), "bin_dy": float(mid[1] - b["center_xy"][1]), "bin_up": float(mid[2] - b["floor_z"])}


def extra_state(env):
    """30 Hz: lever_deg (how far the machine's lever is open), capsule_up_mm (its foil lid above its place in the
    chamber), capsule_bin_dx_mm, capsule_bin_dy_mm (its middle from the bin's middle), capsule_bin_up_mm (its middle
    above the bin's floor), capsule_tilt_deg. Events: lever_open (80 deg), capsule_out (20 mm up)."""
    st = getattr(env, "_cf", None)
    if st is None:
        st = env._cf = {"open": False, "out": False}
    a = lever_angle(env.part_state("lever")); g = capsule_geom(env.spec, env.part_state("capsule"))
    if not st["open"] and a > 80.0:
        st["open"] = True
        env.event("lever_open", label="the lever is open")
    if not st["out"] and g["up"] > 0.020:
        st["out"] = True
        env.event("capsule_out", label="the capsule is out of the chamber")
    return {"lever_deg": round(a, 2), "capsule_up_mm": round(1000 * g["up"], 2), "capsule_bin_dx_mm": round(1000 * g["bin_dx"], 2),
            "capsule_bin_dy_mm": round(1000 * g["bin_dy"], 2), "capsule_bin_up_mm": round(1000 * g["bin_up"], 2),
            "capsule_tilt_deg": round(g["tilt"], 2)}


def hud(env):
    try:
        a = lever_angle(env.part_state("lever")); g = capsule_geom(env.spec, env.part_state("capsule"))
        return f"Measured: lever {a:.0f} deg open · capsule {1000 * g['up']:.0f} mm up"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return np.asarray(env.part_state("capsule")["pos"], float)


def privileged_observation(env):
    sp = env.spec; m = sp["machine"]; lv = sp["lever"]; b = sp["bin"]; ch = sp["chamber"]
    cs = env.part_state("capsule"); g = capsule_geom(sp, cs); ls = env.part_state("lever"); a = lever_angle(ls)
    R = _R(ls["quat_wxyz"]); lp = np.asarray(ls["pos"], float)
    tab = lp + R @ np.array([-LEVER[0] - HANDLE[0] / 2, 0.0, LEVER[2] - 0.004 - HANDLE[2] / 2])
    objs = {"capsule": {"pos": np.round(cs["pos"], 5).tolist(), "quat_wxyz": np.round(cs["quat_wxyz"], 5).tolist(), "up_m": round(g["up"], 5),
                        "rim_m": [RIM_R, RIM_T], "body_m": [BODY_R0, BODY_R1, BODY_L], "mass_kg": CAP_MASS,
                        "note": "pos = the middle of its foil lid (flat, 34 mm across inside the rim); its rim lies flush in the "
                                "chamber's counterbore; how hard it sticks is not reported"},
            "lever": {"pos": np.round(lp, 5).tolist(), "quat_wxyz": np.round(ls["quat_wxyz"], 5).tolist(), "open_deg": round(a, 2),
                      "handle_mid_xyz": np.round(tab, 5).tolist(), "size_m": list(LEVER), "handle_m": list(HANDLE), "mass_kg": LEVER_MASS,
                      "note": "pos = the middle of its back bottom edge (on the hinge's axis); it turns about hinge_xyz (axis y; opening "
                              "lifts its front and the handle sticking out of it); past about 80 deg it falls onto its stop at "
                              "105, short of that it falls shut (damped)"}}
    fx = {"machine": {"center_xy": m["center_xy"], "size_m": list(MACH), "top_z": m["top_z"], "hinge_xyz": lv["hinge_xyz"],
                      "open_max_deg": OPEN_MAX},
          "chamber": {"xy": ch["xy"], "counterbore_m": [CB_R, CB_D], "bore_m": [BORE_R, BORE_D]},
          "bin": {"center_xy": b["center_xy"], "outside_m": [BIN[0], BIN[1]], "floor_z": b["floor_z"], "wall_h_m": BIN[3]},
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
        "machine": ((0.30, -0.05, BT + 0.50), (0.53, 0.08, BT + 0.22), 30.0),
        "machine_side": ((0.55, -0.35, BT + 0.30), (0.55, 0.08, BT + 0.22), 30.0),
        "bin": ((0.55, -0.45, BT + 0.35), (0.36, -0.24, BT + 0.03), 26.0),
    }
