"""Scene module of the RoboDIY Exam task drawer-without-a-handle.

Pull the top drawer of the desk cabinet open, at least 120 mm, without forcing it.

A home office. On the robot's wooden desk stands a white two-drawer cabinet (300 mm deep, 400 mm wide, 240 mm tall), its
front toward the robot. Its drawers have no handles: the top drawer's front has a J-pull groove along its top edge,
6 mm wide and 14 mm deep, the only thing to pull on (the cabinet's top panel is set back 20 mm to leave it open from
above). The stock fingertips (9 mm thick) do not fit the groove, and the lacquered front is too slippery to drag open
without pressing hard on it. The drawer sticks: it only starts to move once the pull exceeds a force that is hidden.

Coordinates: metres, Z up; desk top z = 0.78, robot base on a riser plate at z = 0.788. Everything a part can touch is a
real PhysX collider (desk top, cabinet: its panels; drawer: its front around the groove, its sides, back and bottom);
the room around is visual only. The cabinet is static.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the drawer is the link of a fixed-base articulation /World/Cell/Mech/DrawerArt: a prismatic slide along the
    cabinet's depth (0 .. 180 mm out) with a damping drive (30 N s/m: the runners' drag); its collisions with the cabinet
    are filtered (the slide guides it, 2 mm clear of the opening);
  * the sticking: a breakable D6 joint world -> drawer outside the articulation that holds the slide axis at closed;
    PhysX breaks it when the pull exceeds the hidden break-away force (12-28 N).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "drawer-without-a-handle"
TITLE = "Open the drawer without a handle"
GOAL = "Pull the top drawer of the desk cabinet open, at least 120 mm, without forcing it."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 35000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · drawer = declared slide; its sticking = declared breakable joint (break-away force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the drawer sticks."
BT = 0.78                                     # desk top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.40, -1.20, 1.62), (0.47, 0.02, 0.86), 22.0)
PIP_OFF = (-0.16, -0.24, 0.14)
PIP_FOCAL = 34.0
ART = ROOT + "/Mech/DrawerArt"
PARTS = {"drawer": ART + "/Drawer"}
SEALABLE = {"drawer": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SLIDE_J = ART + "/DrawerSlide"
STICK_J = ROOT + "/Mech/DrawerStick"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

DESK_X0, DESK_X1 = -0.40, 0.85               # desk top: x and y
DESK_Y0, DESK_Y1 = -0.45, 0.75
DESK_T = 0.030
CAB = (0.300, 0.400, 0.240)                  # cabinet: depth (x), width (y), height (z); its front faces -x
PANEL = 0.016                                # carcass panel thickness
TOP_SET = 0.020                              # the top panel starts this far behind the front face
FRONT_T, FRONT_H = 0.018, 0.112              # the top drawer's front: thickness, height
FRONT_Z0 = CAB[2] - 0.014 - FRONT_H          # its bottom above the desk (its top 14 mm below the cabinet's top)
GROOVE_W, GROOVE_D, GROOVE_L, GROOVE_X = 0.006, 0.014, 0.300, 0.006   # the J-pull: width, depth, length, behind the face
DRAWER_D = 0.260                             # the drawer box: depth (its front included)
TRAVEL, DAMPING = 0.180, 30.0
DRAWER_MASS = 1.2


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    cx, cy, yaw = 0.60 + j(0.015), 0.02 + j(0.030), j(8.0)
    stick = float(rng.uniform(12.0, 28.0))    # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    fx, fy = _rot(yaw, -CAB[0] / 2, 0.0)      # the middle of the cabinet's front face
    gx, gy = _rot(yaw, -CAB[0] / 2 + GROOVE_X + GROOVE_W / 2, 0.0)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": BT + CAB[2] + 0.06,
        "desk": {"top_z": BT, "x": [DESK_X0, DESK_X1], "y": [DESK_Y0, DESK_Y1], "thickness": DESK_T},
        "cabinet": {"center_xy": r5([cx, cy]), "yaw_deg": round(yaw, 3), "size": list(CAB), "top_z": round(BT + CAB[2], 5),
                    "front_xy": r5([cx + fx, cy + fy])},
        "drawer": {"front_top_z": round(BT + FRONT_Z0 + FRONT_H, 5), "front_height": FRONT_H, "front_thickness": FRONT_T,
                   "travel": TRAVEL, "mass": DRAWER_MASS, "break_away_N": round(stick, 4)},
        "groove": {"center_xy": r5([cx + gx, cy + gy]), "width": GROOVE_W, "depth": GROOVE_D, "length": GROOVE_L,
                   "top_z": round(BT + FRONT_Z0 + FRONT_H, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["drawer.break_away_N (how hard the drawer sticks)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only home office around the desk: a wooden floor, the room's other walls, a window, a bookcase, an office
    chair and a ceiling light. No task collision (the wall behind the desk is the task's own, in add_task)."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.2, 0.0, -0.006), (7.0, 7.0, 0.012), A.mat("OakFloor", (.55, .40, .26), .55), .001, 2.0)
    for k in range(12):                                            # floor boards (visual seams)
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
    """A wooden desk (top 30 mm thick, four legs), the robot's riser plate, the wall behind it (visual), and the desk's
    things: a monitor, a keyboard, a mug and a desk lamp (visual)."""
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
    A.box(ROOT + "/WallBehind", (x1 + 0.12, 0.0, 1.4), (0.12, 4.8, 2.8), A.mat("WallPaint", (.88, .87, .82), .85), .002, 3.0)
    M = ROOT + "/DeskThings"; blk = A.mat("MonitorBlack", (.03, .03, .035), .45)
    A.box(M + "/MonitorFoot", (0.36, 0.52, BT + 0.006), (0.18, 0.22, 0.012), blk, .004)
    A.box(M + "/MonitorNeck", (0.38, 0.52, BT + 0.14), (0.03, 0.05, 0.26), blk, .004)
    A.box(M + "/Monitor", (0.36, 0.52, BT + 0.33), (0.03, 0.40, 0.30), blk, .006)
    A.box(M + "/Screen", (0.344, 0.52, BT + 0.33), (0.001, 0.37, 0.27), A.mat("ScreenBlue", (.05, .08, .14), .3, 0, emissive=(.10, .18, .35)), .0005)
    A.box(M + "/Keyboard", (0.08, 0.40, BT + 0.011), (0.14, 0.40, 0.022), A.mat("KeyboardGrey", (.20, .21, .23), .6), .004)
    A.prism(M + "/Mug", (0.20, 0.30, BT + 0.05), 0.04, 0.10, A.mat("MugTeal", (.10, .45, .50), .35), 24)
    A.prism(M + "/LampBase", (0.70, 0.55, BT + 0.012), 0.07, 0.024, blk, 24)
    A.box(M + "/LampArm", (0.70, 0.55, BT + 0.22), (0.016, 0.016, 0.40), A.mat("LampArm", (.70, .72, .74), .3, .9), .004)
    A.box(M + "/LampHead", (0.62, 0.55, BT + 0.42), (0.18, 0.08, 0.05), blk, .01)
    return {"desk_top_z": BT, "desk_x": [x0, x1], "desk_y": [y0, y1]}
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




def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


# --------------------------------------------------------------------------------------------------- the task parts
def add_task(A, spec):
    st = A.stage
    c = spec["cabinet"]; cx, cy = c["center_xy"]; yaw = c["yaw_deg"]
    D, W, H = CAB; P_ = PANEL; fx0 = -D / 2
    white = A.mat("CabinetWhite", (.93, .93, .91), .35, .05)
    edge = A.mat("CabinetEdge", (.80, .80, .78), .5)
    inside = A.mat("DrawerBirch", (.82, .70, .52), .55)
    shade = A.mat("GrooveShade", (.12, .12, .12), .8)
    pm_cab = A.pmat("cabinet_mdf", .45, .4); pm_lac = A.pmat("lacquer", .2, .15)
    PC = ROOT + "/Cabinet"
    A.xform(PC, (cx, cy, BT), yaw)
    yin = W / 2 - P_                                                 # the opening's half width between the sides
    carcass = [("SideL", (0, W / 2 - P_ / 2, H / 2), (D, P_, H)), ("SideR", (0, -W / 2 + P_ / 2, H / 2), (D, P_, H)),
               ("Bottom", (0, 0, P_ / 2), (D, 2 * yin, P_)), ("Back", (D / 2 - P_ / 2, 0, H / 2), (P_, 2 * yin, H)),
               ("Top", ((fx0 + TOP_SET + D / 2) / 2, 0, H - P_ / 2), (D - TOP_SET, W, P_)),
               ("LowerFront", (fx0 + FRONT_T / 2, 0, (P_ + 0.002 + FRONT_Z0 - 0.003) / 2), (FRONT_T, 2 * yin - 0.004, FRONT_Z0 - 0.003 - P_ - 0.002)),
               ("Rail", (fx0 + FRONT_T + 0.010, 0, FRONT_Z0 - 0.010), (0.020, 2 * yin, 0.016))]
    cols = []
    for nm_, cc, sz in carcass:
        A.box(PC + "/" + nm_, cc, sz, white, .002)
        A.collider_box(PC + "/" + nm_ + "Col", cc, sz, pm_cab, .0003); cols.append(PC + "/" + nm_ + "Col")
    A.box(PC + "/LowerGroove", (fx0 + GROOVE_X + GROOVE_W / 2, 0, FRONT_Z0 - 0.003 - 0.004), (GROOVE_W, GROOVE_L, 0.008), shade, .0005)
    A.box(PC + "/TopEdge", (fx0 + TOP_SET + 0.0005, 0, H - P_ / 2), (0.001, W, P_), edge, .0002)
    for s in (-1, 1):                                                   # plinth feet (visual)
        for t in (-1, 1):
            A.box(PC + f"/Foot{s + 1}{t + 1}", (s * (D / 2 - 0.03), t * (W / 2 - 0.03), -0.0005), (0.03, 0.03, 0.001), shade, .002)
    # ---- the top drawer: link of a fixed-base articulation (base fixed to the world at the cabinet; prismatic slide)
    q = _q(yaw); ox, oy = _rot(yaw, fx0, 0.0)
    org = Gf.Vec3f(float(cx + ox), float(cy + oy), float(BT + FRONT_Z0))      # the drawer's frame: the front's bottom middle
    art = UsdGeom.Xform.Define(st, ART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(ART + "/Base", (float(org[0]), float(org[1]), float(org[2])), yaw).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-3, 1e-3, 1e-3))
    fj = UsdPhysics.FixedJoint.Define(st, ART + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([ART + "/Base"])
    fj.CreateLocalPos0Attr().Set(org); fj.CreateLocalRot0Attr().Set(q)
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    PD = PARTS["drawer"]
    prim = S._rigid(A, PD, (float(org[0]), float(org[1]), float(org[2])), yaw, DRAWER_MASS)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(0.01, 0.01, 0.01))
    hw = yin - 0.002; gz0 = FRONT_H - GROOVE_D; L = DRAWER_D - FRONT_T
    front = [("FrontLow", (FRONT_T / 2, 0, gz0 / 2), (FRONT_T, 2 * hw, gz0)),
             ("FrontLip", (GROOVE_X / 2, 0, (gz0 + FRONT_H) / 2), (GROOVE_X, 2 * hw, GROOVE_D)),
             ("FrontInner", ((GROOVE_X + GROOVE_W + FRONT_T) / 2, 0, (gz0 + FRONT_H) / 2), (FRONT_T - GROOVE_X - GROOVE_W, 2 * hw, GROOVE_D)),
             ("FrontEndL", (GROOVE_X + GROOVE_W / 2, (GROOVE_L / 2 + hw) / 2, (gz0 + FRONT_H) / 2), (GROOVE_W, hw - GROOVE_L / 2, GROOVE_D)),
             ("FrontEndR", (GROOVE_X + GROOVE_W / 2, -(GROOVE_L / 2 + hw) / 2, (gz0 + FRONT_H) / 2), (GROOVE_W, hw - GROOVE_L / 2, GROOVE_D))]
    for nm_, cc, sz in front:
        A.box(PD + "/" + nm_, cc, sz, white, .0008)
        A.collider_box(PD + "/" + nm_ + "Col", cc, sz, pm_lac, .0002)
    A.box(PD + "/GrooveFloor", (GROOVE_X + GROOVE_W / 2, 0, gz0 + 0.0002), (GROOVE_W, GROOVE_L, 0.0004), shade, .0001)
    box = [("BoxBottom", (FRONT_T + L / 2, 0, 0.006), (L, 2 * hw - 0.004, 0.006)),
           ("BoxSideL", (FRONT_T + L / 2, hw - 0.006, 0.045), (L, 0.010, 0.080)),
           ("BoxSideR", (FRONT_T + L / 2, -hw + 0.006, 0.045), (L, 0.010, 0.080)),
           ("BoxBack", (FRONT_T + L - 0.005, 0, 0.045), (0.010, 2 * hw - 0.004, 0.080))]
    for nm_, cc, sz in box:
        A.box(PD + "/" + nm_, cc, sz, inside, .001)
        A.collider_box(PD + "/" + nm_ + "Col", cc, sz, pm_cab, .0002)
    for k, (bx_, by_, col) in enumerate([(0.08, -0.08, (.20, .35, .70)), (0.12, 0.05, (.85, .75, .20)), (0.16, 0.10, (.70, .20, .20))]):
        A.box(PD + f"/Notebook{k}", (FRONT_T + bx_, by_, 0.009 + 0.004 * k + 0.002), (0.10, 0.07, 0.004), A.mat(f"Notebook{k}", col, .6), .001)
    UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().SetTargets([Sdf.Path(p) for p in cols])
    js = UsdPhysics.PrismaticJoint.Define(st, SLIDE_J)
    js.CreateBody0Rel().SetTargets([ART + "/Base"]); js.CreateBody1Rel().SetTargets([PD])
    js.CreateAxisAttr("X"); js.CreateCollisionEnabledAttr(False)
    js.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0)); js.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    js.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); js.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    js.CreateLowerLimitAttr(float(-TRAVEL)); js.CreateUpperLimitAttr(0.001)    # minus how far it is out
    dx = UsdPhysics.DriveAPI.Apply(js.GetPrim(), "linear")
    dx.CreateTypeAttr("force"); dx.CreateStiffnessAttr(0.0); dx.CreateDampingAttr(DAMPING); dx.CreateTargetVelocityAttr(0.0)
    return {"cabinet": PC, "drawer": PD, "slide": SLIDE_J}


def post_build(H, spec):
    """Declared mechanism: the sticking = a breakable D6 joint world -> drawer (outside the articulation) at the closed
    pose that holds the slide axis (transX 0 .. 0, the other axes free: the slide guides them); PhysX breaks it when
    its constraint force exceeds the hidden break-away force."""
    stage = H["stage"]; c = spec["cabinet"]; cx, cy = c["center_xy"]; yaw = c["yaw_deg"]
    ox, oy = _rot(yaw, -CAB[0] / 2, 0.0)
    k = UsdPhysics.Joint.Define(stage, STICK_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["drawer"])])
    kp = k.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(kp, "transX"); la.CreateLowAttr(0.0); la.CreateHighAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(cx + ox), float(cy + oy), float(BT + FRONT_Z0))); k.CreateLocalRot0Attr(_q(yaw))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(spec["drawer"]["break_away_N"])); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateExcludeFromArticulationAttr(True); k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"drawer_slide": SLIDE_J, "drawer_stick": STICK_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("Ceiling", (0.2, 0.0, 2.6), (1.2, 1.2), 1300., 4300.),
                                 ("WindowFill", (0.4, 1.9, 1.6), (1.0, 0.8), 600., 6200.),
                                 ("KeyFront", (1.2, -1.3, 1.9), (1.0, 0.8), 500., 5200.),
                                 ("DeskLamp", (0.45, 0.10, BT + 0.60), (0.30, 0.30), 240., 5000.)],
                             (0.4, 0.0, 0.8), dome=(HDRI, 320., 100.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Cabinet" in p: return "cabinet"
    if "/Desk/" in p: return "desk"
    return None


def _ux(spec):
    a = math.radians(spec["cabinet"]["yaw_deg"])
    return np.array([math.cos(a), math.sin(a), 0.0])


def open_mm(spec, pos):
    """How far the drawer is out of the cabinet (mm), from its frame's place (the front's bottom middle)."""
    c = spec["cabinet"]; ox, oy = _rot(c["yaw_deg"], -CAB[0] / 2, 0.0)
    p0 = np.array([c["center_xy"][0] + ox, c["center_xy"][1] + oy, BT + FRONT_Z0])
    return 1000.0 * float((p0 - np.asarray(pos, float)) @ _ux(spec))


def extra_state(env):
    """30 Hz: how far the drawer is out (drawer_open_mm); the first time it is out 1 mm, the declared sticking has let
    go (event drawer_freed)."""
    st = getattr(env, "_dw", None)
    if st is None:
        st = env._dw = {"freed": False}
    o = open_mm(env.spec, env.part_state("drawer")["pos"])
    if not st["freed"] and o > 1.0:
        st["freed"] = True
        env.event("drawer_freed", open_mm=round(o, 2), label="declared: the drawer stopped sticking")
    return {"drawer_open_mm": round(o, 2), "drawer_freed": bool(st["freed"])}


def hud(env):
    try:
        return f"Measured: drawer {open_mm(env.spec, env.part_state('drawer')['pos']):.0f} mm out (180 mm at most)"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; c = sp["cabinet"]; g = sp["groove"]
    s = env.part_state("drawer"); o = open_mm(sp, s["pos"]) / 1000.0
    ux = _ux(sp); gxy = np.array(g["center_xy"]) - ux[:2] * o
    objs = {"drawer": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "open_m": round(o, 5),
                       "front_size_m": [FRONT_T, 2 * (CAB[1] / 2 - PANEL - 0.002), FRONT_H], "travel_m": TRAVEL,
                       "note": "pos = the middle of the drawer front's bottom edge; it slides out along minus the cabinet's x; "
                               "how hard it sticks is not reported"}}
    fx = {"cabinet": {"center_xy": c["center_xy"], "yaw_deg": c["yaw_deg"], "size_m": list(CAB), "top_z": c["top_z"],
                      "front_xy": c["front_xy"], "note": "static; its front faces minus its local x; the top panel starts 20 mm "
                                                          "behind the front face, leaving the top drawer's top edge open from above"},
          "groove": {"center_xy": np.round(gxy, 5).tolist(), "top_z": g["top_z"], "width_m": GROOVE_W, "depth_m": GROOVE_D,
                     "length_m": GROOVE_L, "note": "the J-pull: a slot along the top of the drawer front, 6 mm behind its face, "
                                                   "along the cabinet's y; it moves with the drawer"},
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
    """The room's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "cabinet_top": ((0.30, 0.02, BT + 0.55), (0.42, 0.02, BT + 0.22), 26.0),   # from above the desk onto the drawer's top edge
        "cabinet_side": ((0.40, -0.60, BT + 0.25), (0.46, 0.02, BT + 0.16), 30.0), # from the side: the drawer sliding out
    }
