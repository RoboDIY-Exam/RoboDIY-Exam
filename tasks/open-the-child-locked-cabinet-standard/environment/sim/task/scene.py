"""Scene module of the RoboDIY Exam task open-the-child-locked-cabinet.

Open the cabinet door past its child-safety latch, at least 60 degrees.

A home office. On the robot's wooden desk stands a white cabinet (300 mm deep, 340 mm wide, 300 mm tall), its front
toward the robot. Its door (336 x 296 x 18 mm, a mushroom knob near its free edge) is hinged on the robot's left (+y)
and stands open a crack: someone pulled it and it stopped at the child-safety latch, 7.5 mm open at its free edge. The
latch's release tab sits on the door's inside, 22 mm from its free edge, 26 mm below the cabinet's top: it can only be
reached from above, through the crack between the door and the front edge of the cabinet's top panel (about 7 mm wide
there). The tab must be pressed down a hidden depth (3 to 6 mm of its 8 mm travel, against a spring) and held there
while the door is moved on past the latch's hook; let go before that, the hook catches again.

Coordinates: metres, Z up; desk top z = 0.78, robot base on a riser plate at z = 0.788. Everything a part can touch is a
real PhysX collider (desk top; cabinet: its panels; door: its panel and knob; the tab); the room around is visual
only. The cabinet is static.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the hinge: a revolute joint world -> door (/World/Cell/Mech/Hinge) about the vertical axis at the door's inner
    hinge-side edge, 0 .. 100 deg open, with a friction drive (0.15 N m); the door's collisions with the cabinet are
    filtered (the hinge guides it);
  * the latch tab: a prismatic joint door -> tab (/World/Cell/Mech/TabSlide), 0 .. 8 mm down, with a spring drive
    (preload 2 N, stiffness hidden: 1.0-1.5 N/mm); its collisions with the cabinet are filtered;
  * the latch's hook: a D6 joint world -> door (/World/Cell/Mech/LatchCatch) that limits the door's opening to 1.2 deg
    (the crack) while it is enabled. The runtime hook switches it off when the tab is pressed the hidden release depth,
    and on again if the tab comes back up while the door is still within 0.3 deg of the catch (the hook's barb back at
    the strike). Once the door is 1 deg past the catch, the hook is clear of the strike.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "open-the-child-locked-cabinet"
TITLE = "Open the child-locked cabinet"
GOAL = "Open the cabinet door past its child-safety latch, at least 60 degrees."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 45000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · door = declared hinge; child-safety latch = declared spring tab + catch (release depth hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how far the latch tab must be pressed."
BT = 0.78                                     # desk top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.14, -1.12, 1.56), (0.58, 0.02, 0.94), 24.0)
PIP_OFF = (-0.14, -0.20, 0.16)
PIP_FOCAL = 34.0
PARTS = {"door": ROOT + "/Door", "tab": ROOT + "/LatchTab"}
SEALABLE = {"door": False, "tab": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HINGE_J = ROOT + "/Mech/Hinge"
TAB_J = ROOT + "/Mech/TabSlide"
CATCH_J = ROOT + "/Mech/LatchCatch"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

DESK_X0, DESK_X1 = -0.40, 1.00               # desk top: x and y
DESK_Y0, DESK_Y1 = -0.45, 0.75
DESK_T = 0.030
CAB = (0.300, 0.340, 0.300)                  # cabinet: depth (x), width (y), height (z); its front faces -x
PANEL = 0.016                                # carcass panel thickness
DOOR = (0.018, 0.336, 0.296)                 # door: thickness, width, height
DOOR_GAP = 0.0005                            # between the door's inner face and the carcass's front edges (closed)
DOOR_Z0 = 0.002                              # the door's bottom above the desk
DOOR_MASS, HINGE_FRICTION, OPEN_MAX = 1.5, 0.15, 100.0
CATCH_DEG, PASS_DEG = 1.2, 1.0               # the crack the latch allows; how far past it the hook clears the strike
REHOOK_DEG = 0.3                             # released, the hook catches again only this close to the catch (its barb)
KNOB = (0.040, 0.006, 0.036, 0.015, 0.012)   # from the free edge, stem radius and length, head radius and length
KNOB_DOWN = 0.070                            # the knob's axis below the door's top
TAB = (0.008, 0.020, 0.006)                  # tab: into the cabinet (x), along the door (y), tall (z)
TAB_IN, TAB_DOWN = 0.022, 0.026              # the tab's near side from the free edge; its top below the cabinet's top
TAB_TRAVEL, TAB_PRE, TAB_MASS = 0.008, 2.0, 0.05


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def hinge_local():
    """The hinge axis in the cabinet's frame (x, y): at the door's inner face, its hinge-side (+y) edge."""
    return -CAB[0] / 2 - DOOR_GAP, DOOR[1] / 2


def door_point(spec, dx, dy, dz, open_deg):
    """A point given in the door's frame (origin on the hinge axis at the door's bottom; x out of the cabinet's front is
    minus, y along the door toward its free edge is minus, z up) in the world, the door open_deg open."""
    c = spec["cabinet"]; hx, hy = hinge_local()
    a = math.radians(-open_deg)
    lx, ly = hx + dx * math.cos(a) - dy * math.sin(a), hy + dx * math.sin(a) + dy * math.cos(a)
    wx, wy = _rot(c["yaw_deg"], lx, ly)
    return np.array([c["center_xy"][0] + wx, c["center_xy"][1] + wy, BT + DOOR_Z0 + dz])


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    cx, cy, yaw = 0.78 + j(0.015), 0.00 + j(0.030), j(6.0)
    release = float(rng.uniform(0.003, 0.006))    # hidden
    k = float(rng.uniform(1000.0, 1500.0))        # hidden (N/m)
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": BT + CAB[2] + 0.06,
        "desk": {"top_z": BT, "x": [DESK_X0, DESK_X1], "y": [DESK_Y0, DESK_Y1], "thickness": DESK_T},
        "cabinet": {"center_xy": r5([cx, cy]), "yaw_deg": round(yaw, 3), "size": list(CAB), "top_z": round(BT + CAB[2], 5)},
        "door": {"size": list(DOOR), "mass": DOOR_MASS, "start_open_deg": CATCH_DEG, "catch_deg": CATCH_DEG},
        "tab": {"size": list(TAB), "travel": TAB_TRAVEL, "preload_N": TAB_PRE, "release_m": round(release, 6),
                "stiffness_N_per_m": round(k, 3)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["tab.release_m (how far the latch tab must be pressed)", "tab.stiffness_N_per_m (its spring)"],
    }
    spec["hinge_xy"] = r5(door_point(spec, 0.0, 0.0, 0.0, 0.0)[:2])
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


# --------------------------------------------------------------------------------------------------- the task parts
def _door_frame(spec, open_deg):
    """The door body's pose (world): origin on the hinge axis at the door's bottom, turned with the cabinet and opened."""
    p = door_point(spec, 0.0, 0.0, 0.0, 0.0)
    return p, spec["cabinet"]["yaw_deg"] - open_deg


def _tab_rest(spec, open_deg):
    """The tab body's rest pose (world): the middle of its top face."""
    y = -DOOR[1] + TAB_IN + TAB[1] / 2
    return door_point(spec, TAB[0] / 2, y, CAB[2] - DOOR_Z0 - TAB_DOWN, open_deg)


def add_task(A, spec):
    c = spec["cabinet"]; cx, cy = c["center_xy"]; yaw = c["yaw_deg"]
    D, W, H = CAB; P_ = PANEL
    white = A.mat("CabinetWhite", (.93, .93, .91), .35, .05)
    inside = A.mat("CabinetInside", (.86, .84, .80), .55)
    shade = A.mat("CabinetShade", (.12, .12, .12), .8)
    pm_cab = A.pmat("cabinet_mdf", .45, .4)
    PC = ROOT + "/Cabinet"
    A.xform(PC, (cx, cy, BT), yaw)
    yin = W / 2 - P_
    carcass = [("SideL", (0, W / 2 - P_ / 2, H / 2), (D, P_, H)), ("SideR", (0, -W / 2 + P_ / 2, H / 2), (D, P_, H)),
               ("Bottom", (0, 0, P_ / 2), (D, 2 * yin, P_)), ("Back", (D / 2 - P_ / 2, 0, H / 2), (P_, 2 * yin, H)),
               ("Top", (0, 0, H - P_ / 2), (D, W, P_)), ("Shelf", (0.010, 0, H * 0.45), (D - 0.040, 2 * yin, 0.012))]
    cols = []
    for nm_, cc, sz in carcass:
        A.box(PC + "/" + nm_, cc, sz, white if nm_ in ("SideL", "SideR", "Top") else inside, .002)
        A.collider_box(PC + "/" + nm_ + "Col", cc, sz, pm_cab, .0003); cols.append(PC + "/" + nm_ + "Col")
    # the latch's strike under the top panel's front edge, and things on the shelves (visual)
    A.box(PC + "/Strike", (-D / 2 + 0.012, DOOR[1] / 2 - (DOOR[1] - TAB_IN - TAB[1] / 2), H - P_ - 0.003), (0.010, 0.022, 0.006),
          A.mat("LatchWhite", (.96, .96, .95), .4), .001)
    for k, (bx_, by_, r_, h_, col) in enumerate([(0.02, -0.08, 0.030, 0.10, (.15, .45, .75)), (0.03, 0.02, 0.025, 0.12, (.90, .40, .10)),
                                                  (0.06, 0.09, 0.028, 0.08, (.20, .60, .30))]):
        A.prism(PC + f"/Bottle{k}", (bx_, by_, P_ + h_ / 2), r_, h_, A.mat(f"Bottle{k}", col, .35), 20)
    A.box(PC + "/Box0", (0.03, -0.02, H * 0.45 + 0.006 + 0.03), (0.12, 0.14, 0.06), A.mat("BoxCard", (.75, .62, .45), .7), .002)
    for s in (-1, 1):                                                   # plinth feet (visual)
        for t in (-1, 1):
            A.box(PC + f"/Foot{s + 1}{t + 1}", (s * (D / 2 - 0.03), t * (W / 2 - 0.03), -0.0005), (0.03, 0.03, 0.001), shade, .002)
    # ---- the door: a free rigid body on the declared hinge (post_build), standing open at the catch
    PD = PARTS["door"]; dp, dyaw = _door_frame(spec, CATCH_DEG)
    prim = S._rigid(A, PD, (float(dp[0]), float(dp[1]), float(dp[2])), dyaw, DOOR_MASS)
    T_, Wd, Hd = DOOR
    A.box(PD + "/Panel", (-T_ / 2, -Wd / 2, Hd / 2), DOOR, white, .002)
    A.collider_box(PD + "/PanelCol", (-T_ / 2, -Wd / 2, Hd / 2), DOOR, A.pmat("door_lacquer", .35, .3), .0003)
    A.box(PD + "/Inset", (-T_ - 0.0005, -Wd / 2, Hd / 2), (0.001, Wd - 0.060, Hd - 0.060), A.mat("DoorInset", (.88, .88, .86), .45), .0005)
    ke, sr, sl, hr, hl = KNOB; ky, kz = -Wd + ke, Hd - KNOB_DOWN
    brass = A.mat("KnobBrass", (.72, .56, .30), .3, .9); pm_k = A.pmat("knob_brass", .5, .45)
    A.prism(PD + "/KnobStem", (-T_ - sl / 2, ky, kz), sr, sl, brass, 20, axis="X")
    A.prism(PD + "/KnobHead", (-T_ - sl - hl / 2, ky, kz), hr, hl, brass, 32, axis="X")
    _prism_x(A, PD + "/KnobStemCol", -T_ - sl, -T_, ky, kz, sr, pm_k)
    _prism_x(A, PD + "/KnobHeadCol", -T_ - sl - hl, -T_ - sl, ky, kz, hr, pm_k)
    for k, z_ in enumerate((0.040, Hd - 0.040)):                         # hinge barrels and the latch arm (visual)
        A.prism(PD + f"/Barrel{k}", (-0.004, 0.0, z_), 0.005, 0.030, A.mat("HingeSteel", (.6, .6, .62), .3, .9), 16)
    A.box(PD + "/LatchArm", (0.003, -Wd + TAB_IN + TAB[1] / 2, Hd - 0.090), (0.006, 0.014, 0.110), A.mat("LatchWhite", (.96, .96, .95), .4), .001)
    UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().SetTargets([Sdf.Path(p) for p in cols])
    # ---- the latch tab: a free rigid body on the declared slide on the door (post_build)
    PT = PARTS["tab"]; tp = _tab_rest(spec, CATCH_DEG)
    tprim = S._rigid(A, PT, (float(tp[0]), float(tp[1]), float(tp[2])), dyaw, TAB_MASS)
    UsdPhysics.MassAPI(tprim).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-6, 2e-6, 2e-6))
    A.box(PT + "/Body", (0, 0, -TAB[2] / 2), TAB, A.mat("TabOrange", (.95, .45, .10), .45), .001)
    A.collider_box(PT + "/Col", (0, 0, -TAB[2] / 2), TAB, A.pmat("tab_pom", .15, .12), .0002)
    UsdPhysics.FilteredPairsAPI.Apply(tprim).CreateFilteredPairsRel().SetTargets([Sdf.Path(p) for p in cols] + [Sdf.Path(PD)])
    return {"cabinet": PC, "door": PD, "tab": PT}


def _prism_x(A, path, x0, x1, y, z, r, pm, n=20):
    """A convex n-gon prism along x (a collider, invisible)."""
    pts = [[x, y + r * math.cos(2 * math.pi * k / n), z + r * math.sin(2 * math.pi * k / n)] for k in range(n) for x in (x0, x1)]
    h = A.hull(path, pts, None); A.make_collider(h, pm, .0003); UsdGeom.Imageable(h).MakeInvisible()


def post_build(H, spec):
    """Declared mechanisms: the hinge (revolute world -> door, 0 .. 100 deg open, friction drive), the tab's slide
    (prismatic door -> tab, 0 .. 8 mm down, spring drive with a 2 N preload) and the latch's catch (D6 world -> door that
    limits the opening to 1.2 deg, enabled at the start; switched by the runtime hook)."""
    stage = H["stage"]; c = spec["cabinet"]; yaw = c["yaw_deg"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    hp = door_point(spec, 0.0, 0.0, 0.0, 0.0)
    pos0 = Gf.Vec3f(float(hp[0]), float(hp[1]), float(hp[2]))
    # the hinge: frame 0 = the closed door's frame in the world, frame 1 = the door's own; opening = minus about z
    hj = UsdPhysics.RevoluteJoint.Define(stage, HINGE_J)
    hj.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["door"])])
    hj.CreateAxisAttr("Z"); hj.CreateCollisionEnabledAttr(False)
    hj.CreateLocalPos0Attr().Set(pos0); hj.CreateLocalRot0Attr().Set(_q(yaw))
    hj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); hj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    hj.CreateLowerLimitAttr(-OPEN_MAX); hj.CreateUpperLimitAttr(0.0)
    dr = UsdPhysics.DriveAPI.Apply(hj.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(0.02); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(HINGE_FRICTION)
    PhysxSchema.PhysxJointAPI.Apply(hj.GetPrim())
    # the tab's slide: frame 0 = the tab's rest in the door's frame, frame 1 = the tab's own; down = minus along z
    ty = -DOOR[1] + TAB_IN + TAB[1] / 2; tz = CAB[2] - DOOR_Z0 - TAB_DOWN
    tj = UsdPhysics.PrismaticJoint.Define(stage, TAB_J)
    tj.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["door"])]); tj.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["tab"])])
    tj.CreateAxisAttr("Z"); tj.CreateCollisionEnabledAttr(False)
    tj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(TAB[0] / 2), float(ty), float(tz))); tj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    tj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); tj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    tj.CreateLowerLimitAttr(-TAB_TRAVEL); tj.CreateUpperLimitAttr(0.0)
    k = float(spec["tab"]["stiffness_N_per_m"])
    dt = UsdPhysics.DriveAPI.Apply(tj.GetPrim(), "linear")
    dt.CreateTypeAttr("force"); dt.CreateStiffnessAttr(k); dt.CreateDampingAttr(30.0)
    dt.CreateTargetPositionAttr(float(TAB_PRE / k))                  # up against the top stop with the preload
    PhysxSchema.PhysxJointAPI.Apply(tj.GetPrim())
    # the latch's catch: D6 world -> door whose x axis is the hinge's (vertical) axis, its twist (rotX) limited to
    # [-1.2, +1] deg (PhysX takes an asymmetric limit on the twist only; the hinge holds the rest)
    kc = UsdPhysics.Joint.Define(stage, CATCH_J)
    kc.GetBody1Rel().SetTargets([Sdf.Path(PARTS["door"])])
    kp = kc.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(kp, "rotX"); la.CreateLowAttr(-CATCH_DEG); la.CreateHighAttr(1.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    xz = Gf.Quatf(float(math.sqrt(0.5)), 0.0, float(-math.sqrt(0.5)), 0.0)    # turns x onto z
    kc.CreateLocalPos0Attr(pos0); kc.CreateLocalRot0Attr(_q(yaw) * xz)
    kc.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); kc.CreateLocalRot1Attr(xz)
    kc.CreateCollisionEnabledAttr(False); kc.CreateJointEnabledAttr(True)
    return {"hinge": HINGE_J, "tab_slide": TAB_J, "latch_catch": CATCH_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("Ceiling", (0.2, 0.0, 2.6), (1.2, 1.2), 1300., 4300.),
                                 ("WindowFill", (0.4, 1.9, 1.6), (1.0, 0.8), 600., 6200.),
                                 ("KeyFront", (1.0, -1.4, 1.9), (1.0, 0.8), 500., 5200.),
                                 ("DeskLamp", (0.45, 0.10, BT + 0.70), (0.30, 0.30), 240., 5000.)],
                             (0.4, 0.0, 0.8), dome=(HDRI, 320., 100.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Cabinet" in p: return "cabinet"
    if "/Desk/" in p: return "desk"
    return None


def _yaw_of(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def open_deg(spec, door_state):
    """How far the door is open (deg), from its yaw."""
    return (spec["cabinet"]["yaw_deg"] - _yaw_of(door_state["quat_wxyz"]) + 180.0) % 360.0 - 180.0


def tab_down_mm(spec, door_state, tab_state):
    """How far the tab is pressed down from its rest on the door (mm)."""
    p = np.asarray(door_state["pos"], float)
    rest_z = p[2] + CAB[2] - DOOR_Z0 - TAB_DOWN
    return 1000.0 * (rest_z - float(tab_state["pos"][2]))


def _set(env, path, on):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on))


def extra_state(env):
    """30 Hz: door_open_deg, tab_down_mm, latch_caught (the catch enabled), latch_released (latched: it has been released
    once), latch_passed (latched: the door has been 1 deg past the catch while released). The runtime hook switches the
    catch off once the tab is down the hidden release depth, and on again if the tab comes back up (1 mm above that
    depth for 0.2 s) while the door is within 0.3 deg of the catch (the hook's barb back at the strike)."""
    st = getattr(env, "_lk", None)
    if st is None:
        st = env._lk = {"caught": True, "released": False, "passed": False, "changes": [], "recent": []}
    sp = env.spec; ds = env.part_state("door")
    a = open_deg(sp, ds); d = tab_down_mm(sp, ds, env.part_state("tab"))
    rel = 1000.0 * sp["tab"]["release_m"]; tnow = round(float(env.world.current_time), 4)
    st["recent"] = (st["recent"] + [d])[-6:]                     # the tab's depth over the last 0.2 s
    if st["caught"] and d >= rel:
        _set(env, CATCH_J, False); st["caught"] = False
        st["changes"].append({"joint": CATCH_J, "change": "jointEnabled -> False (the tab pressed to the release depth)", "t": tnow})
        if not st["released"]:
            st["released"] = True
            env.event("latch_released", tab_down_mm=round(d, 2), label="the latch let go: the tab is pressed far enough")
    elif not st["caught"] and a <= CATCH_DEG + REHOOK_DEG and max(st["recent"]) < rel - 1.0:
        _set(env, CATCH_J, True); st["caught"] = True
        st["changes"].append({"joint": CATCH_J, "change": "jointEnabled -> True (the tab came back up before the hook passed)", "t": tnow})
        env.event("latch_caught", open_deg=round(a, 2), label="the tab came back up: the hook caught again")
    if not st["caught"] and not st["passed"] and a >= CATCH_DEG + PASS_DEG:
        st["passed"] = True
        env.event("latch_passed", open_deg=round(a, 2), label="the door is past the latch")
    return {"door_open_deg": round(a, 3), "tab_down_mm": round(d, 3), "latch_caught": bool(st["caught"]),
            "latch_released": bool(st["released"]), "latch_passed": bool(st["passed"])}


def audit_extra(env):
    st = getattr(env, "_lk", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the hinge and the tab's spring slide are joints on free bodies; the latch's catch is a D6 joint world -> "
                    "door that limits the opening, switched by the runtime hook from the tab's measured depth. No pose writes "
                    "to parts."}


def hud(env):
    try:
        sp = env.spec; ds = env.part_state("door"); st = getattr(env, "_lk", None) or {}
        return (f"Measured: door {open_deg(sp, ds):.1f} deg open · latch tab {tab_down_mm(sp, ds, env.part_state('tab')):.1f} mm down · "
                f"{'caught' if st.get('caught', True) else 'released'}")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; c = sp["cabinet"]; ds = env.part_state("door"); ts = env.part_state("tab")
    a = open_deg(sp, ds); d = tab_down_mm(sp, ds, ts); st = getattr(env, "_lk", None) or {}
    ke, sr, sl, hr, hl = KNOB
    knob = door_point(sp, -DOOR[0] - sl - hl / 2, -DOOR[1] + ke, DOOR[2] - KNOB_DOWN, a)
    objs = {"door": {"pos": np.round(ds["pos"], 5).tolist(), "quat_wxyz": np.round(ds["quat_wxyz"], 5).tolist(), "open_deg": round(a, 3),
                     "size_m": list(DOOR), "mass_kg": DOOR_MASS, "knob_head_center_xyz": np.round(knob, 5).tolist(),
                     "knob_m": {"from_free_edge": ke, "stem_r": sr, "stem_len": sl, "head_r": hr, "head_len": hl},
                     "note": "pos = the hinge axis at the door's bottom; the door's frame: its y runs from the hinge (0) to the "
                             "free edge (-0.336), its x out of the cabinet is minus (inner face at 0, outer at -0.018); "
                             "open_deg = how far it is open (it turns the free edge toward minus the cabinet's x)"},
            "tab": {"pos": np.round(ts["pos"], 5).tolist(), "down_m": round(d / 1000.0, 5), "size_m": list(TAB), "travel_m": TAB_TRAVEL,
                    "note": "pos = the middle of the tab's top face; on the door's inner face (its x from 0 to +0.008 in the "
                            "door's frame), 22 to 42 mm from the free edge; pressed down against a spring; how far it must "
                            "go down to release the latch is not reported"}}
    fx = {"cabinet": {"center_xy": c["center_xy"], "yaw_deg": c["yaw_deg"], "size_m": list(CAB), "top_z": c["top_z"],
                      "panel_m": PANEL, "hinge_xy": sp["hinge_xy"],
                      "note": "static; its front faces minus its local x; the top panel's front edge is flush with the front"},
          "latch": {"caught": bool(st.get("caught", True)), "catch_deg": CATCH_DEG, "pass_deg": CATCH_DEG + PASS_DEG,
                    "note": "caught: the door stops at catch_deg open; released while the tab is pressed far enough, and "
                            "for good once the door is pass_deg open"},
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
        "cabinet_top": ((0.48, -0.30, BT + 0.62), (0.62, -0.10, BT + 0.28), 26.0),   # from above onto the crack at the free edge
        "cabinet_side": ((0.36, -0.66, BT + 0.30), (0.60, -0.02, BT + 0.18), 28.0),  # from the side: the door swinging
    }
