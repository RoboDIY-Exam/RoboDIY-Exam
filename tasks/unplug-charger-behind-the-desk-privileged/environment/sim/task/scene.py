"""Scene module of the RoboDIY Exam task unplug-charger-behind-the-desk.

Unplug the phone charger from the wall socket behind the desk and set it down on the cork mat on the desk.

A home office. The robot stands on a riser plate on a wooden desk whose back edge stands 60 mm from the wall. Behind
the desk, 150 mm below the desk top, a double wall socket sits on the wall: in one outlet a phone charger (a plug-in
power supply, 26 x 44 x 56 mm), in the other the plug of the desk lamp. The gap between the desk and the wall is too
narrow for the hand (63 mm wide), and the stock fingers reach 47 mm below the hand: the charger is out of their reach.
A cork mat lies on the desk; a monitor, a keyboard and a lamp stand on it (visual).

Coordinates: metres, Z up; desk top z = 0.78, robot base on a riser plate at z = 0.788; the wall's face is the plane
x = 0.68, the desk's back edge x = 0.62. Everything a workpiece can touch is a real PhysX collider (desk top, its back
panel, the wall, the socket plate, the lamp's plug, the mat, the floor); the room around is visual only. The charger is
a free rigid body; its two pins are visual (they sit in the socket).

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Retention/), both between the world (the wall is static) and the
charger, in a frame whose x axis is the wall's normal (+x into the wall):
  * plug_grip: a breakable D6 joint that locks only the charger's motion along the wall's normal (transX 0..0); PhysX
    breaks it when that constraint force exceeds the hidden pull-out force (20-30 N): the socket's contacts let go.
  * plug_pins: the pins in the outlet: a D6 joint that locks the charger's sideways and vertical motion and its
    rotations and lets it slide out along the normal over the pins' length (transX -0.016..0). When the charger has come
    16 mm out, the pins leave the outlet: the joint is switched off (one declared joint state change, listed in
    audit.json) and the charger is free.
The charger's mass (90 g) and inertia (4e-5 kg m2) are a light plug-in power supply's, raised a little for stability;
its soft-touch plastic has mu 0.9 with friction combine mode min (a pad's grip is the lower of the two materials'
frictions).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "unplug-charger-behind-the-desk"
TITLE = "Unplug the charger behind the desk"
GOAL = "Unplug the phone charger from the wall socket behind the desk and set it down on the cork mat on the desk."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 24000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · plug = declared breakable grip (pull-out force hidden) + pins joint"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: the force it takes to pull the charger out of the socket."
BT = 0.78                                     # desk top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.42, -1.25, 1.75), (0.50, 0.05, 0.80), 22.0)
PIP_OFF = (-0.10, -0.30, 0.06)
PIP_FOCAL = 30.0
PARTS = {"charger": ROOT + "/Charger"}
SEALABLE = {"charger": True}
DECLARED_JOINTS = [ROOT + "/Retention/"]
GRIP_J = ROOT + "/Retention/plug_grip"
PINS_J = ROOT + "/Retention/plug_pins"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

DESK_X0, DESK_X1 = -0.40, 0.62               # desk top: x from DESK_X0 to its back edge DESK_X1
DESK_Y0, DESK_Y1 = -0.45, 0.75               # and y (the tool station stands beyond -y)
DESK_T = 0.030                                # desk top thickness
WALL_X = 0.68                                 # the wall's face
PLATE = (0.010, 0.152, 0.086)                 # double socket plate: depth (x), width (y), height (z)
OUTLET_DY = 0.038                             # the two outlets at the plate's centre +- 38 mm
CHG = (0.026, 0.044, 0.056)                   # charger body: depth (x), width (y), height (z)
CHG_MASS, CHG_I = 0.090, 4e-5
PIN_L = 0.016                                 # the pins' length: the charger slides out this far before it is free
LAMP_PLUG = (0.034, 0.036, 0.040)             # the lamp's plug body (static)
MAT = (0.150, 0.150, 0.004)                   # cork mat


def _plate_face_x():
    return WALL_X - PLATE[0]


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    plate_y = 0.06 + j(0.08)
    plate_z = BT - 0.150 + j(0.010)
    side = int(rng.integers(0, 2))            # 0: the charger in the outlet at -y, 1: at +y (the lamp's plug in the other)
    mat_xy = [0.40 + j(0.020), -0.24 + j(0.030)]
    pull_N = float(rng.uniform(20.0, 30.0))                                               # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    fx = _plate_face_x()
    oy = [plate_y - OUTLET_DY, plate_y + OUTLET_DY]
    cy, ly = oy[side], oy[1 - side]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": BT + 0.06,
        "desk": {"top_z": BT, "x": [DESK_X0, DESK_X1], "y": [DESK_Y0, DESK_Y1], "thickness": DESK_T,
                 "back_panel": {"x": [DESK_X1 - 0.018, DESK_X1], "z": [0.30, BT - DESK_T]}},
        "wall": {"face_x": WALL_X},
        "socket_plate": {"center": r5([WALL_X - PLATE[0] / 2, plate_y, plate_z]), "size": list(PLATE), "face_x": round(fx, 5),
                         "outlets_y": r5(oy), "charger_outlet": side},
        "charger": {"size": list(CHG), "mass": CHG_MASS, "mu": 0.9, "friction_combine": "min", "pins_length": PIN_L,
                    "plugged_center": r5([fx - CHG[0] / 2, cy, plate_z]), "pull_out_force_N": round(pull_N, 3)},
        "lamp_plug": {"size": list(LAMP_PLUG), "center": r5([fx - LAMP_PLUG[0] / 2, ly, plate_z + 0.002])},
        "mat": {"center_xy": r5(mat_xy), "size": list(MAT), "top_z": round(BT + MAT[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["charger.pull_out_force_N (the force that pulls the charger out of the socket)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.30, BT + 0.75]}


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
    """A wooden desk (top 30 mm thick, a back panel under its back edge, four legs), the robot's riser plate, the wall
    behind it with a skirting board, and the desk's things: a monitor, a keyboard, a mug (visual) and the cork mat."""
    P = ROOT + "/Desk"
    oak = A.mat("DeskOak", (.62, .45, .28), .45)
    edge = A.mat("DeskEdge", (.50, .35, .21), .5)
    leg = A.mat("DeskLeg", (.16, .16, .17), .4, .6)
    pm = A.pmat("desk_wood", .5, .45)
    x0, x1, y0, y1 = DESK_X0, DESK_X1, DESK_Y0, DESK_Y1
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    A.box(P + "/Top", (cx, cy, BT - DESK_T / 2), (x1 - x0, y1 - y0, DESK_T), oak, .002, .6)
    A.collider_box(P + "/TopCol", (cx, cy, BT - DESK_T / 2), (x1 - x0, y1 - y0, DESK_T), pm)
    A.box(P + "/EdgeBack", (x1 - 0.001, cy, BT - DESK_T / 2), (0.002, y1 - y0, DESK_T), edge, .0005)
    bp = spec["desk"]["back_panel"]
    c = ((bp["x"][0] + bp["x"][1]) / 2, cy, (bp["z"][0] + bp["z"][1]) / 2); sz = (bp["x"][1] - bp["x"][0], y1 - y0 - 0.08, bp["z"][1] - bp["z"][0])
    A.box(P + "/BackPanel", c, sz, oak, .002)
    A.collider_box(P + "/BackPanelCol", c, sz, pm)
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            nm = f"/Leg{'B' if x > 0 else 'F'}{'L' if y > 0 else 'R'}"
            A.box(P + nm, (x, y, (BT - DESK_T) / 2), (0.05, 0.05, BT - DESK_T), leg, .004)
    A.box(P + "/RobotPlate", (0, 0, BT + 0.004), (0.26, 0.26, 0.008), A.mat("RiserSteel", (.10, .11, .12), .4, .6), .002)
    # the wall behind the desk (collider: the charger and the tools can touch it) with a skirting board
    W = ROOT + "/Wall"
    A.box(W + "/Face", (WALL_X + 0.06, 0.0, 1.4), (0.12, 4.8, 2.8), A.mat("WallPaint", (.88, .87, .82), .85), .002, 3.0)
    A.collider_box(W + "/FaceCol", (WALL_X + 0.06, 0.0, 1.4), (0.12, 4.8, 2.8), A.pmat("wall_paint", .5, .45))
    A.box(W + "/Skirting", (WALL_X - 0.006, 0.0, 0.05), (0.012, 4.8, 0.10), A.mat("Skirting", (.95, .95, .93), .5), .001)
    A.collider_box(W + "/SkirtingCol", (WALL_X - 0.006, 0.0, 0.05), (0.012, 4.8, 0.10), A.pmat("wall_paint", .5, .45))
    # things on the desk (visual): a monitor on a stand, a keyboard, a mug, a desk lamp (its plug is in the socket)
    M = ROOT + "/DeskThings"; blk = A.mat("MonitorBlack", (.03, .03, .035), .45)
    A.box(M + "/MonitorFoot", (0.30, 0.40, BT + 0.006), (0.18, 0.22, 0.012), blk, .004)
    A.box(M + "/MonitorNeck", (0.32, 0.40, BT + 0.14), (0.03, 0.05, 0.26), blk, .004)
    A.box(M + "/Monitor", (0.30, 0.40, BT + 0.33), (0.03, 0.56, 0.34), blk, .006)
    A.box(M + "/Screen", (0.284, 0.40, BT + 0.33), (0.001, 0.53, 0.31), A.mat("ScreenBlue", (.05, .08, .14), .3, 0, emissive=(.10, .18, .35)), .0005)
    A.box(M + "/Keyboard", (0.08, 0.38, BT + 0.011), (0.14, 0.40, 0.022), A.mat("KeyboardGrey", (.20, .21, .23), .6), .004)
    A.prism(M + "/Mug", (0.22, 0.12, BT + 0.05), 0.04, 0.10, A.mat("MugTeal", (.10, .45, .50), .35), 24)
    A.prism(M + "/LampBase", (0.48, 0.62, BT + 0.012), 0.07, 0.024, blk, 24)
    A.box(M + "/LampArm", (0.48, 0.62, BT + 0.22), (0.016, 0.016, 0.40), A.mat("LampArm", (.70, .72, .74), .3, .9), .004)
    A.box(M + "/LampHead", (0.40, 0.62, BT + 0.42), (0.18, 0.08, 0.05), blk, .01)
    # the cork mat (collider: the charger is set down on it)
    m = spec["mat"]; mx, my = m["center_xy"]
    A.box(ROOT + "/Mat", (mx, my, BT + MAT[2] / 2), MAT, A.mat("Cork", (.70, .52, .32), .85), .002)
    A.collider_box(ROOT + "/MatCol", (mx, my, BT + MAT[2] / 2), MAT, A.pmat("cork", .7, .6))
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
def add_task(A, spec):
    out = {}
    white = A.mat("SocketWhite", (.93, .93, .91), .45)
    shade = A.mat("OutletShade", (.80, .80, .78), .5)
    hole = A.mat("OutletHole", (.05, .05, .05), .7)
    pm_plate = A.pmat("socket_pc", .5, .45)
    sp = spec["socket_plate"]; px, py, pz = sp["center"]; fx = sp["face_x"]
    PS = ROOT + "/Socket"
    A.box(PS + "/Plate", (px, py, pz), PLATE, white, .004)
    A.collider_box(PS + "/PlateCol", (px, py, pz), PLATE, pm_plate)
    for k, oy in enumerate(sp["outlets_y"]):                        # two round outlet recesses with their pin holes (visual)
        A.prism(PS + f"/Outlet{k}", (fx - 0.0002, oy, pz), 0.019, 0.0004, shade, 32, axis="X")
        for s in (-1, 1):
            A.prism(PS + f"/Outlet{k}/Hole{'N' if s < 0 else 'P'}", (fx - 0.0004, oy + s * 0.0095, pz), 0.0026, 0.0004, hole, 12, axis="X")
    # the lamp's plug in the other outlet (static) and its cable down the wall (visual)
    lp = spec["lamp_plug"]; lx, ly, lz = lp["center"]
    A.box(ROOT + "/LampPlug", (lx, ly, lz), LAMP_PLUG, A.mat("PlugWhite", (.90, .90, .88), .4), .006)
    A.collider_box(ROOT + "/LampPlugCol", (lx, ly, lz), LAMP_PLUG, pm_plate)
    cab = A.mat("CableWhite", (.92, .92, .90), .5)
    A.box(ROOT + "/LampCable", (fx - 0.006, ly, (lz - LAMP_PLUG[2] / 2) / 2 + 0.002), (0.006, 0.006, lz - LAMP_PLUG[2] / 2), cab, .002)
    # the charger: a free rigid body plugged into its outlet (held by the declared joints, post_build)
    c = spec["charger"]; cx, cy, cz = c["plugged_center"]
    prim = S.rigid(A, PARTS["charger"], (cx, cy, cz), 0.0, CHG_MASS)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(CHG_I, CHG_I, CHG_I))
    P = PARTS["charger"]
    body = A.mat("ChargerWhite", (.96, .96, .95), .35); grey = A.mat("ChargerGrey", (.55, .56, .58), .4)
    A.box(P + "/Body", (0, 0, 0), CHG, body, .004)
    A.box(P + "/UsbPort", (-CHG[0] / 2 - 0.0002, 0, -0.010), (0.0006, 0.012, 0.0045), A.mat("UsbBlack", (.03, .03, .03), .6), .0003)
    A.box(P + "/Logo", (-CHG[0] / 2 - 0.0002, 0, 0.012), (0.0004, 0.014, 0.014), grey, .002)
    pin = A.mat("PinNickel", (.75, .75, .72), .25, 1.)
    for s in (-1, 1):                                               # its two pins (visual: they are in the outlet)
        A.prism(P + f"/Pin{'N' if s < 0 else 'P'}", (CHG[0] / 2 + PIN_L / 2, s * 0.0095, 0.0), 0.0024, PIN_L, pin, 12, axis="X")
    A.collider_box(P + "/BodyCol", (0, 0, 0), CHG, A.pmat("charger_softtouch", c["mu"], c["mu"] - .05, combine="min"), .0004)
    out["charger"] = P
    return out


def _d6(stage, path, body_path, pos):
    j = UsdPhysics.Joint.Define(stage, path)
    j.GetBody1Rel().SetTargets([Sdf.Path(body_path)])
    j.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in pos])); j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
    j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
    return j


def post_build(H, spec):
    """Declared mechanisms (both world -> charger, the frame's x axis = the wall's normal, +x into the wall):
    plug_grip = a breakable D6 that resists only the pull-out (transX 0..+0.02: pushing in is left to the plate's contact);
    PhysX breaks it when its constraint force exceeds the hidden pull-out force. plug_pins = the pins in the outlet: transX
    -PIN_L..0, every other axis locked; switched off by the scene (declared) once the charger is PIN_L out."""
    stage = H["stage"]; c = spec["charger"]; pos = c["plugged_center"]
    UsdGeom.Scope.Define(stage, ROOT + "/Retention")
    g = _d6(stage, GRIP_J, PARTS["charger"], pos)
    la = UsdPhysics.LimitAPI.Apply(g.GetPrim(), "transX"); la.CreateLowAttr(0.0); la.CreateHighAttr(0.02)
    g.CreateBreakForceAttr(float(c["pull_out_force_N"])); g.CreateBreakTorqueAttr(1.0e4)
    p = _d6(stage, PINS_J, PARTS["charger"], pos)
    la = UsdPhysics.LimitAPI.Apply(p.GetPrim(), "transX"); la.CreateLowAttr(-PIN_L); la.CreateHighAttr(0.0)
    for ax in ("transY", "transZ", "rotX", "rotY", "rotZ"):
        lk = UsdPhysics.LimitAPI.Apply(p.GetPrim(), ax); lk.CreateLowAttr(1.0); lk.CreateHighAttr(-1.0)   # low > high: locked
    return {"plug_grip": GRIP_J, "plug_pins": PINS_J}
def add_lights(A, spec):
    return S.add_rect_lights(A, [("Ceiling", (0.2, 0.0, 2.6), (1.2, 1.2), 1300., 4300.),
                                 ("WindowFill", (0.4, 1.9, 1.6), (1.0, 0.8), 600., 6200.),
                                 ("KeyFront", (1.2, -1.3, 1.9), (1.0, 0.8), 500., 5200.),
                                 ("GapLight", (0.45, -0.10, BT + 0.55), (0.30, 0.30), 220., 5000.)],
                             (0.4, 0.0, 0.7), dome=(HDRI, 320., 100.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Desk/" in p: return "desk"
    if "/Wall/" in p: return "wall"
    if "/Socket/" in p or "/LampPlug" in p: return "socket"
    if "/MatCol" in p or p.endswith("/Mat"): return "mat"
    return None


def _travel_mm(env):
    """How far the charger has come out of its outlet (mm, along the wall's normal; + = out)."""
    return 1000.0 * (float(env.spec["charger"]["plugged_center"][0]) - float(env.part_state("charger")["pos"][0]))


def _release(env, st, travel):
    """Declared: the pins have left the outlet: the pins joint is switched off (one joint state change)."""
    UsdPhysics.Joint(env.stage.GetPrimAtPath(PINS_J)).GetJointEnabledAttr().Set(False)
    st["free"] = True
    st["release"] = {"t": round(float(env.world.current_time), 4), "travel_mm": round(travel, 3),
                     "charger_pos": np.round(env.part_state("charger")["pos"], 5).tolist()}
    env.event("charger_free", travel_mm=round(travel, 2), label="declared: the pins have left the outlet (the pins joint is switched off)")


def extra_state(env):
    """30 Hz: how far the charger is out of its outlet (charger_out_mm); the first > 0.5 mm means the declared grip let go
    (event charger_pulled); at PIN_L the pins leave the outlet (charger_free)."""
    st = getattr(env, "_plug", None)
    if st is None:
        st = env._plug = {"pulled": False, "free": False, "max_out": 0.0}
    out = _travel_mm(env)
    st["max_out"] = max(st["max_out"], out)
    if not st["pulled"] and out > 0.5:
        st["pulled"] = True
        env.event("charger_pulled", out_mm=round(out, 2), label="declared: the socket's grip on the charger let go")
    if not st["free"] and out >= PIN_L * 1000.0 - 0.3:
        _release(env, st, out)
    return {"charger_out_mm": round(out, 2), "charger_pulled": bool(st["pulled"]), "charger_free": bool(st["free"])}


def audit_extra(env):
    st = getattr(env, "_plug", None) or {}
    return {"declared_joint_changes": [{"joint": PINS_J, "change": "jointEnabled -> False (the pins left the outlet)", **st["release"]}] if st.get("release") else [],
            "note": "the charger is a free rigid body held by two declared joints: plug_grip (breakable, pull-out only; PhysX "
                    "breaks it at the hidden force) and plug_pins (slides out over the pins' length, switched off at its end). "
                    "No pose writes to parts."}


def hud(env):
    try:
        st = getattr(env, "_plug", None) or {}
        s = "free" if st.get("free") else ("pulled" if st.get("pulled") else "plugged in")
        return f"Measured: charger {_travel_mm(env):.1f} mm out of the outlet · {s}"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; c = sp["charger"]; pl = sp["socket_plate"]; m = sp["mat"]; d = sp["desk"]
    stc = env.part_state("charger")
    objs = {"charger": {"pos": np.round(stc["pos"], 5).tolist(), "quat_wxyz": np.round(stc["quat_wxyz"], 5).tolist(),
                        "size_m": list(CHG), "plugged_center": c["plugged_center"],
                        "note": "pos = the centre of the charger's body; local x = its depth 26 mm (the pins point +x, into the "
                                "wall), local y = its width 44 mm, local z = its height 56 mm"}}
    fx = {"desk": {"top_z": d["top_z"], "back_edge_x": d["x"][1], "y": d["y"], "back_panel_x": d["back_panel"]["x"]},
          "wall": {"face_x": sp["wall"]["face_x"], "note": "the gap between the desk's back edge and the wall is 60 mm"},
          "socket_plate": {"center": pl["center"], "size_m": list(PLATE), "face_x": pl["face_x"], "outlets_y": pl["outlets_y"],
                           "charger_outlet": pl["charger_outlet"]},
          "lamp_plug": {"center": sp["lamp_plug"]["center"], "size_m": list(LAMP_PLUG)},
          "plug": {"pins_length_m": PIN_L, "out_mm": round(_travel_mm(env), 3),
                   "note": "pulled straight out (-x) the charger comes loose once the pull exceeds a force that is not reported; "
                           "it then slides out on its pins and is free 16 mm out"},
          "mat": {"center_xy": m["center_xy"], "size_m": list(MAT), "top_z": m["top_z"]},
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
    """The room's fixed cameras (640 x 480, RGB + depth), mounted where a home camera could be; they do not follow the
    seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "gap": ((0.50, 0.06, BT + 0.40), (0.655, 0.06, BT - 0.12), 26.0),       # from above the desk, down into the gap
        "socket": ((0.650, -0.42, BT - 0.08), (0.660, 0.06, BT - 0.15), 30.0),   # low in the gap, along the wall
        "desk": ((0.72, -0.30, BT + 0.45), (0.38, -0.20, BT), 26.0),            # the cork mat on the desk
    }
