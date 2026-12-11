"""Scene module of the RoboDIY Exam task plate-into-the-reader.

Put the 96-well plate into the plate reader's drawer, A1 corner first as marked, and close the drawer.

A molecular-biology lab. On the bench stands a microplate reader (300 x 260 x 105 mm); its drawer is out: a carrier
(150 x 110 mm) with a recess that fits a standard 96-well plate with 0.7 mm to spare all round (its walls flare to
2 mm at the top), cut through at the middle of both long sides by finger notches 40 mm wide. A 96-well plate (127.8 x
85.5 x 14.4 mm, 60 g) lies on the bench beside it, turned a little: wider than the stock fingers open (80 mm) whichever
way it is taken, and flat on the bench. The drawer slides back into the reader (150 mm) only while pushed harder than
its slides' friction (hidden: 2-5 N); closed, its front lip is flush with the reader's front.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool, the plate
or the drawer can touch is a real PhysX collider (the bench, the reader's case round the drawer's tunnel: static; the
drawer and the plate: rigid bodies); the room around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the drawer's slide, a D6 joint world -> drawer along x from 0
(out) to 150 mm (in), every other axis locked, with a capped linear drive along x (velocity target 0, damping 1e4,
force cap = the hidden slide friction): it moves only while pushed harder than that, and stays where it is let go.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "plate-into-the-reader"
TITLE = "Plate into the reader"
GOAL = "Put the 96-well plate into the plate reader's drawer, A1 corner first as marked, and close the drawer."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 76000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the drawer's slide = declared joint (its friction hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the reader's drawer slides."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.20, -0.80, 1.50), (0.50, -0.02, 0.92), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
PARTS = {"plate": ROOT + "/Plate", "drawer": ROOT + "/Drawer"}
SEALABLE = {"plate": False, "drawer": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SLIDE_J = ROOT + "/Mech/DrawerSlide"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

READER = (0.300, 0.260, 0.105)                # the reader: x (deep), y (wide), height
TUNNEL = (0.120, 0.040, 0.045)                # the drawer's tunnel: width (y), height, its floor above the bench
TUNNEL_D = 0.200                              # how deep it goes into the reader
CARRIER = (0.150, 0.110, 0.004, 0.010)        # the drawer's carrier: x, y, its floor's thickness, its walls' height
RECESS = (0.1292, 0.0870)                     # the recess (at its floor); the walls flare 1.3 mm outward to the top
NOTCH = 0.040                                 # the finger notches through the long walls (along x)
LIP = (0.004, 0.110, 0.025)                   # the drawer's front lip: thickness, width, height
TRAVEL = 0.150
FRICTION = (2.0, 5.0)                         # the drawer's slide friction (N; hidden)
PLATE = (0.12776, 0.08548, 0.01435)           # a standard 96-well plate
PLATE_MASS, PLATE_MU = 0.060, 0.4
WELL_P, WELL_R = 0.009, 0.0035                # well pitch, radius (visual)


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    rx, ry = 0.73 + j(0.010), 0.10 + j(0.015)                    # the reader's middle
    px, py, pyaw = 0.40 + j(0.010), -0.20 + j(0.010), j(12.0)    # the plate on the bench
    fric = float(rng.uniform(*FRICTION))                         # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    front = rx - READER[0] / 2
    closed_cx = front + LIP[0] + CARRIER[0] / 2                  # the carrier's middle with the drawer shut (lip flush)
    open_cx = closed_cx - TRAVEL
    zc = BT + TUNNEL[2] + 0.001                                  # the carrier's underside
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + 0.20,
        "reader": {"center_xy": r5([rx, ry]), "size": list(READER), "front_x": round(front, 5), "tunnel": list(TUNNEL)},
        "drawer": {"open_center_xy": r5([open_cx, ry]), "closed_center_xy": r5([closed_cx, ry]), "travel": TRAVEL, "bottom_z": round(zc, 5),
                   "floor_z": round(zc + CARRIER[2], 5), "carrier": list(CARRIER), "recess": list(RECESS), "notch": NOTCH, "lip": list(LIP),
                   "friction_N": round(fric, 3)},
        "plate": {"xy": r5([px, py]), "yaw_deg": round(pyaw, 3), "size": list(PLATE), "mass": PLATE_MASS, "mu": PLATE_MU},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["drawer.friction_N (how hard the reader's drawer slides)"],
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


# --------------------------------------------------------------------------------------------------- the task parts
# --------------------------------------------------------------------------------------------------- the task parts
def add_task(A, spec):
    """The reader (its case a static collider round the drawer's tunnel; the lid, display and buttons visual), the drawer
    (a rigid body, origin = its carrier's underside middle: the floor, the recess's flared walls cut by the finger
    notches, the front lip), the plate (a rigid body, origin = the middle of its underside; the wells and the A1 mark
    visual)."""
    rd = spec["reader"]; rx, ry = rd["center_xy"]; X, Y, H = READER; front = rd["front_x"]
    white = A.mat("ReaderWhite", (.90, .91, .92), .35, .1); grey = A.mat("ReaderGrey", (.35, .37, .40), .5); pm = A.pmat("reader", .5, .45)
    P = ROOT + "/Reader"; tw, th, tz = TUNNEL
    zt0, zt1 = BT + tz, BT + tz + th
    A.box(P + "/CaseLow", (rx, ry, BT + tz / 2), (X, Y, tz), white, .004)
    A.box(P + "/CaseHigh", (rx, ry, (zt1 + BT + H) / 2), (X, Y, BT + H - zt1), white, .008)
    for k, s_ in enumerate((-1, 1)):
        yc = ry + s_ * (tw / 2 + (Y - tw) / 4)
        A.box(P + f"/CaseSide{k}", (rx, yc, (zt0 + zt1) / 2), (X, (Y - tw) / 2, th), white, .002)
        A.collider_box(P + f"/CaseSide{k}Col", (rx, yc, (zt0 + zt1) / 2), (X, (Y - tw) / 2, th), pm, .0005)
    A.box(P + "/TunnelBack", (front + TUNNEL_D + (X - TUNNEL_D) / 2, ry, (zt0 + zt1) / 2), (X - TUNNEL_D, tw, th), white, .002)
    A.collider_box(P + "/TunnelBackCol", (front + TUNNEL_D + (X - TUNNEL_D) / 2, ry, (zt0 + zt1) / 2), (X - TUNNEL_D, tw, th), pm, .0005)
    A.collider_box(P + "/CaseLowCol", (rx, ry, BT + tz / 2), (X, Y, tz), pm, .0005)
    A.collider_box(P + "/CaseHighCol", (rx, ry, (zt1 + BT + H) / 2), (X, Y, BT + H - zt1), pm, .0005)
    A.box(P + "/TunnelShade", (front + TUNNEL_D / 2, ry, zt0 + 0.0003), (TUNNEL_D, tw, 0.0006), A.mat("TunnelDark", (.08, .08, .09), .7), .0002)
    A.box(P + "/Display", (front - 0.0005, ry - 0.095, BT + 0.065), (0.002, 0.05, 0.03), A.mat("ReaderDisplay", (.05, .08, .12), .1, emissive=(.2, .4, .8)), .001)
    for k in range(3):
        A.prism(P + f"/Button{k}", (front - 0.001, ry + 0.075 + 0.018 * k, BT + 0.065), 0.005, 0.003, grey, 16, axis="X")
    A.box(P + "/Badge", (rx, ry, BT + H + 0.0005), (0.12, 0.05, 0.001), grey, .0005)
    # the drawer
    d = spec["drawer"]; D = PARTS["drawer"]; ox, oy = d["open_center_xy"]; zc = d["bottom_z"]
    Cx, Cy, Cf, Cw = CARRIER; rxi, ryi = RECESS[0] / 2, RECESS[1] / 2; fl = 0.0013
    S._rigid(A, D, (ox, oy, zc), 0.0, 0.40)
    trayc = A.mat("CarrierBlack", (.10, .10, .11), .5); pd = A.pmat("carrier", .5, .45)
    A.box(D + "/Floor", (0.0, 0.0, Cf / 2), (Cx, Cy, Cf), trayc, .001)
    A.collider_box(D + "/FloorCol", (0.0, 0.0, Cf / 2), (Cx, Cy, Cf), pd, .0004)

    def wall(name, pts):
        h = A.hull(D + "/" + name, pts, trayc); A.make_collider(h, pd, .0004)
    z0, z1 = Cf, Cw
    for s_ in (-1, 1):                                                # the short walls (x ends), full width
        xi0, xi1 = s_ * rxi, s_ * (rxi + fl); xo = s_ * Cx / 2
        wall(f"WallX{'P' if s_ > 0 else 'M'}", [[x, y, z] for y in (-Cy / 2, Cy / 2) for (x, z) in ((xi0, z0), (xi1, z1), (xo, z0), (xo, z1))])
    for s_ in (-1, 1):                                                # the long walls (y sides), cut by the notch
        yi0, yi1 = s_ * ryi, s_ * (ryi + fl); yo = s_ * Cy / 2
        for t_, (xa, xb) in enumerate(((-rxi, -NOTCH / 2), (NOTCH / 2, rxi))):
            wall(f"WallY{'P' if s_ > 0 else 'M'}{t_}", [[x, y, z] for x in (xa, xb) for (y, z) in ((yi0, z0), (yi1, z1), (yo, z0), (yo, z1))])
    lx = -Cx / 2 - LIP[0] / 2
    A.box(D + "/Lip", (lx, 0.0, LIP[2] / 2), LIP, A.mat("LipGrey", (.55, .57, .60), .4, .3), .001)
    A.collider_box(D + "/LipCol", (lx, 0.0, LIP[2] / 2), LIP, pd, .0004)
    A.box(D + "/A1Mark", (-rxi + 0.006, ryi - 0.006, Cf + 0.0002), (0.006, 0.006, 0.0004), A.mat("A1MarkRed", (.85, .1, .1), .5), .0001)
    # the plate
    pl = spec["plate"]; Pp = PARTS["plate"]; px, py = pl["xy"]; Lx, Ly, Lz = PLATE
    S._rigid(A, Pp, (px, py, BT), float(pl["yaw_deg"]), PLATE_MASS)
    clear = A.mat("PlatePolystyrene", (.88, .90, .92), .2, 0.0, opacity=0.85)
    A.box(Pp + "/Body", (0.0, 0.0, Lz / 2), (Lx, Ly, Lz), clear, .001)
    A.collider_box(Pp + "/BodyCol", (0.0, 0.0, Lz / 2), (Lx, Ly, Lz), A.pmat("plate_ps", PLATE_MU, PLATE_MU - 0.05), .0004)
    wellm = A.mat("WellSample", (.85, .55, .15), .3)
    for r in range(8):
        for c in range(12):
            A.prism(Pp + f"/W{r}{c:02d}", (-0.0495 + WELL_P * c, 0.0315 - WELL_P * r, Lz + 0.0002), WELL_R, 0.0004, wellm, 12)
    A.box(Pp + "/A1Tag", (-Lx / 2 + 0.004, Ly / 2 - 0.004, Lz + 0.0004), (0.005, 0.005, 0.0006), A.mat("A1TagRed", (.85, .1, .1), .5), .0001)
    return {"reader": P, "drawer": D, "plate": Pp}


def post_build(H, spec):
    """Declared mechanism: the drawer's slide = a D6 joint world -> drawer along x 0..150 mm, every other axis locked, a
    capped linear drive along x (velocity target 0, damping 1e4, force cap = the hidden slide friction)."""
    stage = H["stage"]; d = spec["drawer"]; ox, oy = d["open_center_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.Joint.Define(stage, SLIDE_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["drawer"])])
    kp = k.GetPrim()
    for ax in ("transY", "transZ", "rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    la = UsdPhysics.LimitAPI.Apply(kp, "transX"); la.CreateLowAttr(0.0); la.CreateHighAttr(TRAVEL)
    dr = UsdPhysics.DriveAPI.Apply(kp, "transX")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(1.0e4); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(d["friction_N"]))
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(ox), float(oy), float(d["bottom_z"]))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"slide": SLIDE_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Reader" in p: return "reader"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def drawer_in(spec, st):
    return float(np.asarray(st["pos"], float)[0] - spec["drawer"]["open_center_xy"][0])


def plate_geom(spec, plate_st, drawer_st):
    """The plate's middle and yaw in the drawer's frame (the drawer does not turn): its offset from the recess's middle,
    its underside above the recess's floor, its yaw (0 = A1 at the drawer's -x, +y corner, as marked)."""
    p = np.asarray(plate_st["pos"], float); R = _R(plate_st["quat_wxyz"]); dp = np.asarray(drawer_st["pos"], float)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    yaw = math.degrees(math.atan2(float(R[1, 0]), float(R[0, 0])))
    return {"dx": float(p[0] - dp[0]), "dy": float(p[1] - dp[1]), "up": float(p[2] - (dp[2] + CARRIER[2])), "yaw": yaw, "tilt": tilt,
            "lift": float(p[2] - BT)}


def extra_state(env):
    """30 Hz: drawer_in_mm (how far the drawer is pushed in from out), plate_dx_mm, plate_dy_mm (its middle from the
    recess's middle), plate_up_mm (its underside above the recess's floor), plate_yaw_deg (0 = A1 as marked),
    plate_tilt_deg, plate_lift_mm (its underside above the bench). Events: plate_lifted (20 mm), plate_seated,
    drawer_closed."""
    st = getattr(env, "_rd", None)
    if st is None:
        st = env._rd = {"lifted": False, "seated": False, "closed": False}
    sp = env.spec; ds = env.part_state("drawer"); g = plate_geom(sp, env.part_state("plate"), ds); di = drawer_in(sp, ds)
    if not st["lifted"] and g["lift"] > 0.020:
        st["lifted"] = True
        env.event("plate_lifted", label="the plate is lifted")
    if not st["seated"] and abs(g["dx"]) < 0.002 and abs(g["dy"]) < 0.002 and abs(g["up"]) < 0.001:
        st["seated"] = True
        env.event("plate_seated", label="the plate is in the carrier")
    if not st["closed"] and di > TRAVEL - 0.003:
        st["closed"] = True
        env.event("drawer_closed", label="the drawer is closed")
    return {"drawer_in_mm": round(1000 * di, 2), "plate_dx_mm": round(1000 * g["dx"], 2), "plate_dy_mm": round(1000 * g["dy"], 2),
            "plate_up_mm": round(1000 * g["up"], 2), "plate_yaw_deg": round(g["yaw"], 2), "plate_tilt_deg": round(g["tilt"], 2),
            "plate_lift_mm": round(1000 * g["lift"], 2)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the drawer's slide is a D6 joint world -> drawer (along x 0..150 mm) with a capped linear drive along x (the "
                    "hidden slide friction); nothing changes it at run time. No pose writes to parts."}


def hud(env):
    try:
        sp = env.spec; ds = env.part_state("drawer"); g = plate_geom(sp, env.part_state("plate"), ds)
        return f"Measured: drawer {1000 * drawer_in(sp, ds):.0f} mm in · plate {1000 * g['lift']:.0f} mm up"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; rd = sp["reader"]
    ps = env.part_state("plate"); ds = env.part_state("drawer"); g = plate_geom(sp, ps, ds); dp = np.asarray(ds["pos"], float)
    objs = {"plate": {"pos": np.round(ps["pos"], 5).tolist(), "quat_wxyz": np.round(ps["quat_wxyz"], 5).tolist(), "yaw_deg": round(g["yaw"], 3),
                      "size_m": list(PLATE), "mass_kg": PLATE_MASS, "friction": PLATE_MU,
                      "note": "pos = the middle of its underside; yaw 0 = its long side along x with A1 (the red tag) at the -x, +y "
                              "corner, as the drawer's A1 mark wants it"},
            "drawer": {"pos": np.round(dp, 5).tolist(), "in_m": round(drawer_in(sp, ds), 5), "travel_m": TRAVEL,
                       "recess_center_xyz": [round(float(dp[0]), 5), round(float(dp[1]), 5), round(float(dp[2]) + CARRIER[2], 5)],
                       "recess_m": list(RECESS), "recess_flare_m": 0.0013, "wall_top_z": round(float(dp[2]) + CARRIER[3], 5),
                       "notch_m": NOTCH, "carrier_m": list(CARRIER), "lip_m": list(LIP),
                       "lip_front_x": round(float(dp[0]) - CARRIER[0] / 2 - LIP[0], 5),
                       "note": "pos = the middle of its carrier's underside; the recess (its floor at recess_center_xyz) fits the plate "
                               "with 0.7 mm all round at the floor, 2 mm at the top; finger notches 40 mm wide cut the long walls at "
                               "their middle; it slides +x into the reader (in_m from 0 to 0.15); how hard it slides is not reported"}}
    fx = {"reader": {"center_xy": rd["center_xy"], "size_m": list(READER), "front_x": rd["front_x"], "tunnel_m": list(TUNNEL)},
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
    return np.asarray(env.part_state("plate")["pos"], float) + np.array([0.0, 0.0, 0.01])


def CAMERAS(spec):
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "drawer": ((0.30, 0.10, BT + 0.40), (0.55, 0.10, BT + 0.05), 30.0),
        "reader_side": ((0.55, -0.35, BT + 0.25), (0.62, 0.10, BT + 0.06), 28.0),
        "plate": ((0.25, -0.40, BT + 0.30), (0.40, -0.20, BT + 0.02), 28.0),
    }
