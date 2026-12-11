"""Scene module of the RoboDIY Exam task lift-the-dewar-lid.

Lift the lid off the liquid-nitrogen dewar and set it down upright on the rubber mat.

A molecular-biology lab. On the bench stands a liquid-nitrogen dewar (200 mm across, 250 mm tall). Its lid (a cap
120 mm across, a plug 100 mm across under it) sits flush in the collar round the neck: there is no edge to grip, and it
is wider than the stock fingers open. Its only handle is a T-slot in the middle of its top: a slot 12 x 30 mm through a
4 mm plate, over a round chamber 34 mm across and 9 mm deep. The lid is heavy (hidden: 0.6-1.0 kg) and its seal holds
it down (hidden: 6-14 N more): it comes up only when pulled straight and hard enough. A T-shaped key goes down the slot,
turns a quarter turn under the plate and lifts it. A rubber mat lies on the bench beside the dewar.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the lid
can touch is a real PhysX collider (the bench, the dewar, its collar and neck, the mat: static; the lid: a rigid body
of convex pieces: the plate round the slot, the ring round the chamber, the cap's floor, the plug); the room around is
visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the seal, a D6 joint world -> lid that keeps it square
(rotations locked; x and y left to the collar) with a capped linear drive along z (velocity target 0, damping 1e4, force
cap = the hidden seal): the lid rises only while pulled with more than its weight plus the seal. Once it is 20 mm up the
runtime hook lowers the joint's break force and torque: the seal lets go and the lid is free.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "lift-the-dewar-lid"
TITLE = "Lift the dewar lid"
GOAL = "Lift the lid off the liquid-nitrogen dewar and set it down upright on the rubber mat."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 71000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the lid's weight and seal are hidden (felt as it is pulled)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how heavy the lid is and how hard its seal holds."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.20, -0.80, 1.50), (0.45, -0.08, 1.00), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
PARTS = {"lid": ROOT + "/Lid"}
SEALABLE = {"lid": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SEAL_J = ROOT + "/Mech/Seal"
SEAL_FREE = 0.020                             # the seal lets go this far up
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

DEWAR_R, DEWAR_H = 0.100, 0.220               # the dewar's body: radius, height (to the collar)
COLLAR_R, COLLAR_H = 0.075, 0.030             # the collar round the neck: outer radius, height (its top = the dewar's top)
RECESS_R, RECESS_D = 0.061, 0.015             # the recess the cap sits in: radius, depth
BORE_R, BORE_D = 0.051, 0.060                 # the neck's bore under it: radius, depth below the collar's top
CAP_R, CAP_H = 0.060, 0.015                   # the lid: its cap (flush with the collar's top)
PLUG_R, PLUG_H = 0.050, 0.040                 # and the plug under it
PLATE_T = 0.004                               # the cap's top plate
SLOT = (0.012, 0.030)                         # the T-slot through it: across, along (lid frame x, y)
CHAMBER_R, CHAMBER_D = 0.017, 0.009           # the chamber under the plate
LID_MU = 0.4
MASS = (0.6, 1.0)                             # the lid's mass (kg; hidden)
SEAL = (6.0, 14.0)                            # the seal, on top of its weight (N; hidden)
MAT = (0.20, 0.20, 0.005)                     # the rubber mat


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    dx, dy = 0.50 + j(0.015), 0.08 + j(0.020)
    yaw = j(25.0)                             # the slot's turn about the lid's axis
    mass = float(rng.uniform(*MASS)); seal = float(rng.uniform(*SEAL))   # hidden
    mx, my = 0.42 + j(0.010), -0.22 + j(0.010)
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + DEWAR_H + COLLAR_H
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": top - 0.04,                  # the station path stays above it anyway (hand at >= 1.23 m)
        "dewar": {"center_xy": r5([dx, dy]), "radius": DEWAR_R, "top_z": round(top, 5), "collar_r": COLLAR_R,
                  "recess": [RECESS_R, RECESS_D], "bore": [BORE_R, BORE_D]},
        "lid": {"cap": [CAP_R, CAP_H], "plug": [PLUG_R, PLUG_H], "slot": list(SLOT), "plate_t": PLATE_T, "chamber": [CHAMBER_R, CHAMBER_D],
                "yaw_deg": round(yaw, 3), "mu": LID_MU, "mass": round(mass, 4), "seal_N": round(seal, 3)},
        "mat": {"center_xy": r5([mx, my]), "size": list(MAT), "top_z": round(BT + MAT[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["lid.mass (how heavy the lid is)", "lid.seal_N (how hard its seal holds it down)"],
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
def _circle(n, r, z, x=0.0, y=0.0, phase=0.0):
    return [[x + r * math.cos(phase + 2 * math.pi * k / n), y + r * math.sin(phase + 2 * math.pi * k / n), z] for k in range(n)]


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


def _disc_part(n, r, z0, z1, keep):
    """Points of a disc of radius r (z0..z1) kept by keep(x, y), plus its cut lines' end points: one convex piece."""
    pts = []
    for k in range(2 * n):
        a = 2 * math.pi * k / (2 * n); x, y = r * math.cos(a), r * math.sin(a)
        if keep(x, y):
            pts += [[x, y, z0], [x, y, z1]]
    return pts


def add_task(A, spec):
    """The dewar (static: its body, the collar's recess wall and floor, the neck's bore), the mat (static), the lid (a
    rigid body, origin = the middle of its cap's top, turned by yaw_deg): the plate round the slot (four pieces), the ring
    round the chamber, the cap's floor, the plug."""
    d = spec["dewar"]; dx, dy = d["center_xy"]; top = d["top_z"]
    alu = A.mat("DewarAluminium", (.78, .80, .82), .3, .9); dark = A.mat("DewarDarkGrey", (.18, .19, .21), .45, .3)
    pm = A.pmat("dewar_alu", .4, .35)
    P = ROOT + "/Dewar"
    A.prism(P + "/Body", (dx, dy, BT + DEWAR_H / 2), DEWAR_R, DEWAR_H, alu, 48)
    zb = top - BORE_D                                                  # the solid body ends under the neck's bore
    h = A.hull(P + "/BodyCol", _circle(32, DEWAR_R, BT, dx, dy) + _circle(32, DEWAR_R, zb, dx, dy), None); A.make_collider(h, pm, .0005)
    UsdGeom.Imageable(h).MakeInvisible()
    A.prism(P + "/Shoulder", (dx, dy, BT + DEWAR_H - 0.01), DEWAR_R - 0.004, 0.02, dark, 48, r_top=COLLAR_R + 0.005)
    A.prism(P + "/CollarVis", (dx, dy, top - COLLAR_H / 2), COLLAR_R, COLLAR_H, dark, 48)
    A.prism(P + "/RecessShade", (dx, dy, top - 0.0003), RECESS_R + 0.0004, 0.0004, A.mat("RecessShade", (.05, .05, .06), .6), 48)
    _ring(A, P + "/RecessWall", dx, dy, RECESS_R, COLLAR_R, top - RECESS_D, top, pm)
    _ring(A, P + "/Neck", dx, dy, BORE_R, COLLAR_R, top - BORE_D, top - RECESS_D, pm)
    _ring(A, P + "/Shoulder", dx, dy, COLLAR_R, DEWAR_R, zb, BT + DEWAR_H, pm)
    A.box(P + "/Label", (dx - DEWAR_R + 0.001, dy, BT + 0.17), (0.002, 0.08, 0.05), A.mat("LN2Label", (.95, .85, .10), .5), .0005)
    # the mat
    m = spec["mat"]; mx, my = m["center_xy"]
    A.box(ROOT + "/Mat", (mx, my, BT + MAT[2] / 2), MAT, A.mat("RubberMat", (.12, .13, .14), .9), .002)
    A.collider_box(ROOT + "/MatCol", (mx, my, BT + MAT[2] / 2), MAT, A.pmat("rubber_mat", .8, .7), .0005)
    # the lid
    l = spec["lid"]; L = PARTS["lid"]
    cap = A.mat("LidBlue", (.12, .22, .45), .45, .1); slotm = A.mat("SlotShade", (.03, .03, .04), .6)
    pl = A.pmat("lid_pp", LID_MU, LID_MU)
    S._rigid(A, L, (dx, dy, top), float(l["yaw_deg"]), float(l["mass"]))
    sx, sy = SLOT[0] / 2, SLOT[1] / 2; zt, zb = 0.0, -PLATE_T
    pieces = {"PlateN": lambda x, y: y >= sy, "PlateS": lambda x, y: y <= -sy,
              "PlateE": lambda x, y: x >= sx and abs(y) <= sy + 0.004, "PlateW": lambda x, y: x <= -sx and abs(y) <= sy + 0.004}
    for n_, keep in pieces.items():
        pts = _disc_part(24, CAP_R, zb, zt, keep)
        cx_ = math.sqrt(CAP_R ** 2 - sy ** 2)                        # the chord's ends lie on the cap's circle
        if n_ == "PlateN":
            pts += [[x, sy, z] for x in (-cx_, cx_) for z in (zb, zt)]
            pts = [p for p in pts if p[1] >= sy - 1e-9]
        elif n_ == "PlateS":
            pts += [[x, -sy, z] for x in (-cx_, cx_) for z in (zb, zt)]
            pts = [p for p in pts if p[1] <= -sy + 1e-9]
        else:
            s_ = 1 if n_ == "PlateE" else -1
            pts += [[s_ * sx, y, z] for y in (-sy - 0.004, sy + 0.004) for z in (zb, zt)]
            pts = [p for p in pts if s_ * p[0] >= sx - 1e-9]
        h = A.hull(L + f"/{n_}", pts, cap); A.make_collider(h, pl, .0004)
    _ring(A, L + "/ChamberRing", 0.0, 0.0, CHAMBER_R, CAP_R, -PLATE_T - CHAMBER_D, -PLATE_T, pl, n=20)
    h = A.hull(L + "/Floor", _circle(32, CAP_R, -CAP_H) + _circle(32, CAP_R, -PLATE_T - CHAMBER_D), None); A.make_collider(h, pl, .0004)
    UsdGeom.Imageable(h).MakeInvisible()
    h = A.hull(L + "/Plug", _circle(32, PLUG_R, -CAP_H - PLUG_H) + _circle(32, PLUG_R, -CAP_H), A.mat("PlugFoam", (.85, .86, .84), .7)); A.make_collider(h, pl, .0004)
    A.prism(L + "/CapSide", (0.0, 0.0, -CAP_H / 2), CAP_R, CAP_H - 0.0006, cap, 48)
    A.box(L + "/SlotVis", (0.0, 0.0, 0.0002), (SLOT[0], SLOT[1], 0.0004), slotm, .0001)
    A.box(L + "/GripMark", (0.0, sy + 0.012, 0.0002), (0.004, 0.010, 0.0004), A.mat("MarkWhite", (.9, .9, .9), .5), .0001)
    return {"dewar": P, "lid": L, "mat": ROOT + "/Mat"}


def post_build(H, spec):
    """Declared mechanism: the seal = a D6 joint world -> lid: rotations locked, x and y free (the collar guides it), a
    capped linear drive along z (velocity target 0, damping 1e4, force cap = the hidden seal), breakable at 1e4 N until
    the runtime hook lowers it (the lid 20 mm up)."""
    stage = H["stage"]; d = spec["dewar"]; dx, dy = d["center_xy"]; top = d["top_z"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.Joint.Define(stage, SEAL_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["lid"])])
    kp = k.GetPrim()
    for ax in ("rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    dr = UsdPhysics.DriveAPI.Apply(kp, "transZ")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(1.0e4); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(spec["lid"]["seal_N"]))
    PhysxSchema.PhysxJointAPI.Apply(kp)
    yaw = math.radians(float(spec["lid"]["yaw_deg"])); q = Gf.Quatf(float(math.cos(yaw / 2)), 0.0, 0.0, float(math.sin(yaw / 2)))
    k.CreateLocalPos0Attr(Gf.Vec3f(float(dx), float(dy), float(top))); k.CreateLocalRot0Attr(q)
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(1.0e4); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"seal": SEAL_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Dewar" in p: return "dewar"
    if "/Mat" in p: return "mat"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def lid_geom(spec, st):
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    d = spec["dewar"]; m = spec["mat"]
    bottom = p + R @ np.array([0.0, 0.0, -CAP_H - PLUG_H])
    return {"p": p, "tilt": tilt, "lift": float(p[2] - d["top_z"]),
            "off_neck": float(np.hypot(p[0] - d["center_xy"][0], p[1] - d["center_xy"][1])),
            "mat_r": float(np.hypot(p[0] - m["center_xy"][0], p[1] - m["center_xy"][1])), "mat_up": float(bottom[2] - m["top_z"])}


def extra_state(env):
    """30 Hz: lid_lift_mm (its cap's top above the collar's top), off_neck_mm (its middle from the neck's axis), mat_r_mm
    (from the mat's middle), mat_up_mm (its plug's underside above the mat), lid_tilt_deg; the events lid_loose (the seal
    gives: 2 mm up), lid_off (its plug out of the neck). 20 mm up the runtime hook lowers the seal joint's break force and
    torque: the lid is free."""
    st = getattr(env, "_dw", None)
    if st is None:
        st = env._dw = {"loose": False, "free": False, "off": False, "changes": []}
    g = lid_geom(env.spec, env.part_state("lid")); tnow = round(float(env.world.current_time), 4)
    if not st["loose"] and g["lift"] > 0.002:
        st["loose"] = True
        env.event("lid_loose", label="the seal gives")
    if not st["free"] and g["lift"] > SEAL_FREE:
        st["free"] = True
        jt = UsdPhysics.Joint(env.stage.GetPrimAtPath(SEAL_J))
        jt.GetBreakForceAttr().Set(0.01); jt.GetBreakTorqueAttr().Set(0.0001)
        st["changes"].append({"joint": SEAL_J, "change": "breakForce -> 0.01 N, breakTorque -> 1e-4 N m (the lid 20 mm up: the seal lets go)", "t": tnow})
    if not st["off"] and g["lift"] > CAP_H + PLUG_H + 0.005:
        st["off"] = True
        env.event("lid_off", label="the lid is out of the neck")
    return {"lid_lift_mm": round(1000 * g["lift"], 2), "off_neck_mm": round(1000 * g["off_neck"], 2), "mat_r_mm": round(1000 * g["mat_r"], 2),
            "mat_up_mm": round(1000 * g["mat_up"], 2), "lid_tilt_deg": round(g["tilt"], 2)}


def audit_extra(env):
    st = getattr(env, "_dw", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the seal is a D6 joint world -> lid (square) with a capped linear drive along z (the hidden seal); the "
                    "runtime hook lowers its break force and torque once the lid is 20 mm up. No pose writes to parts."}


def hud(env):
    try:
        g = lid_geom(env.spec, env.part_state("lid"))
        return f"Measured: lid {1000 * g['lift']:.0f} mm up, {1000 * g['off_neck']:.0f} mm off the neck"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; d = sp["dewar"]; m = sp["mat"]
    ls = env.part_state("lid"); g = lid_geom(sp, ls); R = _R(ls["quat_wxyz"])
    ax = R @ np.array([0.0, 1.0, 0.0])
    objs = {"lid": {"pos": np.round(ls["pos"], 5).tolist(), "quat_wxyz": np.round(ls["quat_wxyz"], 5).tolist(),
                    "slot_along_xy": np.round(ax[:2] / max(1e-9, float(np.linalg.norm(ax[:2]))), 5).tolist(), "slot_m": list(SLOT),
                    "plate_t_m": PLATE_T, "chamber_m": [CHAMBER_R, CHAMBER_D], "cap_m": [CAP_R, CAP_H], "plug_m": [PLUG_R, PLUG_H],
                    "lift_m": round(g["lift"], 5),
                    "note": "pos = the middle of its cap's top; the T-slot (12 x 30 mm) is centred there, slot_along_xy = its long "
                            "direction; under the 4 mm plate a round chamber 34 mm across, 9 mm deep; how heavy the lid is and how "
                            "hard its seal holds are not reported"}}
    fx = {"dewar": {"center_xy": d["center_xy"], "radius_m": DEWAR_R, "top_z": d["top_z"], "collar_r_m": COLLAR_R, "recess_m": d["recess"],
                    "bore_m": d["bore"]},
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
    return np.asarray(env.part_state("lid")["pos"], float)


def CAMERAS(spec):
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "lid_top": ((0.40, 0.08, BT + 0.70), (0.50, 0.08, BT + 0.25), 30.0),
        "dewar_side": ((0.20, -0.30, BT + 0.35), (0.50, 0.08, BT + 0.23), 28.0),
        "mat": ((0.30, -0.45, BT + 0.35), (0.42, -0.22, BT + 0.03), 28.0),
    }
