"""Scene module of the RoboDIY Exam task stir-bar-from-digestion-vessel: unscrew the lid of a digestion vessel, take the
PTFE stir bar out of the vessel's deep, narrow bore and drop it into the rinse beaker, then put the lid back and screw it
down.

A tall stainless digestion vessel (Ø 100 mm, PTFE-lined bore Ø 22-26 mm, 150-180 mm deep) is closed by a recessed steel
lid (Ø 76 x 8 mm, flush, no grip edge, a paper label at a hidden spot) held by two slotted cheese-head screws whose
thread hands are hidden. A PTFE magnetic stir bar (Ø 6 x 12-14 mm, mu 0.1) lies on the bore floor.
Coordinates: metres, Z up, robot base on the bench (top z = 0.86). The vessel, the beaker and the bench are static
colliders; the stir bar and the lid are the dynamic parts. Robot/tool contact on the vessel is logged (<= 25 N).
Declared mechanisms (true force limits via articulation drives; runtime switches in extra_state):
  * screws: links of fixed-base articulations, a revolute joint with a Coulomb friction torque (saturated damping
    drive) and a one-sided stop at the seat; each screw's thread hand is hidden;
  * lid clamp: a fixed joint lid <-> world, released when both screws have been loosened >= 720 deg and re-created when
    the lid is seated again and both screws are tightened back to within 30 deg of their seat.
"""
import math

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "stir-bar-from-digestion-vessel"
TITLE = "Stir bar from a digestion vessel"
GOAL = ("Unscrew the lid of the digestion vessel, take the PTFE stir bar out of the vessel's deep narrow bore and drop it "
        "into the rinse beaker, then put the lid back and screw it down.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
FOOTER = "Tool change and 3D print = assumed black-box service · screws = declared joints (friction torque, seat stop) · lid clamp = declared"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: each screw's thread hand, the label spot and the screw torque."
BENCH_Z = 0.86

Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -1.05, 1.70), (0.36, 0.0, 1.02), 25.0)
PIP_OFF = (0.17, -0.19, 0.13)
PIP_FOCAL = 40.0
PARTS = {"bar": ROOT + "/StirBar", "cover": ROOT + "/Cover"}
SEALABLE = {"bar": False, "cover": True}
CLAMP = ROOT + "/Mech/CoverClamp"
DECLARED_JOINTS = [ROOT + "/Mech/CoverClamp", ROOT + "/Mech/Screw"]
# ---- the lid and its screws
HOUSING_OD = 0.100
COVER_R, COVER_T = 0.038, 0.008
RECESS_R = 0.0383
SCREW_R = 0.0315
SLOT_HALF_DEG = 14.0
HEAD_R, HEAD_H = 0.0050, 0.005
SCREW_MASS, SCREW_INERTIA = 0.05, 5e-6
SLOT_W, SLOT_D, SLOT_CH = 0.0020, 0.0025, 0.0003
LABEL_SPOTS = {"centre": (0.0, 0.0), "east": (0.021, 0.0), "west": (-0.021, 0.0)}
LABEL_SIZE = (0.012, 0.034)
LOOSE_DEG, TIGHT_DEG = 720.0, 30.0
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
PHYS_DT = 1.0 / 240.0
IK_SMOOTH = True
V_TOP = BENCH_Z + 0.225               # vessel top face = lid seat (bore mouth)
V_FOOT = BENCH_Z + 0.030              # vessel stands on a 30 mm fixture plate


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: the vessel's place, bore and depth, the bar's length and yaw, the beaker's place, the
    lid's yaw and screw slot angles; hidden: the label spot, the screw torque and each screw's thread hand."""
    rng = np.random.default_rng(38000 + int(seed))
    j = lambda s: float(rng.uniform(-s, s))
    hc = [0.50 + j(0.012), 0.06 + j(0.012)]
    D = float(rng.uniform(0.022, 0.026)); depth = float(rng.uniform(0.150, 0.180)); L = float(rng.uniform(0.012, 0.014))
    spec = {
        "task": TASK_ID, "seed": int(seed),
        "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, 0.0, BENCH_Z + 0.012],
        # "housing" = the vessel's top (the lid seat)
        "housing": {"center_xy": hc, "od": HOUSING_OD, "top_z": V_TOP, "fixture_top_z": V_FOOT},
        "vessel": {"center_xy": hc, "od": HOUSING_OD, "top_z": V_TOP, "bore_d": D, "bore_depth": depth, "floor_z": V_TOP - depth,
                   "mouth_chamfer": 0.0010, "liner_mu": 0.08},
        "bar": {"length": L, "d": 0.006, "mass": 0.003 + 0.1 * L, "mu": 0.10, "yaw_deg": float(rng.uniform(0, 180))},
        "beaker": {"center_xy": [0.34 + j(0.012), -0.22 + j(0.012)], "inner_r": 0.030, "wall": 0.002, "height": 0.070, "floor_z": BENCH_Z + 0.004},
        "station": {"center_xy": [-0.02, 0.60], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.34},
        "limits": {"liner_force_N": 25.0},
        "hidden": [],
    }
    cr = np.random.default_rng(38500 + int(seed))
    lab = ["centre", "east", "west"][int(cr.integers(0, 3))]
    spec["cover"] = {"r": COVER_R, "t": COVER_T, "recess_r": RECESS_R, "seat_z": V_TOP, "top_z": V_TOP + COVER_T, "yaw_deg": float(cr.uniform(-15.0, 15.0)),
                     "slot_half_deg": SLOT_HALF_DEG, "mass": 0.30, "mu": 0.35, "label": {"spot": lab, "xy_local": list(LABEL_SPOTS[lab]), "size": list(LABEL_SIZE)}}
    spec["screws"] = {"r": SCREW_R, "angles_deg": [90.0, 270.0], "head_r": HEAD_R, "head_h": HEAD_H, "slot_width": SLOT_W, "slot_depth": SLOT_D,
                      "slot_yaw_deg": [float(cr.uniform(-90, 90)), float(cr.uniform(-90, 90))], "friction_torque_Nm": float(cr.uniform(0.35, 0.60)),
                      "loosen_deg": LOOSE_DEG, "tight_deg": TIGHT_DEG,
                      "thread_hand": ["left" if cr.random() < 0.5 else "right" for _ in range(2)]}
    spec["clear_top_z"] = V_TOP + COVER_T + 0.05
    spec["hidden"] = ["cover.label.spot", "screws.thread_hand", "screws.friction_torque_Nm"]
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.85], "z": [BENCH_Z, BENCH_Z + 0.75]}


def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _polyprism(A, path, poly, z0, z1, mat, pm=None, offset=.0004):
    h = A.hull(path, [[p[0], p[1], z] for z in (z0, z1) for p in poly], mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    return h


def _fixed_base_articulation(A, path, base_pos):
    st = A.stage
    root = UsdGeom.Xform.Define(st, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(48); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, path + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([path + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return path + "/Base"


def _radial_spring(A, path, base, link, base_pos, link_pos, ang_deg, travel, preload, k):
    """Prismatic joint along the radial unit vector (outward = retraction), joint frame rotated by ang about z.
    Drive: stiffness k, target -preload/k (inward, beyond the stop) -> force at the stop = preload."""
    st = A.stage
    j = UsdPhysics.PrismaticJoint.Define(st, path)
    j.CreateBody0Rel().SetTargets([base]); j.CreateBody1Rel().SetTargets([link])
    j.CreateAxisAttr("X")
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(ang_deg)).GetQuat()
    qf = Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary()))
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, np.asarray(link_pos) - np.asarray(base_pos)))); j.CreateLocalRot0Attr().Set(qf)
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))   # link already rotated by ang
    j.CreateLowerLimitAttr(0.0); j.CreateUpperLimitAttr(float(travel))
    j.CreateCollisionEnabledAttr(False)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(k)); d.CreateDampingAttr(80.0)
    d.CreateTargetPositionAttr(float(-preload / k)); d.CreateMaxForceAttr(1000.0)
    return path




def add_backdrop(A, spec):
    """Visual-only analytical chemistry lab: vinyl floor, pale walls, wall cabinets, a fume-hood front, a reagent shelf, a
    hot-plate stirrer and a digestion block on a side cabinet. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 3.0)
    X0 = -1.10
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("LabWallBlue", (.62, .72, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, -1.65, 1.6), (6.0, 0.12, 3.2), A.mat("LabWallWhite", (.88, .89, .88), .85), .002, 3.0)
    cab = A.mat("LabCabinetWhite", (.90, .91, .90), .45); handle = A.mat("LabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-1.0, -0.4, 0.2, 0.8)):
        A.box(P + f"/WallCab{i}", (X0 + 0.18, yy, 2.05), (0.34, 0.58, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (X0 + 0.355, yy + 0.22, 1.80), (0.012, 0.012, 0.12), handle, .002)
    # fume hood front (visual) to the right of the bench
    hood = A.mat("HoodFrame", (.80, .82, .84), .35, .3); sash = A.mat("HoodSash", (.75, .85, .90), .05, .0, opacity=0.25)
    A.box(P + "/Hood/Body", (0.5, -1.38, 1.40), (1.2, 0.42, 1.60), hood, .01)
    A.box(P + "/Hood/Sash", (0.5, -1.16, 1.25), (1.0, 0.01, 0.55), sash, .002)
    shelf = A.mat("ShelfSteel", (.70, .72, .74), .35, .8)
    A.box(P + "/ReagentShelf", (X0 + 0.12, 1.30, 1.30), (0.22, 0.70, 0.02), shelf, .003)
    for i in range(7):
        col = [(.55, .30, .10), (.85, .85, .80), (.20, .35, .70), (.80, .75, .20)][i % 4]
        A.prism(P + f"/Bottle{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.075), 0.032, 0.15, A.mat(f"Bottle{i % 4}", col, .2), 20)
        A.prism(P + f"/BottleCap{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.16), 0.016, 0.02, A.mat("BottleCapBlue", (.10, .20, .55), .5), 16)
    # side cabinet (left of the robot, behind the tool station) with a hot-plate stirrer and a digestion block (visual)
    A.box(P + "/SideCab", (-0.70, -0.55, 0.45), (0.50, 0.55, 0.90), cab, .006)
    grey = A.mat("StirrerGrey", (.82, .83, .84), .4, .2)
    A.box(P + "/Stirrer/Body", (-0.72, -0.50, 0.94), (0.20, 0.30, 0.08), grey, .01)
    A.prism(P + "/Stirrer/Plate", (-0.72, -0.53, 0.985), 0.075, 0.008, A.mat("StirrerPlate", (.85, .85, .83), .3, .6), 32)
    A.box(P + "/Block/Body", (-0.66, -0.75, 0.97), (0.26, 0.16, 0.14), A.mat("BlockAlu", (.70, .71, .73), .35, .8), .01)
    for i in range(4):
        A.prism(P + f"/Block/Vessel{i}", (-0.75 + 0.06 * i, -0.75, 1.07), 0.022, 0.07, A.mat("VesselSteel", (.74, .75, .77), .2, 1.), 24)
    lamp = A.mat("LabLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.2, 9.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    for name, asset, xy, yaw in [("Tote", "tote_b02", (1.25, -0.95), 30.0), ("Drum", "steeldrum_a03", (1.35, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    top = A.mat("LabBenchTop", (.16, .17, .19), .55, .05)
    frame = A.mat("LabBenchFrame", (.86, .87, .88), .45, .3)
    x0, x1, y0, y1 = -0.30, 0.85, -0.48, 0.48
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2), (0.06, 0.06, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Rail", ((x0 + x1) / 2, y1 - 0.04, 0.20), (x1 - x0 - 0.08, 0.05, 0.05), frame, .003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.85, .86, .88), stripe=(.15, .45, .80), cabinet=True)
    info["fixture"] = add_vessel(A, spec)
    info["beaker"] = add_beaker(A, spec)
    info["bar"] = add_bar(A, spec)
    info["screws"] = add_screws(A, spec)
    info["cover"] = add_cover(A, spec)
    return info


def add_vessel(A, spec):
    """Digestion vessel (static): stainless body Ø100 on a fixture plate, PTFE-lined bore (Ø22-26, 150-180 deep) with a 1 mm
    mouth chamfer, a raised rim round the lid recess."""
    v = spec["vessel"]; hx, hy = v["center_xy"]
    steel = A.mat("VesselBody", (.72, .73, .75), .22, 1.); ptfe = A.mat("PTFELiner", (.95, .95, .93), .5)
    plate = A.mat("FixturePlate", (.12, .14, .16), .4, .6)
    pm = A.pmat("vessel_steel", .30, .25); pl = A.pmat("ptfe_liner", v["liner_mu"], v["liner_mu"] - .02, "min")
    A.box(ROOT + "/Fixture/Plate", (hx, hy, BENCH_Z + 0.015), (0.18, 0.18, 0.03), plate, .003)
    A.collider_box(ROOT + "/Fixture/PlateCol", (hx, hy, BENCH_Z + 0.015), (0.18, 0.18, 0.03), pm)
    P = ROOT + "/Fixture/Vessel"; A.xform(P, (hx, hy, 0.0))
    zt = v["top_z"]; zf = v["floor_z"]; rb = v["bore_d"] / 2; R = v["od"] / 2; ch = v["mouth_chamfer"]
    # body = the bore-wall segments themselves (steel visual, no separate shell: a coincident shell z-fought with them);
    # the PTFE liner is a visual-only tube 0.1-0.3 mm inside the bore wall
    h = A.hull(P + "/Floor", [[p[0], p[1], z] for z in (V_FOOT, zf) for p in _poly(R, 40)], steel); A.make_collider(h, pl, .0004)
    A.hull(P + "/FloorVis", [[p[0], p[1], z] for z in (zf, zf + 0.0004) for p in _poly(rb - 0.0004, 40)], ptfe)
    S.ring_colliders(A, P + "/Bore", (0, 0), rb, R, zf, zt - ch, pl, n=40, visual_mat=steel)
    S.cone_ring_colliders(A, P + "/Mouth", (0, 0), rb, rb + ch, R, zt - ch, zt, pl, n=40, visual_mat=steel)
    _tube(A, P + "/Liner", rb - 0.0003, rb - 0.0001, zf, zt - ch, ptfe)
    for h_ in S.ring_colliders(A, P + "/Rim", (0, 0), RECESS_R, R, zt, zt + COVER_T - 0.0008, pm, n=36, visual_mat=steel) + \
              S.cone_ring_colliders(A, P + "/RimMouth", (0, 0), RECESS_R, RECESS_R + 0.0008, R, zt + COVER_T - 0.0008, zt + COVER_T, pm, n=36, visual_mat=steel):
        PhysxSchema.PhysxCollisionAPI(h_ if isinstance(h_, Usd.Prim) else h_.GetPrim()).CreateContactOffsetAttr(0.00015)
    A.box(P + "/Nameplate", (R + 0.0005, 0, V_FOOT + 0.06), (0.001, 0.04, 0.02), A.mat("PlateAlu", (.78, .78, .76), .35, .8), .0003)
    A.box(P + "/Hazard", (R + 0.0006, 0, V_FOOT + 0.10), (0.001, 0.03, 0.03), A.mat("HazardYellow", (.95, .80, .10), .5), .0003)
    return {"vessel": P, "floor_z": zf}


def _tube(A, path, r0, r1, z0, z1, mat, nn=64):
    """Visual-only annular tube mesh (inner radius r0, outer r1)."""
    pts, faces = [], []
    for kk in range(nn):
        a0, a1 = 2 * math.pi * kk / nn, 2 * math.pi * (kk + 1) / nn
        for q in ([[r1 * math.cos(a0), r1 * math.sin(a0), z0], [r1 * math.cos(a1), r1 * math.sin(a1), z0], [r1 * math.cos(a1), r1 * math.sin(a1), z1], [r1 * math.cos(a0), r1 * math.sin(a0), z1]],
                  [[r0 * math.cos(a1), r0 * math.sin(a1), z0], [r0 * math.cos(a0), r0 * math.sin(a0), z0], [r0 * math.cos(a0), r0 * math.sin(a0), z1], [r0 * math.cos(a1), r0 * math.sin(a1), z1]]):
            i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
    return A.mesh(path, pts, faces, mat)


def add_beaker(A, spec):
    """Glass rinse beaker (static, empty) on the bench."""
    b = spec["beaker"]; bx, by = b["center_xy"]; r = b["inner_r"]; z0 = b["floor_z"]; z1 = z0 + b["height"]
    P = ROOT + "/Beaker"; A.xform(P, (bx, by, 0.0))
    glass = A.mat("Glass", (.86, .92, .95), .03, .0, opacity=0.22); pm = A.pmat("glass", .5, .4)
    S.ring_colliders(A, P + "/Wall", (0, 0), r, r + b["wall"], BENCH_Z, z1, pm, n=40, visual_mat=glass)
    h = A.hull(P + "/Bottom", [[p[0], p[1], z] for z in (BENCH_Z, z0) for p in _poly(r + b["wall"], 40)], glass); A.make_collider(h, pm, .0004)
    white = A.mat("Graduation", (.97, .97, .97), .4)
    for k in range(1, 4):
        A.box(P + f"/Mark{k}", (-(r + b["wall"] + 0.0002), 0.0, z0 + 0.015 * k), (0.0003, 0.012, 0.0008), white, .00005)
    return {"beaker": P}


def add_bar(A, spec):
    """PTFE magnetic stir bar lying on the bore floor."""
    b = spec["bar"]; v = spec["vessel"]; cx, cy = v["center_xy"]; L, d = b["length"], b["d"]
    PB = PARTS["bar"]
    S._rigid(A, PB, (cx, cy, v["floor_z"] + d / 2 + 0.0002), b["yaw_deg"], b["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PB)).CreateEnableSpeculativeCCDAttr(True)
    n = 8; pts = []
    for x, rr in [(-L / 2, d / 2 * 0.55), (-L / 2 + d * 0.35, d / 2), (L / 2 - d * 0.35, d / 2), (L / 2, d / 2 * 0.55)]:
        pts += [[x, rr * math.cos(2 * math.pi * k / n + math.pi / n), rr * math.sin(2 * math.pi * k / n + math.pi / n)] for k in range(n)]
    h = A.hull(PB + "/Body", pts, A.mat("PTFE", (.97, .97, .96), .45))
    A.make_collider(h, A.pmat("ptfe", b["mu"], b["mu"] * 0.8, "min"), .0004)
    A.box(PB + "/Ring", (0, 0, 0), (0.0015, d * 1.005, d * 1.005), A.mat("PivotRing", (.3, .3, .32), .4), .0004)
    return {"path": PB}


# ------------------------------------------------------------------------------------------------ the lid (the part called "cover") and its screws
def _rot(yaw_deg):
    c, s_ = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return np.array([[c, -s_], [s_, c]])


def body_to_world(spec, xy):
    return (np.array(spec["housing"]["center_xy"]) + _rot(spec["cover"]["yaw_deg"]) @ np.asarray(xy, float)).tolist()


def screw_xy(spec, k):
    a = math.radians(spec["screws"]["angles_deg"][k]); r = spec["screws"]["r"]
    return body_to_world(spec, [r * math.cos(a), r * math.sin(a)])


def hand_sign(spec, k):
    return -1.0 if spec["screws"]["thread_hand"][k] == "left" else 1.0


def _fb_art(A, path, base_pos, iters=32):
    st = A.stage
    root = UsdGeom.Xform.Define(st, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(iters); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, path + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([path + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return path + "/Base"


def add_screws(A, spec):
    """Two slotted cheese-head screws: links of fixed-base articulations, revolute joint (z), Coulomb friction
    torque (saturated damping drive), one-sided stop at the seat in the tightening direction (hand per screw)."""
    st = A.stage; sc = spec["screws"]; cv = spec["cover"]
    steel = A.mat("ScrewBlack", (.06, .06, .07), .35, .8); pm = A.pmat("screw_steel", .35, .30)
    out = []
    for k in range(2):
        sx, sy = screw_xy(spec, k)
        PM = ROOT + f"/Mech/Screw{k}"
        z_top = cv["top_z"] - 0.0005; z_bot = z_top - HEAD_H
        base = _fb_art(A, PM, (sx, sy, z_bot - 0.004))
        PL = PM + "/Head"; hy = sc["slot_yaw_deg"][k]
        hp = S._rigid(A, PL, (sx, sy, z_top), hy, SCREW_MASS)
        UsdPhysics.MassAPI(hp).CreateDiagonalInertiaAttr(Gf.Vec3f(SCREW_INERTIA, SCREW_INERTIA, SCREW_INERTIA))
        w2 = SLOT_W / 2
        for side in (-1, 1):
            arc = [[side * abs(HEAD_R * math.cos(a)), HEAD_R * math.sin(a)] for a in np.linspace(-math.pi / 2, math.pi / 2, 13)]
            arc = [[x, y] for x, y in arc if abs(x) >= w2]
            lo = [[side * w2, -math.sqrt(HEAD_R ** 2 - w2 ** 2)], [side * w2, math.sqrt(HEAD_R ** 2 - w2 ** 2)]] + arc
            hi = [[side * (w2 + SLOT_CH), -math.sqrt(HEAD_R ** 2 - (w2 + SLOT_CH) ** 2)], [side * (w2 + SLOT_CH), math.sqrt(HEAD_R ** 2 - (w2 + SLOT_CH) ** 2)]] + [[x, y] for x, y in arc if abs(x) >= w2 + SLOT_CH]
            pts = [[x, y, z] for x, y in lo for z in (-HEAD_H, -SLOT_CH)] + [[x, y, 0.0] for x, y in hi]
            h = A.hull(PL + f"/Col/Half{'P' if side > 0 else 'M'}", pts, None); A.make_collider(h, pm, .0003); UsdGeom.Imageable(h).MakeInvisible()
        fl = A.hull(PL + "/Col/Floor", [[x, y, z] for x, y in _poly(HEAD_R, 24) for z in (-HEAD_H, -SLOT_D)], None)
        A.make_collider(fl, pm, .0003); UsdGeom.Imageable(fl).MakeInvisible()
        A.prism(PL + "/Vis", (0, 0, -HEAD_H / 2), HEAD_R, HEAD_H, steel, 36)
        A.box(PL + "/VisSlot", (0, 0, -SLOT_D / 2 + 0.0001), (SLOT_W, 2 * HEAD_R - 0.0002, SLOT_D), A.mat("SlotDark", (.02, .02, .02), .7), .00005)
        PhysxSchema.PhysxRigidBodyAPI.Apply(st.GetPrimAtPath(PL)).CreateEnableSpeculativeCCDAttr(True)
        jt = UsdPhysics.RevoluteJoint.Define(st, PM + "/Thread")
        jt.CreateBody0Rel().SetTargets([base]); jt.CreateBody1Rel().SetTargets([PL]); jt.CreateAxisAttr("Z")
        qh = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(hy)).GetQuat()
        jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(HEAD_H + 0.004))); jt.CreateLocalRot0Attr().Set(Gf.Quatf(float(qh.GetReal()), *map(float, qh.GetImaginary())))
        jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        jt.CreateCollisionEnabledAttr(False)
        lo_, hi_ = (-0.3, 7200.0) if sc["thread_hand"][k] == "right" else (-7200.0, 0.3)
        jt.CreateLowerLimitAttr(float(lo_)); jt.CreateUpperLimitAttr(float(hi_))
        drv = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
        drv.CreateTypeAttr("force"); drv.CreateStiffnessAttr(0.0); drv.CreateDampingAttr(20.0)
        drv.CreateMaxForceAttr(float(sc["friction_torque_Nm"])); drv.CreateTargetVelocityAttr(0.0)
        PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
        A.prism(PM + "/ShankVis", (sx, sy, z_bot - 0.004), 0.0025, 0.008, steel, 16)
        out.append(PL)
    return out


def add_cover(A, spec):
    """Recessed steel cover (Ø76 x 8): inner disc + outer sectors with two open slots for the screw heads; paper label at
    a hidden spot; declared clamp (fixed joint to the world) while the screws are tight."""
    st = A.stage; cv = spec["cover"]; cx, cy = spec["housing"]["center_xy"]; yaw = cv["yaw_deg"]
    zc = cv["seat_z"] + COVER_T / 2 + 0.0001
    PC = PARTS["cover"]
    S._rigid(A, PC, (cx, cy, zc), yaw, cv["mass"])
    PhysxSchema.PhysxRigidBodyAPI(st.GetPrimAtPath(PC)).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("cover_steel", cv["mu"], cv["mu"] - .05)
    steel = A.mat("CoverSteel", (.62, .64, .66), .28, 1.)
    h2 = COVER_T / 2; r_in = SCREW_R - HEAD_R - 0.0012
    disc = A.hull(PC + "/Col/Core", [[x, y, z] for x, y in _poly(r_in, 48) for z in (-h2, h2)], steel)
    A.make_collider(disc, pm, .0002)
    sh = cv["slot_half_deg"]
    for nm, (a0, a1) in (("E", (-90.0 + sh, 90.0 - sh)), ("W", (90.0 + sh, 270.0 - sh))):
        arc = [[COVER_R * math.cos(math.radians(a)), COVER_R * math.sin(math.radians(a))] for a in np.linspace(a0, a1, 25)]
        h = A.hull(PC + f"/Col/{nm}", [[x, y, z] for x, y in arc + [[0.0, 0.0]] for z in (-h2, h2)], steel)
        A.make_collider(h, pm, .0002)
    lab = cv["label"]; lx, ly = lab["xy_local"]; sx_, sy_ = lab["size"]
    A.box(PC + "/Label", (lx, ly, h2 + 0.0001), (sx_, sy_, 0.0002), A.mat("LabelPaper", (.93, .92, .86), .9), .00005)
    A.make_collider(A.stage.GetPrimAtPath(PC + "/Label"), A.pmat("paper", .5, .45), .0002)
    for i, yy in enumerate((0.010, 0.005, 0.0, -0.005)):
        A.box(PC + f"/LabelText{i}", (lx, ly + yy, h2 + 0.00022), (sx_ * (0.7 if i else 0.8), 0.0016, 0.00002), A.mat("LabelInk", (.1, .1, .12), .8), .00001)
    A.box(PC + "/LabelTextRed", (lx, ly - 0.011, h2 + 0.00022), (sx_ * 0.6, 0.0035, 0.00002), A.mat("LabelInkRed", (.6, .06, .05), .8), .00001)
    cj = UsdPhysics.FixedJoint.Define(st, CLAMP)
    cj.CreateBody1Rel().SetTargets([PC])
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(yaw)).GetQuat()
    cj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(cx), float(cy), float(zc))); cj.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    cj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); cj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return {"cover": PC, "clamp": CLAMP}


def add_lights(A, spec):
    rects = [("HighBayA", (-0.2, 0.1, 2.9), (1.0, 1.0), 1500., 4700.), ("HighBayB", (1.0, 0.1, 2.9), (1.0, 1.0), 1500., 4700.),
             ("KeyFront", (1.8, -1.6, 2.0), (1.2, 0.9), 650., 5000.), ("RimBack", (-1.0, 0.8, 2.0), (0.8, 0.6), 350., 4200.)]
    return S.add_rect_lights(A, rects, (0.42, 0.0, 0.95), dome=(HDRI, 500., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Mech/Screw" in p: return "screw" + p.split("/Mech/Screw")[1][0]
    if "/Fixture/Vessel" in p: return "vessel"
    if "/Fixture/" in p: return "fixture"
    if "/Beaker" in p: return "beaker"
    if "/Bench/" in p: return "bench"
    return None


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _cstate(env):
    st = getattr(env, "_lid", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        heads = []
        for k in range(2):
            h = SingleRigidPrim(prim_path=ROOT + f"/Mech/Screw{k}/Head", name=f"lid_screw{k}"); h.initialize(); heads.append(h)
        y0 = [_yaw(np.asarray(h.get_world_pose()[1], float)) for h in heads]
        st = env._lid = {"heads": heads, "prev": y0, "acc": [0.0, 0.0], "max": [0.0, 0.0], "clamp": True, "clamp_path": CLAMP, "n_clamp": 0, "released_once": False}
    return st


def screw_angles(env):
    st = _cstate(env)
    for k, h in enumerate(st["heads"]):
        y = _yaw(np.asarray(h.get_world_pose()[1], float))
        st["acc"][k] += (y - st["prev"][k] + 180.0) % 360.0 - 180.0; st["prev"][k] = y
        st["max"][k] = max(st["max"][k], hand_sign(env.spec, k) * st["acc"][k])
    return [hand_sign(env.spec, k) * st["acc"][k] for k in range(2)]


def cover_seated(env, tol_mm=0.4, tol_deg=4.0):
    sp = env.spec; cv = sp["cover"]; c = env.part_state("cover")
    p = np.array(c["pos"]); q = c["quat_wxyz"]; hx, hy = sp["housing"]["center_xy"]
    lat = math.hypot(p[0] - hx, p[1] - hy) * 1000
    dz = (p[2] - COVER_T / 2 - cv["seat_z"]) * 1000
    w, x, y, z = q; tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))
    dyaw = (_yaw(q) - cv["yaw_deg"] + 180.0) % 360.0 - 180.0
    dyaw = min(abs(dyaw), abs(abs(dyaw) - 180.0))
    return bool(lat <= 1.0 and abs(dz) <= tol_mm and tilt < 1.0 and dyaw <= tol_deg), {"lat_mm": lat, "dz_mm": dz, "tilt_deg": tilt, "dyaw_deg": dyaw}




def extra_state(env):
    st = _cstate(env); acc = screw_angles(env)
    if st["clamp"] and all(a >= LOOSE_DEG for a in acc):
        UsdPhysics.Joint(env.stage.GetPrimAtPath(st["clamp_path"])).CreateJointEnabledAttr().Set(False)
        st["clamp"] = False; st["released_once"] = True
        env.event("cover_clamp_released", screws_deg=[round(a, 1) for a in acc], label="declared: both screws backed out (>= 2 turns)")
    elif (not st["clamp"]) and st["released_once"] and all(a <= TIGHT_DEG for a in acc):
        ok, d = cover_seated(env)
        if ok:
            c = env.part_state("cover"); st["n_clamp"] += 1
            path = CLAMP + f"_{st['n_clamp']}"
            cj = UsdPhysics.FixedJoint.Define(env.stage, path)
            cj.CreateBody1Rel().SetTargets([PARTS["cover"]])
            pp = c["pos"]; q = c["quat_wxyz"]
            cj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, pp))); cj.CreateLocalRot0Attr().Set(Gf.Quatf(float(q[0]), float(q[1]), float(q[2]), float(q[3])))
            cj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); cj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
            st["clamp"] = True; st["clamp_path"] = path
            env.event("cover_clamp_engaged", screws_deg=[round(a, 1) for a in acc], seat={k: round(vv, 3) for k, vv in d.items()},
                      label="declared: lid seated and both screws tightened to their seat")
    return {"screw_deg": [round(a, 2) for a in acc], "screw_raw_deg": [round(a, 2) for a in st["acc"]], "screw_max_deg": [round(a, 2) for a in st["max"]],
            "clamp": bool(st["clamp"]), "clamp_released_once": bool(st["released_once"])}


def _bar_where(sp, p):
    v = sp["vessel"]; b = sp["beaker"]
    if math.hypot(p[0] - v["center_xy"][0], p[1] - v["center_xy"][1]) < v["bore_d"] / 2 + 0.002 and p[2] < v["top_z"]:
        return "in the vessel bore"
    if math.hypot(p[0] - b["center_xy"][0], p[1] - b["center_xy"][1]) < b["inner_r"] and p[2] < b["floor_z"] + b["height"]:
        return "in the rinse beaker"
    return "out"


def hud(env):
    try:
        sp = env.spec; p = env.part_state("bar")["pos"]
        st = getattr(env, "_lid", None); a = [hand_sign(sp, k) * st["acc"][k] for k in range(2)] if st else [0.0, 0.0]
        hh = "/".join(h_[0].upper() for h_ in sp["screws"]["thread_hand"])
        return (f"Measured: screws {a[0]:+.0f}° / {a[1]:+.0f}° ({hh}-hand; out at ≥ 720°, tight within 30° of the seat) · lid clamp {'ON' if (st is None or st['clamp']) else 'released'} · "
                f"stir bar {_bar_where(sp, p)}")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; v = sp["vessel"]; b = sp["beaker"]; bs = env.part_state("bar"); bar = sp["bar"]
    return {"objects": {"cover": _cover_obs(env),
                        "bar": {"pos": np.round(bs["pos"], 5).tolist(), "quat_wxyz": np.round(bs["quat_wxyz"], 5).tolist(),
                                "size_m": {"length": round(bar["length"], 5), "diameter": bar["d"]}, "note": "PTFE magnetic stir bar (μ 0.1); pos = centre, local x = bar axis"}},
            "fixtures": {"vessel": {"bore_axis_xy": [round(x, 5) for x in v["center_xy"]], "bore_diameter_m": round(v["bore_d"], 5), "bore_depth_m": round(v["bore_depth"], 5),
                                    "bore_floor_z": round(v["floor_z"], 5), "top_z": round(v["top_z"], 5), "mouth_chamfer_m": v["mouth_chamfer"], "outer_diameter_m": v["od"],
                                    "note": "stainless digestion vessel with a PTFE-lined bore (do not scrape it: robot/tool contact force on the vessel is limited); the lid closes the bore"},
                         "rinse_beaker": {"center_xy": [round(x, 5) for x in b["center_xy"]], "inner_diameter_m": 2 * b["inner_r"], "floor_z": round(b["floor_z"], 5),
                                          "rim_z": round(b["floor_z"] + b["height"], 5)},
                         "cover_recess": {"diameter_m": 2 * RECESS_R, "seat_z": round(sp["cover"]["seat_z"], 5), "rim_top_z": round(sp["cover"]["top_z"], 5),
                                          "note": "the lid sits in a recess of the vessel's raised rim (0.3 mm side play), on the vessel top face round the bore mouth"},
                         "screws": _screw_obs(env),
                         "cover_clamp": ("engaged" if (getattr(env, "_lid", None) is None or env._lid["clamp"]) else "released"),
                         "bench_top_z": BENCH_Z, "robot_base_xyz": sp["robot_base"],
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def _screw_obs(env):
    sp = env.spec; sc = sp["screws"]; st = getattr(env, "_lid", None); heads = []
    for k in range(2):
        if st is not None:
            p, q = st["heads"][k].get_world_pose(); p = np.asarray(p, float); hy = _yaw(np.asarray(q, float))
        else:
            sx, sy = screw_xy(sp, k); p = np.array([sx, sy, sp["cover"]["top_z"] - 0.0005]); hy = sc["slot_yaw_deg"][k]
        heads.append({"head_top_center_xyz": np.round(p, 5).tolist(), "slot_yaw_deg": round(hy, 2), "head_diameter_m": 2 * HEAD_R,
                      "slot_width_m": SLOT_W, "slot_depth_m": SLOT_D, "turned_deg": round((st["acc"][k] if st else 0.0), 1),
                      "note": "turned_deg = head rotation since the start, counter-clockwise seen from above positive; the thread hand "
                              "(right: loosens counter-clockwise, left: clockwise) is not reported; turned the tightening way the screw is at its seat"})
    return heads


def _cover_obs(env):
    c = env.part_state("cover")
    return {"pos": np.round(c["pos"], 5).tolist(), "quat_wxyz": np.round(c["quat_wxyz"], 5).tolist(), "size_m": {"diameter": 2 * COVER_R, "thickness": COVER_T},
            "note": "pos = centre; local z up; two open slots for the screw heads along the cover's local +-y; a paper label is stuck on its top (position not reported)"}




def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 26, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a lab cell would have them; they do not follow the
    seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "vessel": ((0.68, -0.14, 1.24), (0.50, 0.06, 1.06), 38.0),
        "vessel_top": ((0.52, 0.05, 1.34), (0.50, 0.06, 1.09), 40.0),   # from above, onto the lid and into the bore
        "beaker": ((0.48, -0.38, 1.04), (0.34, -0.22, 0.89), 40.0),
    }
