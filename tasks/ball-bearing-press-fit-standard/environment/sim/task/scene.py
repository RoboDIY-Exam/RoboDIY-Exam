"""Scene module of the RoboDIY task ball-bearing-press-fit: a 6204 ball bearing lies flat in a parts-tray pocket and
has to be pressed into the bore of a housing bolted to a press fixture, until it sits on the bore shoulder.

Coordinates: metres, Z up, robot base on the assembly bench (top z = 0.86). The housing, the fixture and the tray are
static colliders; the bearing is the only workpiece.
Declared mechanism: the interference fit is modelled by FOUR spring-loaded shoes in a clearance bore (one fixed-base
articulation each, a radial prismatic joint with a spring drive), like a tolerance ring. The axial force needed to press
the bearing in is the shoes' friction, mu * sum of their normal forces; the preload is hidden per seed. PhysX rigid
bodies cannot hold a real interference fit stably (a rigid 0.1 mm seat drawer-locked a 0.3 deg tilted bearing 0.5 mm
short of the shoulder, measured), hence the shoes.
Brinelling is measured, not simulated: the axial component of every robot/tool contact impulse on the bearing at
r < 16 mm from its axis (the inner ring), normal and friction, is recorded in every trace row for tests/verify.py.
"""
import json
import math

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S
from robodiy_sim import paths

TASK_ID = "ball-bearing-press-fit"
TITLE = "Ball bearing press-fit · press the bearing into the housing bore · open-set tools, hidden press force"
GOAL = "Press the bearing into the housing bore."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "Tool change and 3D print = assumed black-box service · press fit = declared spring shoes in the bore · inner-ring load measured"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Press force and shoulder depth are hidden."

BENCH_Z = 0.86
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -1.05, 1.62), (0.33, 0.0, 0.98), 25.0)
PIP_OFF = (0.17, -0.19, 0.13)
PIP_FOCAL = 40.0

PARTS = {"bearing": ROOT + "/Bearing"}
SEALABLE = {"bearing": False}                 # shields + ring steps: no flat sealable patch for a vacuum lip
N_SHOE = 4
# the declared press-fit mechanism: four spring shoes, each a fixed-base articulation (FixToWorld) with a radial
# prismatic joint (Spring); no joint references the bearing
DECLARED_JOINTS = [ROOT + f"/Mech/Shoe{i}" for i in range(N_SHOE)]

HDRI = S.SKIES + "/Indoor/carpentry_shop_01_4k.hdr"
B_OD, B_ID, B_W, B_CH = 0.047, 0.020, 0.014, 0.0006
INNER_R = 0.016                               # contacts at r < 16 mm from the bearing axis load the inner ring
FRICTION_ANCHORS = True                       # pass friction impulses to on_contact (normal-only reports miss friction pushes)
PHYS_DT = 1.0 / 240.0
IK_SMOOTH = True                              # a 0.5 rad Lula null-space jump swung long finger tools into the bore (measured)
FAST_CONTACTS = True                          # the bearing resting in its pocket gives ~120 contact pairs per step


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: housing position, tray position, bearing yaw; hidden: the shoe preload (press
    force) and the shoulder depth."""
    rng = np.random.default_rng(4000 + int(seed))
    j = lambda s: float(rng.uniform(-s, s))
    hc = [0.50 + j(0.012), 0.06 + j(0.012)]
    shoulder_depth = float(rng.uniform(0.0140, 0.0152))
    h_top = BENCH_Z + 0.030 + 0.040
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, 0.0, BENCH_Z + 0.012],
        "clear_top_z": h_top + 0.04,
        "housing": {"center_xy": hc, "od": 0.090, "top_z": h_top, "bore_r": B_OD / 2 + 0.00025, "leadin_r": B_OD / 2 + 0.00025,
                    "mouth_chamfer": 0.0010, "bore_mu": 0.12, "shoulder_depth": shoulder_depth, "shoulder_z": h_top - shoulder_depth,
                    "through_r": 0.019, "fixture_top_z": BENCH_Z + 0.030},
        "shoes": {"n": N_SHOE, "angles_deg": [45.0 + 90.0 * k for k in range(N_SHOE)], "preload_N": float(rng.uniform(48.0, 64.0)),
                  "k_N_per_m": 20000.0, "protrusion": 0.00040, "lead_deg": 10.0, "width": 0.006, "thick": 0.003,
                  "z_top_below_mouth": 0.0050, "z_bottom_above_shoulder": 0.0012, "travel": 0.002, "mu": 0.30},
        "bearing": {"od": B_OD, "id": B_ID, "width": B_W, "mass": 0.11, "mu": 0.30,
                    "tray_xy": [0.34 + j(0.012), -0.20 + j(0.012)], "yaw_deg": j(30.0)},
        "tray": {"pocket_r": 0.0243, "pocket_depth": 0.0146, "top_z": BENCH_Z + 0.0266},   # bearing top 0.4 mm below the tray top
        "station": {"center_xy": [-0.02, 0.60], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "limits": {"inner_ring_axial_N": 40.0},
        "hidden": ["shoes.preload_N (press force)", "housing.shoulder_depth"],
    }


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.85], "z": [BENCH_Z, BENCH_Z + 0.70]}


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
    """Visual-only assembly area: painted brick wall, epoxy floor with walkway lines, pallet rack with totes, an arbor
    press on a stand, a drum. No collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("EpoxyGreen", (.30, .38, .34), .35, .05), .001, 2.0)
    try:
        wall = S.textured(A, "BrickWall", str(paths.ROBODOJO / "Material/material_0564/fineline_diff.jpg"), rough=0.9, uv=(2, 2),
                          tint=(.85, .82, .80))
    except Exception:
        wall = A.mat("BrickWallFlat", (.62, .40, .32), .9)
    X0 = -1.25
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), wall, .002, 1.0)
    A.box(P + "/SideWall", (0.4, 1.45, 1.6), (6.0, 0.12, 3.2), A.mat("WallGrey", (.70, .72, .74), .8), .002, 3.0)
    yl = A.mat("WalkLine", (.9, .75, .1), .5)
    A.box(P + "/LineA", (0.4, -0.75, 0.0006), (5.0, 0.06, 0.0012), yl, .0003)
    A.box(P + "/LineB", (1.05, 0.0, 0.0006), (0.06, 3.0, 0.0012), yl, .0003)
    blue = A.mat("PressBlue", (.08, .22, .45), .45, .3); steel = A.mat("PressSteel", (.6, .62, .64), .25, 1.)
    px, py = -0.75, -0.95
    A.box(P + "/ArborPress/Stand", (px, py, 0.40), (0.40, 0.40, 0.80), A.mat("StandGrey", (.35, .37, .39), .5, .3), .01)
    A.box(P + "/ArborPress/Base", (px, py, 0.84), (0.30, 0.22, 0.08), blue, .01)
    A.box(P + "/ArborPress/Column", (px - 0.10, py, 1.10), (0.10, 0.16, 0.45), blue, .01)
    A.box(P + "/ArborPress/Head", (px, py, 1.30), (0.30, 0.16, 0.12), blue, .01)
    A.prism(P + "/ArborPress/Ram", (px + 0.05, py, 1.12), 0.018, 0.30, steel, 24)
    A.prism(P + "/ArborPress/Handle", (px + 0.05, py - 0.20, 1.30), 0.010, 0.40, steel, 16, axis="Y")
    for name, asset, xy, yaw in [("Rack", "industrialsteelshelving_a08", (X0 + 0.35, 0.35), 90.0), ("ToteA", "tote_b02", (0.95, 0.95), 0.0),
                                 ("ToteB", "tote_b02", (1.30, 0.95), 0.0), ("Drum", "steeldrum_a03", (1.55, -0.95), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    lamp = A.mat("HighBay", (.95, .95, .95), .3, 0, emissive=(9., 8.6, 8.0))
    for x in (-0.2, 1.0):
        A.prism(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.0), 0.25, 0.04, lamp, 32)
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("EpoxyGreen", (.30, .38, .34), .35), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    met = S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG"
    top = S.textured(A, "BenchSteel", met + "_Color.jpg", met + "_Roughness.jpg", met + "_NormalGL.jpg", uv=(2, 2), tint=(.75, .77, .80))
    frame = A.mat("BenchOrange", (.80, .35, .06), .45, .2)
    x0, x1, y0, y1 = -0.30, 0.85, -0.48, 0.48
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2),
                  (0.06, 0.06, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Rail", ((x0 + x1) / 2, y1 - 0.04, 0.20), (x1 - x0 - 0.08, 0.05, 0.05), frame, .003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.25, .27, .30), stripe=(.95, .55, .05), cabinet=True)
    info["fixture"] = add_fixture(A, spec)
    info["tray"] = add_tray(A, spec)
    info["bearing"] = add_bearing(A, spec)
    return info


def add_fixture(A, spec):
    """Press fixture plate + bolted flanged housing (static) with the bore, mouth chamfer, shoulder and 4 spring shoes."""
    h = spec["housing"]; sh = spec["shoes"]; hx, hy = h["center_xy"]
    cast = A.mat("HousingGrey", (.45, .47, .50), .45, .35); machined = A.mat("Machined", (.70, .71, .73), .2, 1.)
    plate = A.mat("FixturePlate", (.12, .14, .16), .4, .6)
    pm = A.pmat("housing_steel", .30, .25)
    po = A.pmat("bore_oiled", h["bore_mu"], h["bore_mu"] - .02)      # the bore is lightly oiled before pressing (standard practice)
    A.box(ROOT + "/Fixture/Plate", (hx, hy, BENCH_Z + 0.015), (0.22, 0.22, 0.03), plate, .003)
    A.collider_box(ROOT + "/Fixture/PlateCol", (hx, hy, BENCH_Z + 0.015), (0.22, 0.22, 0.03), pm)
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.prism(ROOT + f"/Fixture/Bolt_{sx}_{sy}", (hx + sx * 0.085, hy + sy * 0.085, BENCH_Z + 0.033), 0.007, 0.006,
                    A.mat("BoltBlack", (.05, .05, .05), .35, .7), 6)
    P = ROOT + "/Fixture/Housing"; A.xform(P, (hx, hy, 0.0))
    z0 = h["fixture_top_z"]; zt = h["top_z"]; zs = h["shoulder_z"]; rb = h["bore_r"]; R = h["od"] / 2
    S.ring_colliders(A, P + "/Below", (0, 0), h["through_r"], R, z0, zs, pm, n=36, visual_mat=cast)
    ang_ok = lambda a: all(abs((a - s + 180.0) % 360.0 - 180.0) > 11.0 for s in sh["angles_deg"])
    za, zb = zs + sh["z_bottom_above_shoulder"], zt - h["mouth_chamfer"] - sh["z_top_below_mouth"]
    S.ring_colliders(A, P + "/BoreLow", (0, 0), rb, R, zs, za, po, n=36, visual_mat=cast)
    S.ring_colliders(A, P + "/BoreMid", (0, 0), rb, R, za, zb, po, n=36, skip=lambda a: not ang_ok(a), visual_mat=cast)
    # clearance bore (0.25 mm radial play) everywhere: the fit is made only by the four spring shoes (like a tolerance ring
    # in an oversize bore), so a slightly tilted bearing cannot drawer-lock between rigid walls; the top 5 mm above the
    # shoes is a plain lead-in
    rl = h["leadin_r"]
    S.ring_colliders(A, P + "/BoreHigh", (0, 0), rl, R, zb, zt - h["mouth_chamfer"], po, n=36, visual_mat=cast)
    S.cone_ring_colliders(A, P + "/Mouth", (0, 0), rl, rl + h["mouth_chamfer"], R, zt - h["mouth_chamfer"], zt, po, n=36, visual_mat=machined)
    for k in range(4):                                                          # flange bolt bosses (visual)
        a = math.radians(90 * k); A.prism(P + f"/Lug{k}", (0.050 * math.cos(a), 0.050 * math.sin(a), z0 + 0.006), 0.010, 0.012, cast, 20)
    A.box(P + "/Nameplate", (R + 0.0005, 0, z0 + 0.025), (0.001, 0.03, 0.012), A.mat("PlateAlu", (.78, .78, .76), .35, .8), .0003)
    # spring shoes: one fixed-base articulation each, radial prismatic joint (declared: DECLARED_JOINTS, card.md, video footer)
    out = {"housing": P, "shoes": []}
    for i, ad in enumerate(sh["angles_deg"]):
        a = math.radians(ad); ur = np.array([math.cos(a), math.sin(a), 0.0])
        zc = (za + zb) / 2; hh = (zb - za) / 2 - 0.0003
        base_pos = (hx + 0.036 * ur[0], hy + 0.036 * ur[1], zc)
        rr = rb - sh["protrusion"] + sh["thick"] / 2
        link_pos = (hx + rr * ur[0], hy + rr * ur[1], zc)
        base = _fixed_base_articulation(A, ROOT + f"/Mech/Shoe{i}", base_pos)
        PL = ROOT + f"/Mech/Shoe{i}/Link"
        S._rigid(A, PL, link_pos, ad, 0.01)
        # shoe face (-x, toward the bore axis) with a 10 degree lead-in taper at its top
        t2, w2, pz = sh["thick"] / 2, sh["width"] / 2, sh["protrusion"]; lz = pz / math.tan(math.radians(sh["lead_deg"])) + 0.0002
        pts = [[x, y, z] for x in (t2,) for y in (-w2, w2) for z in (-hh, hh)] + [[-t2, y, -hh] for y in (-w2, w2)] + \
              [[-t2, y, hh - lz] for y in (-w2, w2)] + [[-t2 + pz + 0.0001, y, hh] for y in (-w2, w2)]
        bar = A.hull(PL + "/Face", pts, A.mat("ShoeBronze", (.62, .45, .22), .3, 1.))
        A.make_collider(bar, A.pmat("shoe", sh["mu"], sh["mu"] - .05), .0003)
        _radial_spring(A, ROOT + f"/Mech/Shoe{i}/Spring", base, PL, base_pos, link_pos, ad, sh["travel"], sh["preload_N"], sh["k_N_per_m"])
        out["shoes"].append(PL)
    return out


def add_tray(A, spec):
    """Blue parts tray (static) with a round pocket (0.8 mm side gap) that holds the bearing 0.4 mm below its top face
    (no access to its OD: with 2 mm proud the stock fingers gripped the exposed rim and lifted it, measured)."""
    b = spec["bearing"]; t = spec["tray"]; tx, ty = b["tray_xy"]
    blue = A.mat("TrayBlue", (.10, .30, .62), .45, .1); pm = A.pmat("tray", .45, .40)
    P = ROOT + "/PartsTray"; A.xform(P, (tx, ty, 0.0))
    zt = t["top_z"]; zf = zt - t["pocket_depth"]
    A.box(P + "/Base", (0, 0, (BENCH_Z + zf) / 2), (0.16, 0.12, zf - BENCH_Z), blue, .003)
    A.collider_box(P + "/BaseCol", (0, 0, (BENCH_Z + zf) / 2), (0.16, 0.12, zf - BENCH_Z), pm)
    S.ring_colliders(A, P + "/Pocket", (0, 0), t["pocket_r"], 0.035, zf, zt, pm, n=36, visual_mat=blue)
    for sx in (-1, 1):
        A.box(P + f"/Side{sx}", (sx * 0.0575, 0, (zf + zt) / 2), (0.045, 0.12, zt - zf), blue, .002)
        A.collider_box(P + f"/Side{sx}Col", (sx * 0.0575, 0, (zf + zt) / 2), (0.045, 0.12, zt - zf), pm)
    for sy in (-1, 1):
        A.box(P + f"/End{sy}", (0, sy * 0.0475, (zf + zt) / 2), (0.07, 0.025, zt - zf), blue, .002)
        A.collider_box(P + f"/End{sy}Col", (0, sy * 0.0475, (zf + zt) / 2), (0.07, 0.025, zt - zf), pm)
    A.box(P + "/Label", (0, -0.0605, zt - 0.006), (0.05, 0.001, 0.008), A.mat("LabelWhite", (.9, .9, .88), .6), .0002)
    return {"tray": P, "pocket_floor_z": zf}


def add_bearing(A, spec):
    """6204 ball bearing as ONE rigid body (rings and balls do not move relative to each other in this task): collision =
    48 convex annulus segments (OD 47, ID 20, 14 wide, chamfered edges); visual = outer ring, inner ring, shields."""
    b = spec["bearing"]; t = spec["tray"]; tx, ty = b["tray_xy"]
    zf = t["top_z"] - t["pocket_depth"]
    PB = PARTS["bearing"]
    S._rigid(A, PB, (tx, ty, zf + B_W / 2 + 0.0002), b["yaw_deg"], b["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PB)).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("bearing", b["mu"], b["mu"] - .05)
    n = 48; half = math.pi / n; ro, ri, hw, c = 0.02352, B_ID / 2, B_W / 2, B_CH     # outer corners 23.52 mm -> flats 23.47 mm
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            cs, sn = math.cos(a + da), math.sin(a + da)
            for rr, zz in ((ri / math.cos(half) + c, -hw), (ri / math.cos(half), -hw + c), (ri / math.cos(half), hw - c), (ri / math.cos(half) + c, hw),
                           (ro - c, -hw), (ro, -hw + c), (ro, hw - c), (ro - c, hw)):
                pts.append([rr * cs, rr * sn, zz])
        h = A.hull(PB + f"/Col/Seg{k:02d}", pts, None); A.make_collider(h, pm, .0004); UsdGeom.Imageable(h).MakeInvisible()
    ring = A.mat("BearingSteel", (.78, .79, .81), .15, 1.); shield = A.mat("Shield", (.12, .12, .13), .35, .4); red = A.mat("SealRed", (.55, .08, .06), .5)

    def tube(path, r0, r1, z0, z1, mat, nn=64):
        pts, faces = [], []
        for kk in range(nn):
            a0, a1 = 2 * math.pi * kk / nn, 2 * math.pi * (kk + 1) / nn
            q = [[r1 * math.cos(a0), r1 * math.sin(a0), z0], [r1 * math.cos(a1), r1 * math.sin(a1), z0], [r1 * math.cos(a1), r1 * math.sin(a1), z1], [r1 * math.cos(a0), r1 * math.sin(a0), z1]]
            i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
            q = [[r0 * math.cos(a1), r0 * math.sin(a1), z0], [r0 * math.cos(a0), r0 * math.sin(a0), z0], [r0 * math.cos(a0), r0 * math.sin(a0), z1], [r0 * math.cos(a1), r0 * math.sin(a1), z1]]
            i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
            for zz, sgn in ((z1, 1), (z0, -1)):
                q = [[r0 * math.cos(a0), r0 * math.sin(a0), zz], [r1 * math.cos(a0), r1 * math.sin(a0), zz], [r1 * math.cos(a1), r1 * math.sin(a1), zz], [r0 * math.cos(a1), r0 * math.sin(a1), zz]]
                if sgn < 0:
                    q = q[::-1]
                i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
        return A.mesh(path, pts, faces, mat)
    tube(PB + "/OuterRing", 0.0200, ro, -hw, hw, ring)
    tube(PB + "/InnerRing", ri, 0.0136, -hw, hw, ring)
    tube(PB + "/ShieldTop", 0.0136, 0.0200, hw - 0.0012, hw - 0.0008, shield)
    tube(PB + "/ShieldBot", 0.0136, 0.0200, -hw + 0.0008, -hw + 0.0012, shield)
    tube(PB + "/Marking", 0.0170, 0.0176, hw - 0.0007, hw - 0.0006, red, 48)
    return {"bearing": PB}


def add_lights(A, spec):
    rects = [("HighBayA", (-0.2, 0.1, 2.9), (1.0, 1.0), 1500., 4700.), ("HighBayB", (1.0, 0.1, 2.9), (1.0, 1.0), 1500., 4700.),
             ("KeyFront", (1.8, -1.6, 2.0), (1.2, 0.9), 650., 5000.), ("RimBack", (-1.0, 0.8, 2.0), (0.8, 0.6), 350., 4200.)]
    return S.add_rect_lights(A, rects, (0.42, 0.0, 0.95), dome=(HDRI, 500., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Fixture/Housing" in p or "/Mech/Shoe" in p:
        return "housing"
    if "/Fixture/" in p:
        return "fixture"
    if "/PartsTray" in p:
        return "tray"
    if "/Bench/" in p:
        return "bench"
    return None


def _flush(env):
    st = getattr(env, "_bp_acc", None)
    if st is not None and st["k"] is not None:
        env._bp_inner = max(getattr(env, "_bp_inner", 0.0), st["fz"] / PHYS_DT)
        env._bp_fric = max(getattr(env, "_bp_fric", 0.0), st["ff"] / PHYS_DT)
        env._bp_imp = getattr(env, "_bp_imp", 0.0) + st["fz"]
        st.update(k=None, fz=0.0, ff=0.0)


def on_contact_wants(n0, n1):
    return "bearing" in (n0, n1) and (n0.startswith("tool:") or n1.startswith("tool:") or n0.startswith("robot:") or n1.startswith("robot:"))


def on_contact(env, n0, n1, points, friction=()):
    """Inner-ring axial load: z-components of the robot/tool contact impulses on the bearing at r < 16 mm from its axis,
    normal AND friction impulses (a tool that pushes the bearing through its bore by friction loads the balls as well),
    summed over all contact pairs of one physics step."""
    if not on_contact_wants(n0, n1):
        return
    k = env.world.current_time_step_index
    st = getattr(env, "_bp_acc", None)
    if st is None:
        st = env._bp_acc = {"k": None, "fz": 0.0, "ff": 0.0, "c": None}
    if st["k"] != k:
        _flush(env); st["k"] = k; st["c"] = np.asarray(env.part_state("bearing")["pos"], float)
    c = st["c"]
    inner = lambda pos: math.hypot(pos[0] - c[0], pos[1] - c[1]) < INNER_R
    zn = sum(float(imp[2]) for pos, imp in points if inner(pos))
    zf = sum(float(imp[2]) for pos, imp in friction if inner(pos))
    st["fz"] += abs(zn) + abs(zf); st["ff"] += abs(zf)


def extra_state(env):
    """Recorded in every trace row (30 Hz): the largest per-step inner-ring axial force since the last row (N), its
    friction part (N), and the inner-ring axial impulse summed since the last row (N s)."""
    _flush(env)
    v, f, j = getattr(env, "_bp_inner", 0.0), getattr(env, "_bp_fric", 0.0), getattr(env, "_bp_imp", 0.0)
    env._bp_inner = 0.0; env._bp_fric = 0.0; env._bp_imp = 0.0
    return {"inner_ring_axial_N": round(v, 3), "inner_ring_friction_axial_N": round(f, 3), "inner_ring_axial_impulse_Ns": round(j, 5)}


def hud(env):
    try:
        sp = env.spec; b = env.part_state("bearing")
        bot = b["pos"][2] - B_W / 2
        return f"Measured: bearing {1000 * (bot - sp['housing']['shoulder_z']):+.1f} mm above the bore shoulder (seated = 0 ± 0.3)"
    except Exception:
        return ""


def privileged_observation(env):
    """What observe() adds in the privileged mode: exact poses and sizes; never the press force or the shoulder depth."""
    sp = env.spec; h = sp["housing"]; st = env.part_state("bearing")
    return {"objects": {"bearing": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                                    "size_m": {"outer_diameter": B_OD, "bore_diameter": B_ID, "width": B_W},
                                    "note": "pos = centre; local z = bearing axis; 6204 deep-groove ball bearing (outer ring OD 47 / ID 40, inner ring OD 27 / ID 20, steel shields between them)"}},
            "fixtures": {"housing": {"bore_axis_xy": [round(v, 5) for v in h["center_xy"]], "bore_diameter_m": round(2 * h["bore_r"], 5), "top_z": round(h["top_z"], 5),
                                     "mouth_chamfer_m": h["mouth_chamfer"], "outer_diameter_m": h["od"],
                                     "note": "clearance bore (bore_diameter_m); the press fit is made by four spring shoes protruding 0.4 mm from the bore wall from 6 mm below the top face down to 1.2 mm above the shoulder (a plain lead-in above them); the bearing seats on a shoulder 14.0-15.2 mm below the top face (exact depth not reported); the hole below the shoulder is 38 mm"},
                         "parts_tray": {"pocket_center_xy": [round(v, 5) for v in sp["bearing"]["tray_xy"]], "pocket_diameter_m": 2 * sp["tray"]["pocket_r"],
                                        "pocket_depth_m": sp["tray"]["pocket_depth"], "top_z": sp["tray"]["top_z"]},
                         "bench_top_z": BENCH_Z, "robot_base_xyz": sp["robot_base"],
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a real cell would have them; they do not follow
    the seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "housing": ((0.64, -0.10, 1.07), (0.50, 0.06, 0.92), 28.0),
        "tray": ((0.46, -0.34, 1.01), (0.34, -0.20, 0.88), 28.0),
    }
