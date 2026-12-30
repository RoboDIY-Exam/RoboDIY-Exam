"""Scene module of the RoboDIY Exam task press-bearing-into-covered-housing: take the cover off a bearing housing, press
a new 6204 ball bearing into the housing bore, then put the cover back and screw it down.

The housing (the press fixture of ball-bearing-press-fit, with a raised rim) is closed by a recessed steel cover (Ø 76 x
8 mm, flush, no grip edge, a paper label at a hidden spot) held by two hollow captive screws with recessed drive flanks. Their slot depths and thread hands vary. The bearing lies flat in a close-fitting tray pocket, its top face just below the tray top.
Coordinates: metres, Z up, robot base on the assembly bench (top z = 0.86). The housing, the fixture and the tray are
static colliders; the bearing and the cover are the dynamic parts.
Declared mechanisms (true force limits via articulation drives):
  * press fit: four spring-loaded shoes in a clearance bore (fixed-base articulations, radial prismatic joints with
    spring drives): the axial force to press the bearing in is the shoes' friction (hidden preload per seed);
  * screws: links of fixed-base articulations, a revolute joint with a Coulomb friction torque and a one-sided stop at
    the seat; each screw's thread hand is hidden;
  * cover clamp: a fixed joint cover <-> world, released when both screws have been loosened >= 720 deg and re-created
    when the cover is seated again and both screws are back within 30 deg of their seat.
Brinelling is measured from normal and friction loads within the inner ring, along the bearing axis.
Direct loads and loads transmitted through a driven cover count.
"""
import math

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)
from robodiy_sim import paths

TASK_ID = "press-bearing-into-covered-housing"
TITLE = "Bearing housing service: cover off, bearing in, cover on"
GOAL = ("Take the cover off the bearing housing, press the new bearing into the housing bore, then put the cover back and "
        "screw it down.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
FOOTER = ("Tool change and 3D print = assumed black-box service · press fit = declared spring shoes · screws = declared joints "
          "(friction torque, seat stop) · cover clamp = declared · part damage measured from travel and contact loads")
INTRO_LINE = "Service the covered bearing housing. The screw drives, threads and bearing fit vary between assemblies."
BENCH_Z = 0.86

Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -1.05, 1.62), (0.33, 0.0, 0.98), 25.0)
PIP_OFF = (0.17, -0.19, 0.13)
PIP_FOCAL = 40.0
PARTS = {"bearing": ROOT + "/Bearing", "cover": ROOT + "/Cover"}
SEALABLE = {"bearing": False, "cover": True}         # shields + ring steps: no flat sealable patch for a vacuum lip
CLAMP = ROOT + "/Mech/CoverClamp"
DECLARED_JOINTS = [ROOT + "/Mech/CoverClamp", ROOT + "/Mech/Screw", ROOT + "/Mech/Shoe"]
# ---- the cover and its screws
HOUSING_OD = 0.100
COVER_R, COVER_T = 0.038, 0.008
RECESS_R = 0.0383
SCREW_R = 0.0315
SLOT_HALF_DEG = 14.0
HEAD_R, HEAD_H = 0.0050, 0.005
SCREW_MASS, SCREW_INERTIA = 0.05, 5e-6
SLOT_W, SLOT_CH = 0.0020, 0.0003
LABEL_SPOTS = {"centre": (0.0, 0.0), "east": (0.021, 0.0), "west": (-0.021, 0.0)}
LABEL_SIZE = (0.012, 0.034)
LOOSE_DEG, TIGHT_DEG = 720.0, 30.0
HDRI = S.SKIES + "/Indoor/carpentry_shop_01_4k.hdr"
B_OD, B_ID, B_W, B_CH = 0.047, 0.020, 0.014, 0.0006
INNER_R = 0.016                       # contacts at r < 16 mm from the bearing axis load the inner ring
FRICTION_ANCHORS = True               # the env passes friction impulses to on_contact (normal-only reports miss friction pushes)
PHYS_DT = 1.0 / 240.0
IK_SMOOTH = True                      # a 0.5 rad Lula null-space jump swung the expander prongs into the bearing bore (measured)
FAST_CONTACTS = True                  # the bearing resting in its pocket gives ~120 contact pairs per step
N_SHOE = 4


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: housing and tray positions, bearing yaw, cover yaw, screw slot angles; hidden: the
    shoe preload (press force), the shoulder depth, the label spot, screw torque, and each screw's slot depth and thread hand."""
    rng = np.random.default_rng(4000 + int(seed))
    j = lambda s: float(rng.uniform(-s, s))
    hc = [0.50 + j(0.012), 0.06 + j(0.012)]
    shoulder_depth = float(rng.uniform(0.0140, 0.0152))
    h_top = BENCH_Z + 0.030 + 0.040
    spec = {
        "task": TASK_ID, "seed": int(seed),
        "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, 0.0, BENCH_Z + 0.012], "clear_top_z": h_top + 0.04,
        "housing": {"center_xy": hc, "od": HOUSING_OD, "top_z": h_top, "bore_r": B_OD / 2 + 0.00025, "leadin_r": B_OD / 2 + 0.0006, "mouth_chamfer": 0.0010, "bore_mu": 0.12,
                    "shoulder_depth": shoulder_depth, "shoulder_z": h_top - shoulder_depth, "through_r": 0.019, "fixture_top_z": BENCH_Z + 0.030},
        "shoes": {"n": N_SHOE, "angles_deg": [45.0 + 90.0 * k for k in range(N_SHOE)], "preload_N": float(rng.uniform(48.0, 64.0)),
                  "k_N_per_m": 20000.0, "protrusion": 0.00040, "lead_deg": 10.0, "width": 0.006, "thick": 0.003, "z_top_below_mouth": 0.0050,
                  "z_bottom_above_shoulder": 0.0012, "travel": 0.002, "mu": 0.30},
        "bearing": {"od": B_OD, "id": B_ID, "width": B_W, "mass": 0.11, "mu": 0.30,
                    "tray_xy": [0.34 + j(0.012), -0.20 + j(0.012)], "yaw_deg": j(30.0)},
        "tray": {"pocket_r": 0.0243, "pocket_depth": 0.0146, "top_z": BENCH_Z + 0.0266},   # bearing top 0.4 mm below the tray top: no access to its OD
        "station": {"center_xy": [-0.02, 0.60], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "limits": {"inner_ring_axial_N": 40.0},
        "hidden": ["shoes.preload_N (press force)", "housing.shoulder_depth"],
    }
    # ---- the cover and its screws (a separate rng)
    cr = np.random.default_rng(30000 + int(seed))
    lab = ["centre", "east", "west"][int(cr.integers(0, 3))]
    spec["cover"] = {"r": COVER_R, "t": COVER_T, "recess_r": RECESS_R, "seat_z": h_top, "top_z": h_top + COVER_T, "yaw_deg": float(cr.uniform(-15.0, 15.0)),
                     "slot_half_deg": SLOT_HALF_DEG, "mass": 0.30, "mu": 0.35, "label": {"spot": lab, "xy_local": list(LABEL_SPOTS[lab]), "size": list(LABEL_SIZE)}}
    spec["screws"] = {"r": SCREW_R, "angles_deg": [90.0, 270.0], "head_r": HEAD_R, "head_h": HEAD_H, "slot_width": SLOT_W,
                      "slot_yaw_deg": [float(cr.uniform(-90, 90)), float(cr.uniform(-90, 90))], "friction_torque_Nm": float(cr.uniform(0.35, 0.60)),
                      "loosen_deg": LOOSE_DEG, "tight_deg": TIGHT_DEG,
                      "thread_hand": ["left" if cr.random() < 0.5 else "right" for _ in range(2)]}
    spec["housing"]["quill_deg"] = int(cr.choice([-90, -45, 0, 45]))
    spec["bearing"]["backing_deg"] = int(cr.choice([-90, -45, 0, 45]))
    spec["bearing"]["oil_relief_deg"] = int(cr.choice([-90, -45, 0, 45]))
    # Individually recessed drives on hollow captive fasteners. The dust cap
    # covers the wider opening above the parallel steel drive flanks.
    spec["screws"]["floor_depths"] = cr.uniform(.0020, .00435, 2).tolist()
    spec["hidden"].append("screws.floor_depths")
    spec["hidden"].extend(["housing.quill_deg", "bearing.backing_deg", "bearing.oil_relief_deg"])
    spec["clear_top_z"] = h_top + COVER_T + 0.05
    spec["hidden"] = spec["hidden"] + ["cover.label.spot", "screws.thread_hand", "screws.friction_torque_Nm"]
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.85], "z": [BENCH_Z, BENCH_Z + 0.70]}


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
    """Visual-only assembly area: painted brick wall, epoxy floor with walkway lines, pallet rack with totes, an arbor
    press on a stand, a parts cart. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("EpoxyGreen", (.30, .38, .34), .35, .05), .001, 2.0)
    brick_c = str(paths.ROBODOJO / "Material/material_0564/fineline_diff.jpg")
    try:
        wall = S.textured(A, "BrickWall", brick_c, rough=0.9, uv=(2, 2), tint=(.85, .82, .80))
    except Exception:
        wall = A.mat("BrickWallFlat", (.62, .40, .32), .9)
    X0 = -1.25
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), wall, .002, 1.0)
    A.box(P + "/SideWall", (0.4, 1.45, 1.6), (6.0, 0.12, 3.2), A.mat("WallGrey", (.70, .72, .74), .8), .002, 3.0)
    yl = A.mat("WalkLine", (.9, .75, .1), .5)
    A.box(P + "/LineA", (0.4, -0.75, 0.0006), (5.0, 0.06, 0.0012), yl, .0003)
    A.box(P + "/LineB", (1.05, 0.0, 0.0006), (0.06, 3.0, 0.0012), yl, .0003)
    # arbor press on a stand (visual): frame, ram, handle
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
    top = S.textured(A, "BenchSteel", S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG_Color.jpg", S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG_Roughness.jpg",
                     S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG_NormalGL.jpg", uv=(2, 2), tint=(.75, .77, .80))
    frame = A.mat("BenchOrange", (.80, .35, .06), .45, .2)
    x0, x1, y0, y1 = -0.30, 0.85, -0.48, 0.48
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2), (0.06, 0.06, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Rail", ((x0 + x1) / 2, y1 - 0.04, 0.20), (x1 - x0 - 0.08, 0.05, 0.05), frame, .003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.25, .27, .30), stripe=(.95, .55, .05), cabinet=True)
    info["fixture"] = add_fixture(A, spec)
    info["tray"] = add_tray(A, spec)
    info["bearing"] = add_bearing(A, spec)
    info["screws"] = add_screws(A, spec)
    info["cover"] = add_cover(A, spec)
    return info


def add_fixture(A, spec):
    """Press fixture plate + bolted flanged housing (static) with the bore, mouth chamfer, shoulder and 4 spring shoes."""
    st = A.stage; h = spec["housing"]; sh = spec["shoes"]; hx, hy = h["center_xy"]
    cast = A.mat("HousingGrey", (.45, .47, .50), .45, .35); machined = A.mat("Machined", (.70, .71, .73), .2, 1.)
    plate = A.mat("FixturePlate", (.12, .14, .16), .4, .6)
    pm = A.pmat("housing_steel", .30, .25)
    po = A.pmat("bore_oiled", h_mu := spec["housing"]["bore_mu"], h_mu - .02)     # seat bore lightly oiled before pressing (standard practice)
    A.box(ROOT + "/Fixture/Plate", (hx, hy, BENCH_Z + 0.015), (0.22, 0.22, 0.03), plate, .003)
    A.collider_box(ROOT + "/Fixture/PlateCol", (hx, hy, BENCH_Z + 0.015), (0.22, 0.22, 0.03), pm)
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.prism(ROOT + f"/Fixture/Bolt_{sx}_{sy}", (hx + sx * 0.085, hy + sy * 0.085, BENCH_Z + 0.033), 0.007, 0.006, A.mat("BoltBlack", (.05, .05, .05), .35, .7), 6)
    P = ROOT + "/Fixture/Housing"; A.xform(P, (hx, hy, 0.0))
    z0 = h["fixture_top_z"]; zt = h["top_z"]; zs = h["shoulder_z"]; rb = h["bore_r"]; R = h["od"] / 2
    # flange + body visual (outer surfaces) and colliders as ring segments
    # Give the exposed washer its own contact body. The three rings tile the
    # original lower housing, with the same contact plane and polygon facets.
    washer_base = zs - .0006
    S.ring_colliders(A, P + "/Below", (0, 0), h["through_r"], R, z0, washer_base, pm, n=36, visual_mat=cast)
    S.ring_colliders(A, P + "/ShoulderBody", (0, 0), rb, R, washer_base, zs, pm, n=36, visual_mat=cast)
    S.ring_colliders(A, P + "/WasherFace", (0, 0), h["through_r"], rb / math.cos(math.pi / 36),
                     washer_base, zs, pm, n=36)
    # The visible spring-steel face lies on the washer collider.
    points = [[r * math.cos(a), r * math.sin(a), zs+.000015]
              for a in np.arange(36)*math.tau/36 for r in (h["through_r"], rb)]
    faces = [[2*i, 2*i+1, (2*i+3)%72, (2*i+2)%72] for i in range(36)]
    A.mesh(P + "/ThrustWasher", points, faces, A.mat("SpringSteel", (.35,.40,.48), .30,.8))
    # The crushable end of an oil transfer tube projects into a relief in the race.
    a = math.radians(h["quill_deg"])
    qx, qy = 0.0211 * math.cos(a), 0.0211 * math.sin(a)
    brass = A.mat("OilTube", (.85, .54, .12), .35, .65)
    tube = A.prism(P + "/OilQuill", (qx, qy, zs + .00175), .0011, .0035, brass, 16)
    A.make_collider(tube, po, .00015)
    A.prism(P + "/OilLumen", (qx, qy, zs + .00351), .0010, .00002, A.mat("Oil", (.04, .025, .01), .5), 16)
    ang_ok = lambda a: all(abs((a - s + 180.0) % 360.0 - 180.0) > 11.0 for s in sh["angles_deg"])
    za, zb = zs + sh["z_bottom_above_shoulder"], zt - h["mouth_chamfer"] - sh["z_top_below_mouth"]
    S.ring_colliders(A, P + "/BoreLow", (0, 0), rb, R, zs, za, po, n=36, visual_mat=cast)
    S.ring_colliders(A, P + "/BoreMid", (0, 0), rb, R, za, zb, po, n=36, skip=lambda a: not ang_ok(a), visual_mat=cast)
    # clearance bore (Ø 47.5, 0.25 mm radial play) everywhere: the fit is made only by the four spring shoes (like a tolerance
    # ring in an oversize bore), so a slightly tilted bearing cannot drawer-lock between rigid walls (it did in a 0.1 mm
    # rigid seat, measured); the top 5 mm above the shoes is a plain lead-in
    # the lead-in is a Ø 48.2 counterbore (0.6 mm radial play): in a 0.25 mm lead-in a bearing carried
    # ~2 deg tilted wedged between rigid walls on the mouth and cocked 8-22 deg when released; now it reaches the shoes
    rl = h["leadin_r"]
    S.ring_colliders(A, P + "/BoreHigh", (0, 0), rl, R, zb, zt - h["mouth_chamfer"], po, n=36, visual_mat=cast)
    S.cone_ring_colliders(A, P + "/Mouth", (0, 0), rl, rl + h["mouth_chamfer"], R, zt - h["mouth_chamfer"], zt, po, n=36, visual_mat=machined)
    # raised rim round the cover recess (the cover sits on the housing top face, flush with the rim top): wall + 0.8 mm
    # mouth chamfer, contact offset 0.15 mm for the 0.3 mm side play (without them, measured:
    #  the lowered cover touched the wall early, the cup's seal was lost and the cover dropped in 6 deg tilted)
    for h_ in S.ring_colliders(A, P + "/Rim", (0, 0), RECESS_R, R, zt, zt + COVER_T - 0.0008, pm, n=36, visual_mat=cast) + \
              S.cone_ring_colliders(A, P + "/RimMouth", (0, 0), RECESS_R, RECESS_R + 0.0008, R, zt + COVER_T - 0.0008, zt + COVER_T, pm, n=36, visual_mat=cast):
        PhysxSchema.PhysxCollisionAPI(h_ if isinstance(h_, Usd.Prim) else h_.GetPrim()).CreateContactOffsetAttr(0.00015)
    for k in range(4):                                                          # flange bolt bosses (visual)
        a = math.radians(90 * k + 45); A.prism(P + f"/Lug{k}", (0.056 * math.cos(a), 0.056 * math.sin(a), z0 + 0.006), 0.010, 0.012, cast, 20)
    A.box(P + "/Nameplate", (R + 0.0005, 0, z0 + 0.025), (0.001, 0.03, 0.012), A.mat("PlateAlu", (.78, .78, .76), .35, .8), .0003)
    # spring shoes: one fixed-base articulation each, radial prismatic joint
    out = {"housing": P, "shoes": []}
    for i, ad in enumerate(sh["angles_deg"]):
        a = math.radians(ad); ur = np.array([math.cos(a), math.sin(a), 0.0])
        zc = (za + zb) / 2; hh = (zb - za) / 2 - 0.0003
        base_pos = (hx + 0.036 * ur[0], hy + 0.036 * ur[1], zc)
        link_pos = (hx + (rb - sh["protrusion"] + sh["thick"] / 2) * ur[0], hy + (rb - sh["protrusion"] + sh["thick"] / 2) * ur[1], zc)
        base = _fixed_base_articulation(A, ROOT + f"/Mech/Shoe{i}", base_pos)
        PL = ROOT + f"/Mech/Shoe{i}/Link"
        S._rigid(A, PL, link_pos, ad, 0.01)
        # shoe face (-x, toward the bore axis) with a tapered lead-in at its top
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
    (no access to its OD: with 2 mm proud the stock fingers gripped the exposed rim and lifted it)."""
    b = spec["bearing"]; t = spec["tray"]; tx, ty = b["tray_xy"]
    blue = A.mat("TrayBlue", (.10, .30, .62), .45, .1); pm = A.pmat("tray", .45, .40)
    P = ROOT + "/PartsTray"; A.xform(P, (tx, ty, 0.0))
    zt = t["top_z"]; zf = zt - t["pocket_depth"]
    A.box(P + "/Base", (0, 0, (BENCH_Z + zf) / 2), (0.16, 0.12, zf - BENCH_Z), blue, .003); A.collider_box(P + "/BaseCol", (0, 0, (BENCH_Z + zf) / 2), (0.16, 0.12, zf - BENCH_Z), pm)
    S.ring_colliders(A, P + "/Pocket", (0, 0), t["pocket_r"], 0.035, zf, zt, pm, n=36, visual_mat=blue)
    for sx, w in ((-1, 0.045), (1, 0.045)):
        A.box(P + f"/Side{sx}", (sx * 0.0575, 0, (zf + zt) / 2), (w, 0.12, zt - zf), blue, .002); A.collider_box(P + f"/Side{sx}Col", (sx * 0.0575, 0, (zf + zt) / 2), (w, 0.12, zt - zf), pm)
    for sy in (-1, 1):
        A.box(P + f"/End{sy}", (0, sy * 0.0475, (zf + zt) / 2), (0.07, 0.025, zt - zf), blue, .002); A.collider_box(P + f"/End{sy}Col", (0, sy * 0.0475, (zf + zt) / 2), (0.07, 0.025, zt - zf), pm)
    A.box(P + "/Label", (0, -0.0605, zt - 0.006), (0.05, 0.001, 0.008), A.mat("LabelWhite", (.9, .9, .88), .6), .0002)
    return {"tray": P, "pocket_floor_z": zf}


def add_bearing(A, spec):
    """6204 ball bearing as ONE rigid body (rings + balls do not move relative to each other in this task): collision =
    48 convex annulus segments (OD 47, ID 20, 14 wide, chamfered edges); visual = outer ring, inner ring, shields."""
    b = spec["bearing"]; t = spec["tray"]; tx, ty = b["tray_xy"]
    zf = t["top_z"] - t["pocket_depth"]
    PB = PARTS["bearing"]
    S._rigid(A, PB, (tx, ty, zf + B_W / 2 + 0.0002), b["yaw_deg"], b["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PB)).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("bearing", b["mu"], b["mu"] - .05)
    # 48 segments; outer corners at 23.52 mm -> flats at 23.47 mm (nominal OD 47.0 mm)
    n = 48; half = math.pi / n; ro, ri, hw, c = 0.02352, B_ID / 2, B_W / 2, B_CH
    ring = A.mat("BearingSteel", (.78, .79, .81), .15, 1.)
    def backed(index):
        offset = (index - b["backing_deg"] / 7.5 + 12) % 24 - 12
        return abs(offset) <= 2

    def relief_depth(index):
        offset = (index - b["oil_relief_deg"] / 7.5 + 12) % 24 - 12
        if abs(offset) <= 2:
            return .0047
        if abs(offset) >= 10:
            return .0013
        return 0.0

    bronze = A.mat("BackedLand", (.60, .32, .12), .44, .6)
    for k in range(n):
        # Two opposed oil reliefs on both faces. Leave the central band full OD for the fit.
        depth = relief_depth(k)
        outer = .0193 if depth else ro
        a = 2 * math.pi * k / n; pts = []
        # The inset faces of the backing inserts can be felt from either side.
        inner_edge = .0168 if backed(k) else ri
        for da in (-half, half):
            cs, sn = math.cos(a + da), math.sin(a + da)
            for rr, zz in ((inner_edge / math.cos(half) + c, -hw), (inner_edge / math.cos(half), -hw + c), (inner_edge / math.cos(half), hw - c), (inner_edge / math.cos(half) + c, hw),
                           (outer - c, -hw), (outer, -hw + c), (outer, hw - c), (outer - c, hw)):
                pts.append([rr * cs, rr * sn, zz])
        h = A.hull(PB + f"/Col/Seg{k:02d}", pts, None); A.make_collider(h, pm, .0004); UsdGeom.Imageable(h).MakeInvisible()
        if backed(k):
            poly = [[r * math.cos(a + da), r * math.sin(a + da)] for r, da in
                    ((ri/math.cos(half), -half), (.0175, -half), (.0175, half), (ri/math.cos(half), half))]
            _polyprism(A, PB + f"/Col/Insert{k}", poly, -hw+.0018, hw-.0018, bronze, pm, .0002)
        if depth:
            poly = [[r * math.cos(a + da), r * math.sin(a + da)] for r, da in
                    ((outer - .0001, -half), (ro, -half), (ro, half), (outer - .0001, half))]
            _polyprism(A, PB + f"/Col/OilBand{k}", poly, -hw + depth, hw - depth, ring, pm, .0002)
    shield = A.mat("Shield", (.12, .12, .13), .35, .4); red = A.mat("SealRed", (.55, .08, .06), .5)
    def tube(path, r0, r1, z0, z1, mat, nn=64):
        pts, faces = [], []
        for kk in range(nn):
            if path.endswith("/InnerRing") and backed(kk):
                continue
            if path.endswith("/OuterRing") and relief_depth(kk):
                continue
            inner_radius = .0168 if path.endswith(("/ShieldTop", "/ShieldBot")) and backed(kk) else r0
            a0, a1 = 2 * math.pi * kk / nn, 2 * math.pi * (kk + 1) / nn
            if nn == 48:
                a0 -= half
                a1 -= half
            q = [[r1 * math.cos(a0), r1 * math.sin(a0), z0], [r1 * math.cos(a1), r1 * math.sin(a1), z0], [r1 * math.cos(a1), r1 * math.sin(a1), z1], [r1 * math.cos(a0), r1 * math.sin(a0), z1]]
            i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
            q = [[inner_radius * math.cos(a1), inner_radius * math.sin(a1), z0], [inner_radius * math.cos(a0), inner_radius * math.sin(a0), z0], [inner_radius * math.cos(a0), inner_radius * math.sin(a0), z1], [inner_radius * math.cos(a1), inner_radius * math.sin(a1), z1]]
            i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
            for zz, sgn in ((z1, 1), (z0, -1)):
                q = [[inner_radius * math.cos(a0), inner_radius * math.sin(a0), zz], [r1 * math.cos(a0), r1 * math.sin(a0), zz], [r1 * math.cos(a1), r1 * math.sin(a1), zz], [inner_radius * math.cos(a1), inner_radius * math.sin(a1), zz]]
                if sgn < 0: q = q[::-1]
                i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
        return A.mesh(path, pts, faces, mat)
    tube(PB + "/OuterRing", 0.0200, ro, -hw, hw, ring, 48)
    tube(PB + "/InnerRing", ri, 0.0136, -hw, hw, ring, 48)
    tube(PB + "/ShieldTop", 0.0136, 0.0200, hw - 0.0012, hw - 0.0008, shield, 48)
    tube(PB + "/ShieldBot", 0.0136, 0.0200, -hw + 0.0008, -hw + 0.0012, shield, 48)
    tube(PB + "/Marking", 0.0170, 0.0176, hw - 0.0007, hw - 0.0006, red, 48)
    return {"bearing": PB}


# ------------------------------------------------------------------------------------------------ the cover and its screws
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
        depth = sc["floor_depths"][k]
        cap_bottom = -depth + .0011
        cap = A.mat("StampedCap", (.47, .49, .50), .38, .65)
        seal = A.mat("SocketClosure", (.28, .23, .14), .44, .65)
        for side, suffix in ((-1, "M"), (1, "P")):
            def half_head(half_width):
                end = math.acos(half_width / HEAD_R)
                return [(side * HEAD_R * math.cos(a), HEAD_R * math.sin(a))
                        for a in np.linspace(-end, end, 17)]
            flank = half_head(SLOT_W / 2)
            pts = [[x, y, z] for x, y in flank for z in (-depth, cap_bottom - SLOT_CH)]
            pts += [[x, y, cap_bottom] for x, y in half_head(SLOT_W / 2 + SLOT_CH)]
            A.make_collider(A.hull(PL + "/Col/Flank" + suffix, pts, steel), pm, .00015)
            _polyprism(A, PL + "/Col/Cap" + suffix, half_head(.00205), cap_bottom, 0., cap, pm, .00015)
        _polyprism(A, PL + "/Col/Floor", _poly(HEAD_R, 32), -HEAD_H, -depth, seal, pm, .00015)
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
    if "/Fixture/Housing/WasherFace/" in p: return "thrust_shim"
    if "/OilQuill" in p: return "oil_quill"
    if "/Fixture/Housing" in p or "/Mech/Shoe" in p: return "housing"
    if "/Fixture/" in p: return "fixture"
    if "/PartsTray" in p: return "tray"
    if "/Bench/" in p: return "bench"
    return None


def _flush(env):
    st = getattr(env, "_brin", None)
    if st is not None and st["k"] is not None:
        env._brin_inner = max(getattr(env, "_brin_inner", 0.0), st["fz"] / PHYS_DT)
        env._brin_fric = max(getattr(env, "_brin_fric", 0.0), st["ff"] / PHYS_DT)
        env._brin_imp = getattr(env, "_brin_imp", 0.0) + st["fz"]
        st.update(k=None, fz=0.0, ff=0.0)


def _of_robot(n):
    return n.startswith("tool:") or n.startswith("robot:")


def on_contact_wants(n0, n1):
    robot = _of_robot(n0) or _of_robot(n1)
    return (robot and (n0.startswith("screw") or n1.startswith("screw"))) or (
        "bearing" in (n0, n1) and (robot or "cover" in (n0, n1)))


def _cover_touched(env):
    """Use the completed row's net pair force, including contacts reported after the bearing."""
    return any("cover" in k.split("|") and any(map(_of_robot, k.split("|")))
               and np.linalg.norm(v["net"]) / 8 >= 0.5 for k, v in env.contact_tick.items())


def _bearing_impulses(data, start, count, sign):
    """Signed, nonzero impulses. Most proximity contacts carry no load."""
    loads = []
    for i in range(start, start + count):
        point = data[i]
        force = point.impulse
        if force[0] or force[1] or force[2]:
            p = point.position
            loads.append(((p[0], p[1], p[2]), np.array([sign*force[0], sign*force[1], sign*force[2]])))
    return loads


def on_contact(env, n0, n1, points, friction=()):
    """Read each relevant shape pair once, in its original PhysX body order."""
    tick = env.world.current_time_step_index
    if getattr(env, "_contact_load_tick", None) == tick:
        return
    # The released cover can remain within the contact offset of the bearing.
    # A zero-impulse callback contributes nothing. A loaded callback later in
    # this step still reads the complete report, including all other pairs.
    if not any(any(impulse) for entries in (points, friction) for _, impulse in entries):
        return
    env._contact_load_tick = tick
    if not hasattr(env, "_screw_pivots"):
        env._screw_pivots = [screw_xy(env.spec, k) for k in range(2)]
        env._screw_impulse = [0.0, 0.0]
        env._load_bodies = {}
        env._cap_impulse = [0., 0.]
        env._floor_impulse = [0., 0.]
    # The hook's names are sorted. Only the header tells which body receives
    # the reported impulse when different hulls of a pair appear in reverse order.
    from pxr import PhysicsSchemaTools
    headers, normal, anchors = env.sim_if.get_full_contact_report()
    names = env._load_bodies
    for h in headers:
        if not h.num_contact_data:
            continue
        for body in (h.collider0, h.collider1):
            if body not in names:
                path = str(PhysicsSchemaTools.intToSdfPath(body))
                names[body] = (env.name_of(path), path.rsplit("/", 1)[-1])
        (first, shape0), (second, shape1) = names[h.collider0], names[h.collider1]
        if not on_contact_wants(first, second):
            continue
        if "bearing" in (first, second):
            sign = 1 if first == "bearing" else -1
            points = _bearing_impulses(normal, h.contact_data_offset, h.num_contact_data, sign)
            friction = _bearing_impulses(anchors, h.friction_anchors_offset, h.num_friction_anchors_data, sign)
            if points or friction:
                bearing_contact(env, *sorted((first, second)), points, friction)
            continue
        index, sign = (int(first[-1]), 1) if first.startswith("screw") else (int(second[-1]), -1)
        shape = shape0 if sign == 1 else shape1
        x, y = env._screw_pivots[index]
        for data, start, count in ((normal, h.contact_data_offset, h.num_contact_data),
                                   (anchors, h.friction_anchors_offset, h.num_friction_anchors_data)):
            for i in range(start, start + count):
                p, impulse = data[i].position, data[i].impulse
                moment = sign * ((p[0]-x)*impulse[1] - (p[1]-y)*impulse[0])
                env._screw_impulse[index] += moment
                if shape.startswith("Cap"):
                    env._cap_impulse[index] += moment
                elif shape == "Floor":
                    env._floor_impulse[index] -= sign * impulse[2]


def bearing_contact(env, n0, n1, points, friction):
    k = env.world.current_time_step_index
    st = getattr(env, "_brin", None)
    if st is None:
        st = env._brin = {"k": None, "fz": 0.0, "ff": 0.0, "c": None}
    if st["k"] != k:
        _flush(env); st["k"] = k; st["c"] = np.asarray(env.part_state("bearing")["pos"], float)
        w, x, y, z = env.part_state("bearing")["quat_wxyz"]
        # Columns of the body rotation expressed in world coordinates.
        st["to_local"] = np.array([[1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)],
                                   [2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x)],
                                   [2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)]])
        st["jaw_axis"] = None
        if env.jaw_opening() is not None:
            hand, (w, x, y, z) = env.hand_pose()
            st["jaw_origin"] = hand
            st["jaw_axis"] = (2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x))
    c = st["c"]
    if any(_of_robot(name) for name in (n0, n1)):
        loads = getattr(env, "_sleeve_impulses", None)
        if loads is None:
            loads = env._sleeve_impulses = {}
        for pos, imp in points:
            px, py, pz = st["to_local"] @ (np.asarray(pos) - c)
            if abs(pz) > .0065 or not .0094 <= math.hypot(px, py) <= .0106:
                continue
            angle = math.degrees(math.atan2(py, px)) - env.spec["bearing"]["backing_deg"]
            if abs((angle + 90) % 180 - 90) <= 18.75:
                continue
            # The two unsupported spans are separate contact patches. Sum each
            # span's net in-plane reaction before adding the two magnitudes.
            jaw = None if st["jaw_axis"] is None else np.dot(np.asarray(pos) - st["jaw_origin"], st["jaw_axis"]) > 0
            key = (n0, n1, jaw, angle % 360 < 180)
            if key not in loads:
                loads[key] = np.zeros(2)
            loads[key] += (st["to_local"] @ imp)[:2]
    # The protected area and load direction rotate with the bearing. Keep
    # opposing jaws separate, but add normal and friction forces on each jaw.
    axis = st["to_local"][2]
    pairs = getattr(env, "_inner_pairs", None)
    if pairs is None:
        pairs = env._inner_pairs = {}
    needs_cover_touch = "cover" in (n0, n1) and env.attached != "cover"
    for contacts, is_friction in ((points, False), (friction, True)):
        axial = 0.0
        for pos, impulse in contacts:
            local = st["to_local"] @ (np.asarray(pos) - c)
            if math.hypot(local[0], local[1]) >= INNER_R:
                continue
            side = None
            if st["jaw_axis"] is not None and any(n.startswith("tool:") for n in (n0, n1)):
                side = bool(np.dot(np.asarray(pos) - st["jaw_origin"], st["jaw_axis"]) > 0)
            pair = (n0, n1, side, needs_cover_touch)
            force_impulse = float(axis @ impulse)
            axial += force_impulse
            pairs[pair] = pairs.get(pair, 0.0) + force_impulse
        st["fz"] += abs(axial)
        if is_friction:
            st["ff"] += abs(axial)


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _cstate(env):
    st = getattr(env, "_cov", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        heads = []
        for k in range(2):
            h = SingleRigidPrim(prim_path=ROOT + f"/Mech/Screw{k}/Head", name=f"cover_screw{k}"); h.initialize(); heads.append(h)
        y0 = [_yaw(np.asarray(h.get_world_pose()[1], float)) for h in heads]
        st = env._cov = {"heads": heads, "prev": y0, "acc": [0.0, 0.0], "max": [0.0, 0.0], "clamp": True, "clamp_path": CLAMP, "n_clamp": 0, "released_once": False}
    return st


def screw_angles(env):
    st = _cstate(env)
    for k, h in enumerate(st["heads"]):
        y = _yaw(np.asarray(h.get_world_pose()[1], float))
        st["acc"][k] += (y - st["prev"][k] + 180.0) % 360.0 - 180.0; st["prev"][k] = y
        st["max"][k] = max(st["max"][k], hand_sign(env.spec, k) * st["acc"][k])
    return [hand_sign(env.spec, k) * st["acc"][k] for k in range(2)]


def cover_seated(env, tol_mm=0.4, tol_deg=5.5):          # the screw heads let the seated cover turn up to 5.3 deg (measured)
    sp = env.spec; cv = sp["cover"]; c = env.part_state("cover")
    p = np.array(c["pos"]); q = np.array(c["quat_wxyz"]) / np.linalg.norm(c["quat_wxyz"]); hx, hy = sp["housing"]["center_xy"]
    lat = math.hypot(p[0] - hx, p[1] - hy) * 1000
    dz = (p[2] - COVER_T / 2 - cv["seat_z"]) * 1000
    w, x, y, z = q; tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))
    dyaw = (_yaw(q) - cv["yaw_deg"] + 180.0) % 360.0 - 180.0
    dyaw = min(abs(dyaw), abs(abs(dyaw) - 180.0))
    # Use the same tenth of a millimetre or degree as the recorded seating check.
    seated = (round(lat, 1) <= 1.0 and round(abs(dz), 1) <= tol_mm
              and round(tilt, 1) <= 1.0 and round(dyaw, 1) <= tol_deg)
    return bool(seated), {"lat_mm": lat, "dz_mm": dz, "tilt_deg": tilt, "dyaw_deg": dyaw}


def service_damage(env, st, acc):
    # The platform accumulates signed pair impulses in canonical (alphabetical) order.
    # Eight substeps per trace row. Compression is the upward reaction on the cover,
    # the downward load on the quill. Side loads cannot crush either part.
    net = {k: v["net"][2] / 8 for k, v in env.contact_tick.items()}
    quill = sum(max(0.0, -fz if k.split("|")[0] == "oil_quill" else fz)
                for k, fz in net.items() if "oil_quill" in k.split("|"))
    cover_push = max(0.0, net.get("cover|housing", 0.0))
    c = env.part_state("cover")
    _, x, y, _ = c["quat_wxyz"]
    tilt = math.degrees(math.acos(np.clip(1 - 2 * (x*x + y*y), -1, 1)))
    tool_push = sum(max(0.0, -fz) for k, fz in net.items()
                   if k.startswith("cover|") and _of_robot(k.split("|")[1]))
    active = env.attached == "cover" or tool_push > 0.5
    cocked = tilt if active and not st["clamp"] and cover_push > 12.0 else 0.0
    # Only the first two turns change compression of the spring-backed seal carrier.
    lead = abs(np.clip(acc[0], 0, LOOSE_DEG) - np.clip(acc[1], 0, LOOSE_DEG))
    loads = getattr(env, "_sleeve_impulses", {})
    sleeve = sum(float(np.linalg.norm(v)) for v in loads.values()) / (8 * PHYS_DT)
    env._sleeve_impulses = {}
    shim = sum(max(0.0, -fz if k.split("|")[0] == "thrust_shim" else fz)
               for k, fz in net.items() if "thrust_shim" in k.split("|"))
    screw_torque = [abs(j) / (8 * PHYS_DT) for j in getattr(env, "_screw_impulse", (0., 0.))]
    env._screw_impulse = [0., 0.]
    cap = [abs(j) / (8 * PHYS_DT) for j in getattr(env, "_cap_impulse", (0., 0.))]
    floor = [max(0., j) / (8 * PHYS_DT) for j in getattr(env, "_floor_impulse", (0., 0.))]
    env._cap_impulse = [0., 0.]
    env._floor_impulse = [0., 0.]
    sample = (float(lead), float(quill), float(cocked), sleeve, shim, *screw_torque, *cap, *floor)
    rows = st.setdefault("service_window", [])
    rows.append(sample)
    del rows[:-3]
    limits = (360.0, 30.0, 3.0, 6.0, 75.0, 2.4, 2.4, .30, .30, 22., 22.)
    names = ("carrier", "oil_quill", "cover_lip", "bore_sleeve", "thrust_shim", "thread_0", "thread_1",
             "drive_cap_0", "drive_cap_1", "slot_floor_0", "slot_floor_1")
    peaks = st.setdefault("service_peaks", [0.0] * len(names))
    broken = st.setdefault("damaged", [])
    if len(rows) == 3:
        for i, name in enumerate(names):
            value = sorted(row[i] for row in rows)[1]
            peaks[i] = max(peaks[i], value)
            # Exact equality can gain a few ulps when world coordinates are
            # subtracted for a moment arm or signed angles are unwrapped.
            if value > limits[i] and not math.isclose(value, limits[i], rel_tol=1e-12) and name not in broken:
                broken.append(name)
                env.event("service_damage", part=name, value=round(value, 3))
    return {"service_peaks": [round(v, 4) for v in peaks], "service_damage": list(broken)}


def extra_state(env):
    _flush(env)
    v, f, j = getattr(env, "_brin_inner", 0.0), getattr(env, "_brin_fric", 0.0), getattr(env, "_brin_imp", 0.0)
    env._brin_inner = 0.0; env._brin_fric = 0.0; env._brin_imp = 0.0
    st = _cstate(env); acc = screw_angles(env)
    # Match the travel resolution available at the screw head, including full turns.
    travel = [round(a, 1) for a in acc]
    if st["clamp"] and all(a >= LOOSE_DEG for a in travel):
        UsdPhysics.Joint(env.stage.GetPrimAtPath(st["clamp_path"])).CreateJointEnabledAttr().Set(False)
        st["clamp"] = False; st["released_once"] = True
        env.event("cover_clamp_released", screws_deg=[round(a, 1) for a in acc], label="declared: both screws backed out (>= 2 turns)")
    elif (not st["clamp"]) and st["released_once"] and all(abs(a) <= TIGHT_DEG for a in travel):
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
                      label="declared: cover seated and both screws tightened to their seat")
    cover_touched = _cover_touched(env)
    impulse = sum(abs(value) for pair, value in getattr(env, "_inner_pairs", {}).items()
                  if not pair[-1] or cover_touched)
    env._inner_pairs = {}
    return {"inner_pair_axial_N": round(impulse / (8 * PHYS_DT), 4), **service_damage(env, st, acc), "inner_ring_axial_N": round(v, 3), "inner_ring_friction_axial_N": round(f, 3), "inner_ring_axial_impulse_Ns": round(j, 5),
            "screw_deg": travel, "screw_raw_deg": [round(a, 2) for a in st["acc"]], "screw_max_deg": [round(a, 2) for a in st["max"]],
            "clamp": bool(st["clamp"]), "clamp_released_once": bool(st["released_once"])}


def hud(env):
    st = getattr(env, "_cov", None)
    return "Cover clamp engaged" if st is None or st["clamp"] else "Cover clamp released"


def privileged_observation(env):
    sp = env.spec; h = sp["housing"]; st = env.part_state("bearing")
    return {"objects": {"cover": _cover_obs(env), "bearing": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                                    "size_m": {"outer_diameter": B_OD, "bore_diameter": B_ID, "width": B_W},
                                    "note": "pos = centre; local z = bearing axis; 6204 deep-groove ball bearing (outer ring OD 47 / ID 40, inner ring OD 27 / ID 20, steel shields between them); two perpendicular scalloped diameters on both faces"}},
            "fixtures": {"housing": {"bore_axis_xy": [round(v, 5) for v in h["center_xy"]], "bore_diameter_m": round(2 * h["bore_r"], 5), "top_z": round(h["top_z"], 5),
                                     "mouth_chamfer_m": h["mouth_chamfer"], "outer_diameter_m": h["od"],
                                     "note": "clearance bore (bore_diameter_m) below a 5 mm deep Ø 48.2 mm lead-in counterbore under the mouth chamfer; the press fit is made by four spring shoes protruding 0.4 mm from the bore wall from 6 mm below the top face down to 1.2 mm above the shoulder (a plain lead-in above them); the bearing seats on a shoulder whose depth is hidden; the hole below the shoulder is 38 mm"},
                         "parts_tray": {"pocket_center_xy": [round(v, 5) for v in sp["bearing"]["tray_xy"]], "pocket_diameter_m": 2 * sp["tray"]["pocket_r"],
                                        "pocket_depth_m": sp["tray"]["pocket_depth"], "top_z": sp["tray"]["top_z"]},
                         "cover_recess": {"diameter_m": 2 * RECESS_R, "seat_z": round(sp["cover"]["seat_z"], 5), "rim_top_z": round(sp["cover"]["top_z"], 5),
                                          "note": "the cover sits in a recess of the housing's raised rim (0.3 mm side play), on the housing top face round the bore mouth"},
                         "screws": _screw_obs(env),
                         "cover_clamp": ("engaged" if (getattr(env, "_cov", None) is None or env._cov["clamp"]) else "released"),
                         "bench_top_z": BENCH_Z, "robot_base_xyz": sp["robot_base"],
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"],
                         }}


def _screw_obs(env):
    sp = env.spec; sc = sp["screws"]; st = getattr(env, "_cov", None); heads = []
    for k in range(2):
        if st is not None:
            p, q = st["heads"][k].get_world_pose(); p = np.asarray(p, float); hy = _yaw(np.asarray(q, float))
        else:
            sx, sy = screw_xy(sp, k); p = np.array([sx, sy, sp["cover"]["top_z"] - 0.0005]); hy = sc["slot_yaw_deg"][k]
        heads.append({"head_top_center_xyz": np.round(p, 5).tolist(), "slot_yaw_deg": round(hy, 2), "head_diameter_m": 2 * HEAD_R,
                      "slot_width_m": SLOT_W, "turned_deg": round((st["acc"][k] if st else 0.0), 1),
                      "note": "slot_width_m is the narrow steel drive width. The stamped mouth is wider. The floor depth varies. "
                              "slot_yaw_deg is the direction across the slot (its width): the slot runs along slot_yaw_deg + 90; turned_deg = head rotation since the start, counter-clockwise seen from above positive; the thread hand "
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
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 4 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where an assembly cell would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "housing": ((0.66, -0.12, 1.08), (0.50, 0.06, 0.93), 30.0),
        "housing_top": ((0.52, 0.05, 1.18), (0.50, 0.06, 0.94), 34.0),   # from above, onto the cover and into the bore: the whole recess for every seed
        "tray": ((0.46, -0.34, 1.01), (0.34, -0.20, 0.88), 28.0),
    }
