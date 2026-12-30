"""Hand-indexed metrology spindle. Lengths in metres, positive rotation about world Y."""
import math
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, UsdShade, PhysxSchema
from robodiy_sim import author as S

ROOT = S.ROOT
TASK_ID = "centre-the-pump-cover"
TITLE = "Centre a pump cover in a four-jaw chuck"
GOAL = "Centre the finished bore of the pump cover for a facing cut."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
BENCH_Z = 0.86
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.14, -1.26, 1.48), (0.31, -0.01, 1.01), 26.0)
PIP_OFF = (0.06, -0.26, 0.06)
PIP_FOCAL = 39.0
HDRI = S.SKIES + "/Indoor/ZetoCG_com_WarehouseInterior2b.hdr"
C = ROOT + "/Chuck"
I = ROOT + "/Indicator"
PLATE = C + "/Faceplate"
ARM = I + "/Arm"
TIP = I + "/Plunger"
PARTS = {"cover": ROOT + "/Cover"}
SEALABLE = {"cover": False}
DECLARED_JOINTS = [C, I]
R_INDEX = 0.070
PAD_K = 12500.0
PRELOAD = 8.8
BORE = 0.021
LAND = 0.041
TIP_R = 0.0015
ARM_LENGTH = 0.140
PARK = -11.0
EYE = np.array([-0.038, 0.034, 0.001])
PIVOT = np.array([-0.032, -ARM_LENGTH, 0.078])
TIP_LOCAL = np.array([-PIVOT[0], ARM_LENGTH, BORE + 0.003 - TIP_R - PIVOT[2]])
BENCH_CAMERA = ((0.536, -0.49, 1.075), (0.536, -0.008, 1.034), 33.0)
IK_SMOOTH = True


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    a = rng.uniform(-math.pi, math.pi)
    e = rng.uniform(0.0008, 0.0016)
    return {"task": TASK_ID, "seed": int(seed), "robot_base": [0.0, 0.0, 0.872],
            "center": [0.50 + rng.uniform(-0.006, 0.006), rng.uniform(-0.005, 0.005), 1.025],
            "bore_offset_xz": [e * math.sin(a), e * math.cos(a)], "zero_mm": rng.uniform(-0.45, 0.45),
            "land_skew_deg": rng.uniform(2.0, 5.0), "screw_phase": rng.uniform(-35, 35, 4).tolist(),
            "cup_depth_mm": rng.uniform(6.4, 16.5, 4).tolist(),
            "index_depth_mm": (rng.permutation([3.4, 5.9, 8.4, 10.9]) + rng.uniform(-0.35, 0.35, 4)).tolist(),
            "clear_top_z": 1.13, "station": {"center_xy": [0.12, -0.60], "top_z": 1.16,
            "opening": [0.25, 0.15], "depth": 0.27},
            "hidden": ["bore_offset_xz", "zero_mm", "land_skew_deg", "cup_depth_mm", "index_depth_mm"]}
def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.85], "z": [0.86, 1.56]}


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



def add_backdrop(A, spec):
    """Visual-only tool room: grey epoxy floor, light walls, a blue CNC machining centre with a window behind the
    cell, tall SimReady storage cabinets, a tool trolley. No task collision."""
    P = "/World/Room"; info = {"props": []}
    floor = A.mat("EpoxyFloor", (0.42, 0.45, 0.47), 0.35, 0.05)
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), floor, 0.001, 2.0)
    wall = S.textured(A, "ToolroomWall", S.GENERATED + "/wall_paint.png", rough=0.8, tint=(1.0, 1.0, 1.04))
    X0 = -1.45
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), wall, 0.002, 3.0)
    A.box(P + "/SideWallL", (0.4, 2.2, 1.6), (6.0, 0.12, 3.2), wall, 0.002, 3.0)
    A.box(P + "/SideWallR", (0.4, -2.2, 1.6), (6.0, 0.12, 3.2), wall, 0.002, 3.0)
    A.box(P + "/Skirt", (X0 + 0.006, 0.0, 0.05), (0.012, 6.0, 0.10), A.mat("SkirtGrey", (0.25, 0.27, 0.3), 0.6), 0.001)
    # CNC machining centre (visual): enclosure, window, control pendant, chip conveyor
    blue = A.mat("MachineBlue", (0.06, 0.20, 0.42), 0.45, 0.2); grey = A.mat("MachineGrey", (0.62, 0.64, 0.66), 0.4, 0.3)
    glass = A.mat("MachineGlass", (0.25, 0.30, 0.33), 0.05, 0.0, opacity=0.35)
    mx, my = -0.95, 1.15
    A.box(P + "/CNC/Body", (mx, my, 1.05), (1.0, 1.6, 2.1), grey, 0.02)
    A.box(P + "/CNC/BlueBand", (mx + 0.502, my, 1.55), (0.01, 1.6, 0.25), blue, 0.003)
    A.box(P + "/CNC/Door", (mx + 0.505, my - 0.2, 1.0), (0.02, 0.9, 1.0), blue, 0.006)
    A.box(P + "/CNC/Window", (mx + 0.518, my - 0.2, 1.08), (0.006, 0.55, 0.55), glass, 0.002)
    A.box(P + "/CNC/Pendant", (mx + 0.56, my + 0.62, 1.35), (0.08, 0.30, 0.42), A.mat("PendantBlack", (0.05, 0.05, 0.06), 0.5), 0.01)
    A.box(P + "/CNC/Screen", (mx + 0.602, my + 0.62, 1.42), (0.004, 0.24, 0.16), A.mat("ScreenGlow", (0.1, 0.2, 0.3), 0.2, 0, emissive=(0.4, 1.2, 2.0)), 0.001)
    A.box(P + "/CNC/Conveyor", (mx + 0.25, my - 0.95, 0.35), (0.5, 0.3, 0.7), grey, 0.01)
    # tool trolley with tool holders (visual)
    tro = A.mat("TrolleyRed", (0.6, 0.08, 0.06), 0.45, 0.2); chrome = A.mat("Chrome", (0.8, 0.8, 0.82), 0.15, 1.0)
    tx, ty = 1.15, 1.05
    A.box(P + "/Trolley/Body", (tx, ty, 0.45), (0.5, 0.8, 0.8), tro, 0.01)
    A.box(P + "/Trolley/Top", (tx, ty, 0.86), (0.52, 0.82, 0.02), A.mat("RubberTop", (0.05, 0.05, 0.05), 0.9), 0.003)
    for k in range(6):
        A.prism(P + f"/Trolley/Holder{k}", (tx - 0.12 + 0.05 * (k % 3), ty - 0.2 + 0.25 * (k // 3), 0.93), 0.022, 0.12, A.mat("HolderBlack", (0.06, 0.06, 0.07), 0.4, 0.5), 24)
    # SimReady cabinets / shelving (visual)
    for name, asset, xy, yaw in [("Shelving", "industrialsteelshelving_a08", (X0 + 0.35, -0.75), 90.0), ("ToteA", "tote_b02", (0.95, -1.85), 0.0),
                                 ("ToteB", "tote_b02", (1.30, -1.85), 0.0), ("Drum", "steeldrum_a03", (1.55, -1.45), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    lamp = A.mat("PanelGlow", (0.95, 0.95, 0.95), 0.3, 0, emissive=(8.0, 8.0, 8.5))
    for x in (-0.3, 0.9):
        A.box(P + f"/Panel{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.05), (0.6, 0.6, 0.03), lamp, 0.003)
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("ShopFloor", (0.42, 0.45, 0.47), 0.4), 0.001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", 0.6, 0.5))
    # setup bench: steel frame, beech worktop, robot riser
    beech = A.mat("Beech", (0.62, 0.45, 0.28), 0.55)
    frame = A.mat("BenchFrame", (0.22, 0.24, 0.27), 0.45, 0.5)
    x0, x1, y0, y1 = -0.30, 0.90, -0.48, 0.48
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), beech, 0.003, 0.5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", 0.5, 0.45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2), (0.05, 0.05, BENCH_Z - 0.04), frame, 0.003)
    A.box(ROOT + "/Bench/Shelf", ((x0 + x1) / 2, 0, 0.18), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.02), frame, 0.002)
    A.box(ROOT + "/Bench/Drawer", (x1 - 0.30, y0 + 0.03, BENCH_Z - 0.10), (0.45, 0.02, 0.12), frame, 0.003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (0.05, 0.05, 0.06), 0.4, 0.5), 0.002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(0.70, 0.72, 0.74), stripe=(0.10, 0.35, 0.80), cabinet=True)
    build_chuck(A, spec)
    build_indicator(A, spec)
    return info


def add_lights(A, spec):
    rects = [("PanelA", (-0.3, 0.0, 2.9), (1.2, 0.6), 1600.0, 6200.0), ("PanelB", (0.9, 0.0, 2.9), (1.2, 0.6), 1600.0, 6200.0),
             ("InspectionPanel", (0.52, -0.51, 1.33), (0.32, 0.23), 190.0, 4900.0),
             ("KeyFront", (2.0, 0.9, 1.9), (1.2, 0.9), 700.0, 5600.0), ("FillRight", (1.2, -1.6, 1.6), (0.9, 0.7), 350.0, 6500.0)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.95), dome=(HDRI, 600.0, 200.0))


# ------------------------------------------------------------------------------------------------ runtime hooks


def _quat_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot(axis, angle):
    return Gf.Rotation(Gf.Vec3d(*axis), float(angle))


def rotation_quat(r):
    q = r.GetQuat()
    return Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary()))


def ry(angle):
    a = math.radians(angle)
    return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])


def rx(angle):
    a = math.radians(angle)
    return np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])


def body(A, path, pos, mass, rotation=None):
    prim = S.rigid(A, path, pos, 0.0, mass)
    if rotation is not None:
        UsdGeom.Xformable(prim).AddOrientOp().Set(rotation_quat(rotation))
    return prim


def joint(A, path, parent, child, anchor, frame, axis, linear, limits, k, damping, cap, target=0.0):
    cls = UsdPhysics.PrismaticJoint if linear else UsdPhysics.RevoluteJoint
    j = cls.Define(A.stage, path)
    j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([child])
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, anchor)))
    j.CreateLocalRot0Attr().Set(rotation_quat(frame))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateAxisAttr(axis)
    j.CreateCollisionEnabledAttr(False)
    if limits:
        j.CreateLowerLimitAttr(float(limits[0]))
        j.CreateUpperLimitAttr(float(limits[1]))
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear" if linear else "angular")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(float(k))
    d.CreateDampingAttr(float(damping))
    d.CreateMaxForceAttr(float(cap))
    d.CreateTargetPositionAttr(float(target))
    d.CreateTargetVelocityAttr(0.0)
    return d


def block(A, path, center, size, mat, pm=None):
    A.box(path, center, size, mat, 0.00035)
    if pm is not None:
        A.collider_box(path + "Col", center, size, pm, 0.00010)


def annulus(A, path, center, ri, ro, y0, y1, n, mat, pm=None, offset=None, flat=False):
    """Individual convex wedges; the eccentric ID and the rough flats share each extrusion."""
    ox, oz = offset if offset is not None else (0.0, 0.0)
    cx, cy, cz = center
    skew = math.radians(flat) if flat else 0.0
    for i in range(n):
        pts = []
        for j in [i, i + 1]:
            a = 2 * math.pi * j / n
            s, c = math.sin(a), math.cos(a)
            rr = min(ro, (LAND - 0.0015) / max(abs(s), abs(math.cos(a - skew)), 0.001)) if flat else ro
            for x, z in [(cx + ox + s * ri, cz + oz + c * ri), (cx + s * rr, cz + c * rr)]:
                pts.extend([[x, cy + y0, z], [x, cy + y1, z]])
        h = A.hull(path +f"/W{i:03d}", pts, mat)
        if pm is not None:
            A.make_collider(h, pm, 0.00008)


def bore_cover(A, spec, mat, pm):
    c = np.array(spec["center"])
    body(A, PARTS["cover"], c, 0.096)
    annulus(A, PARTS["cover"] + "/Casting", (0, 0, 0), BORE, 0.045, -0.0028, 0.0028, 128, mat, pm,
            spec["bore_offset_xz"], spec["land_skew_deg"])
    for i in range(4):
        a = i * 90.0 + (spec["land_skew_deg"] if i % 2 == 0 else 0.0)
        path = PARTS["cover"] +f"/Land{i}"
        xf = A.xform(path)
        UsdGeom.XformCommonAPI(xf).SetRotate(Gf.Vec3f(0, a, 0))
        # The load centre is 10 mm along the undercut ear from its 6 x 1.2 mm root.
        block(A, path + "/Root", (-0.011, 0, LAND - 0.0016), (0.002, 0.006, 0.0032), mat, pm)
        block(A, path + "/Land", (-0.002, 0, LAND - 0.0006), (0.017, 0.006, 0.0012), mat, pm)
        # Four buttons on each face keep the sector seams off the seat and keepers.
        for side, sgn in [("Front", -1), ("Rear", 1)]:
            pos = ry(i * 90 + 45) @ np.array([0.0, sgn * 0.0025, 0.040])
            ball = UsdGeom.Sphere.Define(A.stage, PARTS["cover"] +f"/{side}Datum{i}")
            ball.CreateRadiusAttr(0.0015)
            UsdGeom.XformCommonAPI(ball).SetTranslate(Gf.Vec3d(*pos))
            UsdShade.MaterialBindingAPI.Apply(ball.GetPrim()).Bind(mat)
            A.make_collider(ball.GetPrim(), pm, 0.00008)


def add_jaw(A, spec, i, steel, bronze, pm):
    c = np.array(spec["center"])
    a = i * 90.0 + (spec["land_skew_deg"] if i % 2 == 0 else 0)
    R = ry(a)
    frame = rot((0, 1, 0), a)
    p = C +f"/Pad{i}"
    anchor = R @ np.array([0.0, 0.0, LAND])
    body(A, p, c + anchor, 0.017, frame)
    block(A, p + "/Shoe", (0, 0, 0.004), (0.011, 0.0078, 0.008), bronze, pm)
    block(A, p + "/Heel", (0, 0.004, 0.010), (0.009, 0.014, 0.004), steel, pm)
    joint(A, C +f"/Spring{i}", PLATE, p, anchor, frame, "Z", True, (-0.006, 0.006), PAD_K, 16.0, 100.0, -PRELOAD / PAD_K)


def overload_stripe(A, path, center, size):
    red = A.mat("OverloadRed", (1.0, 0.045, 0.006), 0.3)
    stripe = A.box(path, center, size, red, 0.0001)
    UsdGeom.Imageable(stripe).MakeInvisible()


def add_screw(A, spec, i, steel, bronze, pm):
    c = np.array(spec["center"])
    radial = rot((0, 1, 0), i * 90.0)
    R = ry(i * 90.0)
    anchor = R @ np.array([0.0, -0.010, 0.077])
    phi = spec["screw_phase"][i]
    frame = Gf.Rotation(radial.GetQuat() * rot((0, 0, 1), phi).GetQuat())
    screw = C +f"/Screw{i}"
    body(A, screw, c + anchor, 0.054, frame)
    # The split bronze mouth guides entry. Torque belongs on the hardened
    # square at the bottom of the counterbore. Swapped cups have different lengths.
    depth = spec["cup_depth_mm"][i] / 1000
    for k in range(4):
        wall = A.xform(screw + f"/Side{k}")
        UsdGeom.XformCommonAPI(wall).SetRotate(Gf.Vec3f(0, 0, k * 90.0))
        path = str(wall.GetPath())
        block(A, path + "/Guide", (0, 0.00407, -0.0016), (0.0076, 0.00034, 0.0032), bronze, pm)
        block(A, path + "/GuideRoot", (0, 0.0051, -0.0033), (0.0076, 0.0019, 0.0007), steel, pm)
        block(A, path + "/Flat", (0, 0.00475, -depth + 0.0015), (0.012, 0.0025, 0.003), steel, pm)
        block(A, path + "/Shell", (0, 0.0062, -depth / 2), (0.012, 0.001, depth), steel, pm)
    block(A, screw + "/DustShield", (0, 0, -depth - 0.00026), (0.007, 0.007, 0.00052), bronze, pm)
    joint(A, C +f"/Thread{i}", PLATE, screw, anchor, frame, "Z", False, (-1440, 1440), 0.0, 100.0, 0.045)
    socket = PLATE +f"/Boss{i}"
    xf = A.xform(socket)
    UsdGeom.XformCommonAPI(xf).SetRotate(Gf.Vec3f(0, i * 90.0, 0))
    S.ring_colliders(A, socket + "/Well", (0.0, -0.010), 0.0095, 0.013, 0.067, 0.093, pm, 24, visual_mat=steel)
    block(A, socket + "/Foot", (0, 0.013, 0.065), (0.021, 0.030, 0.004), steel, pm)
    colour = A.mat("JawColour" + str(i), [(0.96, 0.94, 0.78), (0.22, 0.54, 0.91), (0.81, 0.35, 0.12), (0.70, 0.65, 0.21)][i], 0.48)
    block(A, socket + "/IndexMark", (0, -0.023, 0.072), (0.004, 0.0005, 0.010), colour)
    overload_stripe(A, socket + "/Overload", (0, -0.0234, 0.072), (0.005, 0.0002, 0.004))
    # Local witness scale. A lever magnifies compression of the pad spring.
    mark = R @ np.array([0.010, -0.009, 0.045])
    meter = socket + "/Scale"
    block(A, meter + "/Back", (0.010, -0.007, 0.050), (0.006, 0.0013, 0.014), steel)
    for n in range(0, 22, 2):
        band = A.mat("BandGreen", (0.14, 0.78, 0.34), 0.45) if 6 <= n <= 12 else colour
        block(A, meter +f"/Tick{n}", (0.010, -0.008, 0.045 + n * 0.00055), (0.005, 0.0008, 0.00032), band)
    flag = C +f"/Witness{i}"
    prim = body(A, flag, c + mark, 0.002, radial)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-7, 1e-7, 1e-7))
    block(A, flag + "/Index", (0.0, 0.0, 0.0), (0.0048, 0.0006, 0.00045), A.mat("WitnessRed", (0.96, 0.075, 0.02), 0.35))
    joint(A, C +f"/Magnifier{i}", PLATE, flag, mark, radial, "Z", True, (0.0, 0.014), 3600.0, 4.0, 30.0)


def screw_feed(env, poses, R):
    st = _state(env)
    last = st.setdefault("previous", list(env.spec["screw_phase"]))
    for i in range(4):
        ori = ry(i * 90.0).T @ R.T @ _quat_R(poses[7 + i][1])
        theta = math.degrees(math.atan2(ori[1, 0], ori[0, 0]))
        st["turns"][i] += (theta - last[i] + 180.0) % 360.0 - 180.0
        last[i] = theta
        st["feeds"][i] = st["turns"][i] * 0.001 / 360.0


def build_chuck(A, spec):
    c = np.array(spec["center"])
    steel = A.mat("SpindleSteel", (0.22, 0.28, 0.32), 0.32, 0.72)
    bronze = A.mat("PadBronze", (0.74, 0.41, 0.11), 0.37, 0.48)
    paint = A.mat("Enamel", (0.055, 0.24, 0.235), 0.36, 0.32)
    felt = A.mat("OiledFelt", (0.34, 0.25, 0.16), 0.93)
    silver = A.mat("CutAluminium", (0.76, 0.79, 0.80), 0.39, 0.50)
    white = A.mat("IndexWhite", (0.96, 0.95, 0.84), 0.42)
    pm = A.pmat("oiled_steel", 0.025, 0.018, "min")
    rubber = A.pmat("iron", 0.38, 0.33)
    block(A, ROOT + "/Stand/Base", c + [0, 0.047, -0.151], (0.252, 0.22, 0.027), paint, rubber)
    block(A, ROOT + "/Stand/Headstock", c + [0, 0.073, -0.057], (0.113, 0.079, 0.155), paint, rubber)
    A.prism(ROOT + "/Stand/Journal", c + [0, 0.033, 0], 0.026, 0.034, steel, 48, axis="Y")
    b = _fixed_base_articulation(A, C, c)
    body(A, PLATE, c, 1.7)
    h = A.prism(PLATE + "/Back", (0, 0.0163, 0), 0.080, 0.0216, steel, 96, axis="Y")
    A.make_collider(h, pm, 0.00008)
    block(A, PLATE + "/Seat", (0, 0.015, 0), (0.111, 0.0218, 0.111), steel, pm)
    # The rear plane at +4.1 mm and four front lips capture the casting axially.
    for i in range(4):
        a = i * 90 + 45.0
        frame = PLATE +f"/Spoke{i}"
        xf = A.xform(frame)
        UsdGeom.XformCommonAPI(xf).SetRotate(Gf.Vec3f(0, a, 0))
        # A blind press-in bushing. The shallow swarf wiper has radial
        # clearance around a pin that bears on the recessed hardened sleeve.
        face = -0.035
        bottom = face + 0.001 * spec["index_depth_mm"][i]
        centre = (0, 0, R_INDEX)
        tie_front = bottom + 0.0006
        block(A, frame + "/Tie", (0, (tie_front + 0.012) / 2, R_INDEX),
              (0.009, 0.012 - tie_front, 0.012), steel, rubber)
        annulus(A, frame + "/Eye", centre, 0.0051, 0.008, face, bottom, 16,
                white if i == 0 else bronze, rubber)
        annulus(A, frame + "/Wiper", centre, 0.0038, 0.0051, face, face + 0.0004, 20, felt, rubber)
        seat_front = max(face + 0.0004, bottom - 0.0030)
        annulus(A, frame + "/Bushing", centre, 0.0025, 0.0051, seat_front, bottom, 20, steel, rubber)
        block(A, frame + "/EndCap", (0, bottom + 0.00025, R_INDEX),
              (0.0102, 0.0005, 0.0102), bronze, rubber)
        overload_stripe(A, frame + "/Overload", (0, face - 0.0002, R_INDEX + 0.0064),
                        (0.004, 0.0003, 0.0013))
        block(A, frame + "/Retainer", (0, -0.00538, 0.0415), (0.013, 0.0025, 0.017), steel, pm)
        block(A, frame + "/Post", (0, 0.001, 0.049), (0.009, 0.012, 0.004), steel, pm)
    block(A, PLATE + "/Home", (0, -0.002, 0.052), (0.003, 0.006, 0.008), white)
    for i in range(4):
        add_jaw(A, spec, i, steel, bronze, pm)
        add_screw(A, spec, i, steel, bronze, rubber)
    joint(A, C + "/Bearing", b, PLATE, [0, 0, 0], rot((0, 1, 0), 0), "Y", False, (-100000.0, 100000.0), 0.7, 0.015, 0.14)
    bore_cover(A, spec, silver, pm)
    # Guard lips leave a concentric slot over the upper indexing arc.
    for i, (ri, ro) in enumerate([(0.0585, 0.066), (0.074, 0.082)]):
        for k in range(24):
            pts = []
            for a in (-58 + 116 * k / 24, -58 + 116 * (k + 1) / 24):
                s, cs = math.sin(math.radians(a)), math.cos(math.radians(a))
                for r in [ri, ro]:
                    for y in [-0.043, -0.039]:
                        pts.append(c + np.array([r * s, y, r * cs]))
            h = A.hull(ROOT +f"/Guard/Lip{i}_{k}", pts, paint)
            A.make_collider(h, rubber, 0.0002)
    for i, sgn in enumerate([-1, 1]):
        block(A, ROOT +f"/Guard/Bridge{i}", c + [sgn * 0.071, -0.041, 0.036], (0.029, 0.008, 0.007), paint, rubber)
        block(A, ROOT +f"/Guard/Pillar{i}", c + [sgn * 0.084, -0.041, -0.050], (0.009, 0.009, 0.180), paint, rubber)
    block(A, ROOT + "/Guard/HomeLine", c + [0, -0.0432, 0.078], (0.0018, 0.0006, 0.006), white)


def build_indicator(A, spec):
    center = np.array(spec["center"])
    pivot = center + PIVOT
    brass = A.mat("Brass", (0.66, 0.39, 0.096), 0.28, 0.63)
    grey = A.mat("GaugeSteel", (0.46, 0.50, 0.53), 0.25, 0.76)
    dark = A.mat("GaugeBlack", (0.029, 0.041, 0.051), 0.32, 0.38)
    red = A.mat("Vermilion", (0.86, 0.082, 0.027), 0.32, 0.14)
    pm = A.pmat("gauge", 0.10, 0.07, "min")
    block(A, ROOT + "/IndicatorStand/Foot", center + [PIVOT[0], -0.154, -0.146], (0.083, 0.070, 0.031), dark, pm)
    block(A, ROOT + "/IndicatorStand/Upright", pivot + [0, -0.014, -0.110], (0.010, 0.010, 0.210), grey, pm)
    block(A, ROOT + "/IndicatorStand/Bracket", pivot + [0, -0.014, -0.006], (0.018, 0.012, 0.005), dark, pm)
    for side in (-1, 1):
        block(A, ROOT +f"/IndicatorStand/Cheek{side+1}", pivot + [side * 0.007, -0.005, -0.002], (0.003, 0.017, 0.008), dark, pm)
    A.prism(ROOT + "/IndicatorStand/PivotPin", pivot, 0.004, 0.019, brass, 24, axis="X")
    base = _fixed_base_articulation(A, I, pivot)
    frame = rot((1, 0, 0), PARK)
    body(A, ARM, pivot, 0.085, frame)
    # The bent arm passes below the pivot. On the parking stroke this draws the
    # entire probe forward of the face as well as lowering it away from the bore.
    bx = TIP_LOCAL[0]
    bz = 0.009 - PIVOT[2]
    block(A, ARM + "/HingeArm", (0, 0.017, 0), (0.004, 0.036, 0.005), grey, pm)
    block(A, ARM + "/Drop", (0, 0.022, bz / 2), (0.004, 0.005, -bz), grey, pm)
    block(A, ARM + "/Cross", (bx / 2, 0.022, bz), (bx + 0.004, 0.005, 0.005), grey, pm)
    block(A, ARM + "/Beam", (bx, 0.081, bz), (0.004, 0.120, 0.005), grey, pm)
    A.prism(ARM + "/PlungerGuide", (bx, ARM_LENGTH, bz + 0.001), 0.003, 0.006, brass, 28)
    block(A, ARM + "/ForkBoss", (0, EYE[1], -0.001), (0.005, 0.006, 0.009), brass, pm)
    block(A, ARM + "/Fork", ((EYE[0] + 0.0048) / 2, EYE[1], EYE[2]), (-EYE[0] - 0.0048, 0.005, 0.0021), brass, pm)
    annulus(A, ARM + "/LiftEye", EYE, 0.0031, 0.006, -0.003, 0.003, 16, brass, pm)
    overload_stripe(A, ARM + "/Overload", EYE + [0, -0.00325, 0.0044], (0.005, 0.0003, 0.0017))
    joint(A, I + "/Pivot", base, ARM, [0, 0, 0], frame, "X", False, (0.0, -PARK), 0.06, 0.007, 0.205)
    body(A, TIP, pivot + rx(PARK) @ TIP_LOCAL, 0.004, frame)
    stem = A.prism(TIP + "/Stem", (0, 0, -0.006), 0.0007, 0.012, grey, 24)
    A.make_collider(stem, pm, 0.00006)
    ball = UsdGeom.Sphere.Define(A.stage, TIP + "/Ruby")
    ball.CreateRadiusAttr(TIP_R)
    UsdShade.MaterialBindingAPI.Apply(ball.GetPrim()).Bind(red)
    A.make_collider(ball.GetPrim(), pm, 0.00006)
    joint(A, I + "/Spring", ARM, TIP, TIP_LOCAL, rot((1, 0, 0), 0), "Z", True, (-0.007, 0), 110.0, 0.12, 2.0)
    # A remote dial carries a light needle, driven by the rack on the plunger.
    dc = center + np.array([0.124, -0.030, 0.026])
    block(A, ROOT + "/Dial/Stand", dc + [0, 0.009, -0.087], (0.010, 0.010, 0.155), grey, pm)
    case = A.prism(ROOT + "/Dial/Case", dc, 0.033, 0.011, dark, 72, axis="Y")
    A.make_collider(case, pm)
    face = dc + [0, -0.006, 0]
    A.prism(ROOT + "/Dial/Face", face, 0.0305, 0.001, A.mat("Ivory", (0.95, 0.93, 0.79), 0.57), 96, axis="Y")
    for j in range(-30, 31):
        a = j * 5.0
        p = ROOT +f"/Dial/Scale{j+30:02d}"
        xf = A.xform(p, face)
        UsdGeom.XformCommonAPI(xf).SetRotate(Gf.Vec3f(0, a, 0))
        L = 0.005 if j % 5 == 0 else 0.0022
        block(A, p + "/Tick", (0, -0.00062, 0.029 - L / 2), (0.0005, 0.00022, L), dark)
    pointer = I + "/Pointer"
    face = face + [0, -0.001, 0]
    needle = body(A, pointer, face, 0.002)
    UsdPhysics.MassAPI(needle).CreateDiagonalInertiaAttr(Gf.Vec3f(3e-7, 3e-7, 1e-8))
    block(A, pointer + "/Needle", (0, 0, 0.012), (0.0008, 0.0005, 0.024), red)
    joint(A, I + "/DialDrive", base, pointer, face - pivot, rot((0, 1, 0), 0), "Y", False, (-175, 175), 0.001, 0.0002, 0.03)


def name_of(p):
    if p.startswith(ARM + "/LiftEye"):
        return "lift_eye"
    if p.startswith(PLATE + "/Spoke") and "/" in p[len(PLATE) + 1:]:
        spoke, element = p[len(PLATE) + 1:].split("/", 1)
        if element.startswith("Wiper/"):
            return "index_wiper" + spoke[-1]
        if element == "EndCapCol":
            return "index_cap" + spoke[-1]
    for key, path in [("plunger", TIP), ("indicator_arm", ARM), ("spindle", PLATE),
                     ("guard", ROOT + "/Guard"), ("stand", ROOT + "/Stand"), ("bench", ROOT + "/Bench")]:
        if p.startswith(path): return key
    for i in range(4):
        if p.startswith(C +f"/Pad{i}/"): return f"pad{i}"
        screw = C + f"/Screw{i}/"
        if p.startswith(screw):
            element = p[len(screw):]
            if element.startswith("DustShield"):
                return f"shield{i}"
            if element.startswith("Side") and element.split("/")[-1] == "GuideCol":
                return f"guide{i}_{element[4]}"
            return f"screw{i}"
    return None


def CAMERAS(spec):
    return {"overview": MAIN_CAM, "dial_and_index": BENCH_CAMERA,
            "dial": ((0.625, -0.238, 1.064), (0.625, -0.036, 1.052), 54.0),
            "socket": ((0.50, -0.065, 1.25), (0.50, 0, 1.077), 55.0),
            "face": ((0.57, -0.28, 1.06), (0.505, -0.005, 1.035), 52.0)}


def pip_focus(env):
    return env.focus if env.focus is not None else env.spec["center"]


def public_inventory(open_set=True):
    return [{"id": "T00", "name": "stock fingers", "stroke_mm": [0, 80]},
            {"id": "printer", "name": "PA12 and TPU95A printer", "print_time_s": 60}]


def rocker_drive(angle):
    return -PARK + 5.0 if angle > PARK * 0.5 else -5.0


def bearing_target(angle):
    detent = round(angle / 90.0) * 90.0
    return detent if abs(angle - detent) < 4.0 else angle


def _state(env):
    st = getattr(env, "_metrology", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        paths = [PLATE, ARM, TIP] + [C +f"/Pad{i}" for i in range(4)]
        paths += [C +f"/Screw{i}" for i in range(4)]
        views = []
        for j, path in enumerate(paths):
            v = SingleRigidPrim(prim_path=path, name=f"metrology{j}")
            v.initialize()
            views.append(v)
        st = env._metrology = {"views": views, "bearing": 0.0, "raw": 0.0, "turns": [0.0] * 4,
                            "feeds": [0.0] * 4, "last_targets": {}}
    return st


def _drive(env, path, axis, target, eps=0.001):
    st = _state(env)
    last = st["last_targets"].get(path)
    if last is None or abs(last - target) > eps:
        d = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(path), axis)
        d.GetTargetPositionAttr().Set(float(target))
        st["last_targets"][path] = target


def measure(env):
    st = _state(env)
    poses = [v.get_world_pose() for v in st["views"]]
    p, R = poses[0][0], _quat_R(poses[0][1])
    raw = math.degrees(math.atan2(R[0, 2], R[2, 2]))
    st["bearing"] += (raw - st["raw"] + 180.0) % 360.0 - 180.0
    st["raw"] = raw
    _drive(env, C + "/Bearing", "angular", bearing_target(st["bearing"]))
    ap, ar = poses[1][0], _quat_R(poses[1][1])
    angle = math.degrees(math.atan2(ar[2, 1], ar[1, 1]))
    _drive(env, I + "/Pivot", "angular", rocker_drive(angle))
    travel = ((ar.T @ (poses[2][0] - ap)) - TIP_LOCAL)[2]
    reading = (travel + 0.003) * 1000 + env.spec["zero_mm"]
    _drive(env, I + "/DialDrive", "angular", max(-170, min(170, 50.0 * reading)), 0.03)
    st["tip_back_y"] = float(poses[2][0][1] + TIP_R)
    screw_feed(env, poses, R)
    loads = []
    inward = []
    for i in range(4):
        a = i * 90.0 + (env.spec["land_skew_deg"] if i % 2 == 0 else 0)
        outward = R @ ry(a)[:, 2]
        s = outward @ (poses[3 + i][0] - p) - LAND
        net = env.contact_tick.get(f"cover|pad{i}", {}).get("net", [0.0, 0.0, 0.0])
        # The pair impulse acts on the cover. Only compression dents this land.
        inward.append(round(max(0.0, -float(outward @ net)) / 8.0, 4))
        target = st["feeds"][i] - PRELOAD / PAD_K
        _drive(env, C +f"/Spring{i}", "linear", target, 0.0000003)
        loads.append(round(max(0.0, (s - target) * PAD_K), 3))
        _drive(env, C +f"/Magnifier{i}", "linear", min(0.014, loads[-1] * 0.00055), 0.00001)
    return {"index_deg": round(st["bearing"], 4), "arm_deg": round(angle, 4),
            "reading_mm": round(reading, 4), "pad_N": loads, "land_N": inward, "screw_deg": [round(a, 3) for a in st["turns"]]}


def on_contact_wants(a, b):
    # A two-finger squeeze matters for part damage and for the final release.
    return (a.startswith("tool:") or b.startswith("tool:")) and any(
        part in ("cover", "plunger", "lift_eye", "indicator_arm", "spindle", "guard")
        or part.startswith(("index_wiper", "index_cap", "guide", "shield", "pad", "screw"))
        for part in (a, b))


def on_contact(env, a, b, points):
    # Both fingers share one tool name in the wrist and contact records.
    # For a two-finger tool, accumulate each link's impulse separately.
    tool = a if a.startswith("tool:") else b
    if tool != "tool:T00" and len(env.groups[tool[5:]]["roots"]) != 2:
        return
    step = env.world.current_time_step_index
    if getattr(env, "_finger_step", None) == step:
        return
    env._finger_step = step
    from pxr import PhysicsSchemaTools
    totals = _state(env).setdefault("finger_impulses", {})
    headers, data = env.sim_if.get_contact_report()
    for header in headers:
        if not header.num_contact_data:
            continue
        paths = [str(PhysicsSchemaTools.intToSdfPath(c)) for c in (header.collider0, header.collider1)]
        n0, n1 = map(env.name_of, paths)
        if not on_contact_wants(n0, n1):
            continue
        tool_path = paths[0] if n0.startswith("tool:") else paths[1]
        link = next((finger for finger in ("panda_leftfinger", "panda_rightfinger")
                     if "/" + finger + "/" in tool_path), None)
        if link is None:
            continue
        pair = "|".join(sorted((n0, n1)))
        impulse = totals.setdefault(pair, {}).setdefault(link, np.zeros(3))
        sign = 1 if n0 < n1 else -1
        start = header.contact_data_offset
        for j in range(start, start + header.num_contact_data):
            v = data[j].impulse
            impulse += sign * np.array([v[0], v[1], v[2]])


def measured_forces(env, row):
    from robodiy_sim.env import DT, LOG_EVERY
    fingers = _state(env).pop("finger_impulses", {})
    for pair, contact in env.contact_tick.items():
        pushes = fingers.get(pair, {})
        if len(pushes) == 2:
            for impulse in pushes.values():
                force = impulse / (DT * LOG_EVERY)
                row["finger_contact_N"] = max(row.get("finger_contact_N", 0.0), float(np.linalg.norm(force)))
                yield pair, force
        else:
            yield pair, np.asarray(contact.get("net", [0, 0, 0])) / LOG_EVERY


def extra_state(env):
    m = measure(env)
    # Detect contact before its force is rounded for the public record.
    m["bore_contact"] = env.contact_tick.get("cover|plunger", {}).get("force_max_N", 0.0) > 0
    p, q = env.parts["cover"].get_world_pose()
    R = _quat_R(q)
    rear_y = env.spec["center"][1] + 0.0041
    rim_gaps, front_faces = [], []
    for i in range(4):
        radial = ry(i * 90.0 + 45.0) @ np.array([0.0, 0.0, 0.040])
        rim = p + R @ radial
        rear = rim[1] + R[1, 1] * 0.0025 + 0.0015
        front_faces.append(rim[1] - R[1, 1] * 0.0025 - 0.0015)
        rim_gaps.append(round(1000.0 * (rear_y - rear), 4))
    m["rim_gaps_mm"] = rim_gaps
    m["park_clear_mm"] = round(1000.0 * (min(front_faces) - _state(env)["tip_back_y"]), 4)
    # The plunger is nearly vertical at the stop. Project each pair impulse onto its transverse plane.
    axis = _quat_R(_state(env)["views"][1].get_world_pose()[1])[:, 2]
    transverse = 0.0
    m["eye_lift_N"] = 0.0
    m["shield_axial_N"] = [0.0] * 4
    m["guide_outward_N"] = [0.0] * 16
    m["index_wiper_N"] = [0.0] * 4
    m["index_cap_N"] = [0.0] * 4
    screws = _state(env)["views"][7:11]
    for pair, force in measured_forces(env, m):
        a, b = pair.split("|")
        if "plunger" in (a, b):
            transverse += float(np.linalg.norm(force - axis * (axis @ force)))
        # net is the impulse-derived push on the lexically first body.
        if b.startswith(("tool:", "robot:")):
            part, sign = a, 1
        elif a.startswith(("tool:", "robot:")):
            part, sign = b, -1
        else:
            continue
        force = sign * force
        if part == "lift_eye":
            m["eye_lift_N"] += abs(float(axis @ force))
        elif part.startswith("index_wiper"):
            m["index_wiper_N"][int(part[-1])] += math.hypot(force[0], force[2])
        elif part.startswith("index_cap"):
            m["index_cap_N"][int(part[-1])] += max(0.0, float(force[1]))
        elif part.startswith("shield"):
            i = int(part[-1])
            normal = _quat_R(screws[i].get_world_pose()[1])[:, 2]
            m["shield_axial_N"][i] += max(0.0, -float(normal @ force))
        elif part.startswith("guide"):
            i, k = map(int, part[5:].split("_"))
            R = _quat_R(screws[i].get_world_pose()[1])
            normal = (R[:, 1], -R[:, 0], -R[:, 1], R[:, 0])[k]
            m["guide_outward_N"][4*i + k] += max(0.0, float(normal @ force))
    m["stem_side_N"] = round(transverse, 4)
    record_overload(env, m)
    return m


# Keep the original stripe bit assignments. Lands and stem have no stripe.
DAMAGE_CHANNELS = (
    [("lift eye", 12.0)]
    + [(f"jaw {i} shield", 14.0) for i in range(4)]
    + [(f"jaw {i} guide {k}", 4.0) for i in range(4) for k in range(4)]
    + [(f"jaw {i} land", 21.0) for i in range(4)]
    + [("stylus", 5.0)]
    + [(f"index {i} wiper", 1.5) for i in range(4)]
    + [(f"index {i} cap", 12.0) for i in range(4)]
)


def record_overload(env, row):
    values = ([row["eye_lift_N"]] + row["shield_axial_N"] + row["guide_outward_N"]
              + row["land_N"] + [row["stem_side_N"]] + row["index_wiper_N"] + row["index_cap_N"])
    st = _state(env)
    previous, older = st.get("load_history", (None, None))
    st["load_history"] = (values, previous)
    latched = st.get("overload", 0)
    current = latched
    if older is not None:
        for j, (part, limit) in enumerate(DAMAGE_CHANNELS):
            # A reading within half a hundredth of a newton resolves to the limit.
            if current & (1 << j):
                continue
            load = sorted((older[j], previous[j], values[j]))[1]
            if load > limit + 0.005:
                current |= 1 << j
                env.event("first_overload", part=part, median_N=round(load, 4), limit_N=limit)
    if current != latched:
        marks = [(1, ARM + "/Overload")]
        for i in range(4):
            jaw_bits = (1 << (i+1)) | (15 << (5+4*i))
            marks.append((jaw_bits, PLATE + f"/Boss{i}/Overload"))
            marks.append(((1 << (26+i)) | (1 << (30+i)), PLATE + f"/Spoke{i}/Overload"))
        for mask, path in marks:
            if (current & mask) and not (latched & mask):
                UsdGeom.Imageable(env.stage.GetPrimAtPath(path)).MakeVisible()
        st["overload"] = current
    row["overload_bits"] = current


def privileged_observation(env):
    m = measure(env)
    c = np.array(env.spec["center"])
    angle = m["arm_deg"]
    top = (-round(m["index_deg"] / 90.0)) % 4
    mouth, quat = _state(env)["views"][7 + top].get_world_pose()
    mr = _quat_R(quat)
    return {"objects": {"cover": env.part_state("cover")}, "fixtures": {
        "center": c.tolist(), "front_index_y": float(c[1] - 0.035), "index_radius": R_INDEX,
        "index_deg": m["index_deg"], "eye_xyz": (c + PIVOT + rx(angle) @ EYE).tolist(),
        "arm_deg": angle, "dial_mm": m["reading_mm"], "pad_N": m["pad_N"],
        "screw_deg": m["screw_deg"], "top_socket": {"jaw": top, "mouth": mouth.tolist(),
        "flat_yaw_deg": math.degrees(math.atan2(mr[1, 0], mr[0, 0])), 
        "across_flats": 0.007, "rim_above_mouth": 0.016}}}
