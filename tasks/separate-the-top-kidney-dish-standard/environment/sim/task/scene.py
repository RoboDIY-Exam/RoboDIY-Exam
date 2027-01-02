TASK_ID = "separate-the-top-kidney-dish"
TITLE = "Separate the top kidney dish"
GOAL = "Vent the nested stack, transfer just the top dish and latch it on the receiving stand."
LEVEL = "hard"
import math
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
from robodiy_sim import author as S

ROOT = S.ROOT
Z = TABLE_Z = 0.86
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0, -0.45, 0, -2.25, 0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.96, -1.06, 1.66), (0.3, 0.025, 1.21), 25)
PIP_OFF = (0.18, -0.18, 0.135)
PIP_FOCAL = 32
FAST_CONTACTS = True
IK_SMOOTH = True


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.8, 0.8], "z": [TABLE_Z, TABLE_Z + 0.7]}


def CAMERAS(spec):
    return {
        "overview": MAIN_CAM,
        "index_panel": ((.85, -.12, 1.04), (.55, -.12, .915), 32),
        "keeper_panel": ((.98, .14, 1.05), (.61, .14, .929), 23),
        "detail": ((0.49, -0.34, TABLE_Z + 0.39), (0.42, -0.08, TABLE_Z + 0.02), 37),
        "overhead": ((0.46, 0.015, TABLE_Z + 0.68), (0.46, 0, TABLE_Z), 27),
    }


def add_lights(A, spec):
    return S.add_rect_lights(
        A,
        [
            ("Main", (0.4, -0.4, 2), (0.9, 0.7), 1700.0, 5800.0),
            ("Fill", (1, 0.7, 1.6), (0.6, 0.6), 800.0, 5800.0),
        ],
        (0.47, -0.06, 0.86),
    )


def name_of(path):
    if path.endswith("/RackCollider"):
        return "rack"
    if "/Bench" in path:
        return "bench"
    if "/Fixtures/" in path:
        return "fixture"
    if path.startswith(ROOT + "/TrayWall"):
        return "tray"
    return None


def public_inventory(open_set=True):
    return [
        {
            "id": "T00",
            "name": "stock fingers",
            "kind": "parallel_jaw",
            "notes": "Franka Hand, 0-80 mm opening",
        },
        {"id": "printer", "form": "open-set 3D printer"},
    ]


def pip_focus(env):
    if env.tool == "T00" and env.tcp()[2] < TABLE_Z + 0.065:
        return env.tcp()
    return np.array(env.part_state(MAIN)["pos"]) + [0, 0, 0.019]


def privileged_observation(env):
    s = env.spec
    fixtures = {
        "source_xy": s["source_xy"],
        "fixture_yaw": s["fixture_yaw"],
        "worktop_z": TABLE_Z,
        "tray_half": s["tray_half"],
    }
    objects = {n: env.part_state(n) for n in PARTS}
    fixtures["dock_sites"] = s["dock_sites"]
    fixtures.update(s["dimensions"])
    fixtures["follower_centres_xy"] = [world_xy(s, xy) for xy in SEPARATOR_SITES]
    fixtures["follower_face_z"] = TABLE_Z + HEAD_Z
    fixtures["keeper_offset"] = list(KEEPER_SITE)
    fixtures["keeper_bridge_z"] = TABLE_Z + KEEPER_Z
    st = getattr(env, "_dish_service", {})
    fixtures["follower_travel_m"] = [round(10000 * d) / 10000 for d in st.get("strokes", [0., 0., 0.])]
    fixtures["keeper_travel_m"] = round(10000 * st.get("travel", 0.)) / 10000
    # The two externally visible dial stems travel with their respective tongues.
    fixtures["end_dials_m"] = [round(v, 4) for v in st.get("end_rise", [0., 0.])]
    fixtures["index_flags"] = [st.get("index_site") == i for i in range(3)]
    fixtures["end_strain_lamps"] = [st.get("lamps", {}).get(n, "") for n in END_NAMES]
    fixtures["fork_heights_z"] = [TABLE_Z + END_Z, TABLE_Z + END_Z + FORK_PITCH]
    fixtures["vent_flags"] = [bool(st.get("gap")) and st.get("index_site") == i for i in range(3)]
    fixtures["shoe_rise_m"] = round(st.get("shoe_rise", 0.), 4)
    fixtures["pocket_pickup_light"] = st.get("floor_on", False)
    fixtures["index_strain_lamp"] = st.get("index_lamp", "")
    fixtures["pad_strain_lamp"] = st.get("lamps", {}).get("KeeperFloor", "")
    return {"objects": objects, "fixtures": fixtures}


from scipy.spatial import ConvexHull

N = 32
HEIGHT = 0.03
RIM_T = 0.0015
PITCH = 0.0065
MASS = 0.075
NAMES = ("bottom", "middle", "top")
TABLE_Z = 0.86
STACK_XY = (0.43, -0.12)
RACK_SIZE = (0.175, 0.095, 0.012)
RACK_Z = TABLE_Z + RACK_SIZE[2]
SEAT_XY = .012
SEAT_Z = .0025
POSE_MARGIN = .00025


def outline():
    angle = np.arange(N) * 2 * np.pi / N
    x = np.cos(angle)
    y = np.sin(angle) - 0.64 * np.exp(-((x / 0.4) ** 2))
    y = (y - (y.min() + y.max()) / 2) / np.ptp(y)
    return np.column_stack((0.075 * x, 0.07 * y))


def cells(wall_factor=1.0):
    """One radial sector at a time. Only the floor spans the centre."""
    xy = outline()

    def ring(pair, scale, z):
        return [[*scale * p, z] for p in pair]

    for i in range(N):
        pair = xy[[i, (i + 1) % N]]
        base = ring(pair, 0.67, 0)
        inside = ring(pair, 0.67 - 0.036 * wall_factor, 0.0008)
        shoulder = ring(pair, 0.94, HEIGHT - RIM_T)
        inner_scale = 0.94 - 0.04 * wall_factor
        inner_lip = ring(pair, inner_scale, HEIGHT - RIM_T)
        yield ("Floor", i, np.array([[0, 0, 0], *base, [0, 0, 0.0008], *inside]))
        yield ("Wall", i, np.array([*base, *inside, *shoulder, *inner_lip]))
        yield (
            "Rim",
            i,
            np.array(
                [
                    *inner_lip,
                    *ring(pair, 1, HEIGHT - RIM_T),
                    *ring(pair, inner_scale, HEIGHT),
                    *ring(pair, 1, HEIGHT),
                ]
            ),
        )


def triangles(vertices):
    hull = ConvexHull(vertices)
    faces = hull.simplices.copy()
    for face, normal in zip(faces, hull.equations[:, :3]):
        a, b, c = vertices[face]
        if np.dot(np.cross(b - a, c - a), normal) < 0:
            face[1], face[2] = (face[2], face[1])
    return faces


def author_dish(stage, path, position):
    from pxr import Gf, UsdGeom, UsdPhysics, Vt

    dish = UsdGeom.Xform.Define(stage, path)
    dish.AddTranslateOp().Set(Gf.Vec3d(*position))
    body = dish.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(body)
    UsdPhysics.MassAPI.Apply(body).CreateMassAttr(MASS)
    for kind, index, vertices in cells():
        mesh = UsdGeom.Mesh.Define(stage, f"{path}/{kind}{index:02}")
        faces = triangles(vertices)
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(vertices.astype("float32")))
        mesh.CreateFaceVertexCountsAttr([3] * len(faces))
        mesh.CreateFaceVertexIndicesAttr(faces.flatten().tolist())
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateDisplayColorAttr([(0.56, 0.61, 0.65)])
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")
    return body


PARTS = {n: f"{ROOT}/{n.title()}Dish" for n in NAMES}
SEALABLE = dict.fromkeys(PARTS, True)
MAIN = "top"
MECH = ROOT + "/DishMechanisms"
DECLARED_JOINTS = [MECH + "/"]
SEPARATOR_SITES = ((-.050, -.061), (.050, -.061), (.050, .061))
HEAD_Z = .052
KEEPER_SITE = (.091, .013)
KEEPER_Z = .0485
TOE_X = -.011
TOE_OFFSET = .025
TOE_SIZE = (.019, .012, .0036)
KEEPER_PLAY = .0014
SNAP = .0035
FLOOR_Z = .0045  # neutral pocket pad, above the keeper bridge
INDEX_RATE = 980.
INDEX_PRELOAD = .00035
PAD_RATE = 300.
PAD_PRELOAD = .001
BACK_RATE = 450.
LIP_BEND = .0016
RETURN_DEPTH = .0008
WARNING_FRACTION = .55
PEEL_RATE = 620.
BLADE_RATE = 1200.
FORK_PITCH = .017
END_Z = .046  # underside height above the worktop
END_NAMES = ("EndMinus", "EndPlus")
KEEPER_LINKS = tuple(ROOT + "/" + name + "/" for name in ("Keeper", "KeeperShoe", "KeeperFloor", "KeeperLip"))


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    xy = (np.array(STACK_XY) + rng.uniform(-0.026, 0.026, 2)).tolist()
    s = dict(
        seed=int(seed),
        robot_base=[0, 0, TABLE_Z + 0.012],
        worktop_z=TABLE_Z,
        station=dict(center_xy=[0.12, -0.6], top_z=TABLE_Z + 0.3, opening=[0.25, 0.15], depth=0.27),
        clear_top_z=TABLE_Z + 0.11,
        source_xy=xy,
        stack_xy=xy,
        rack_top_z=RACK_Z,
        tray_half=[0.0875, 0.0475],
        friction=float(rng.uniform(0.22, 0.28)),
        mass_scale=float(rng.uniform(0.9, 1.1)),
        dimensions=dict(
            rack_top_z=RACK_Z, rack_size=RACK_SIZE, dish_size=[0.15, 0.07, 0.03], rim_thickness=RIM_T
        ),
        part_names=list(PARTS),
    )
    s["fixture_yaw"] = math.radians(float(rng.uniform(-14, 14)))
    s["hidden"] = ["stand_index", "mass_scale", "friction"]
    s["stand_index"] = int(rng.integers(2))
    sites = [[0.05, 0.26 + sign * 0.06] for sign in (-1, 1)]
    s["dock_sites"] = [world_xy(s, p) for p in sites]
    s["destination_local"] = sites[s["stand_index"]]
    s["destination_xy"] = s["dock_sites"][s["stand_index"]]
    s["vent_sector"] = int(rng.integers(3))
    s["peel_throw"] = (.003, .0058, .0086)[int(rng.random() * 3)]
    s["leaf_bend"] = float(rng.uniform(.0028, .0045))
    s["keeper_hand"] = int(rng.choice([-1, 1]))
    s["keeper_throw"] = float(rng.uniform(.012, .023))
    s["keeper_bend"] = float(rng.uniform(.003, .005))
    s["keeper_xy"] = world_xy(s, np.array(s["destination_local"]) + KEEPER_SITE)
    s["bead_line"] = np.column_stack((.95 * outline(), np.full(N, HEIGHT))).tolist()
    s["bead_ink_half_width"] = .0006
    s["seat_tolerances"] = [SEAT_XY + POSE_MARGIN, SEAT_Z + POSE_MARGIN]
    s["toes"] = dict(x=TOE_X, offset=TOE_OFFSET, size=list(TOE_SIZE), top_z=TABLE_Z + KEEPER_Z)
    s["hidden"] += ["vent_sector", "peel_throw", "leaf_bend", "keeper_hand", "keeper_throw", "keeper_bend"]
    # An eccentric mounting shifts the entire extraction throat. The slide is
    # concealed by the housings, but both spring tips have external dial stems.
    s["throat_offset"] = float(rng.choice([-.007, -.0031, .0031, .007]))
    s["index_depth"] = float(rng.choice([.0014, .0032, .0050]))
    s["pocket_pickup"] = float(rng.choice([.004, .0078, .0116]))
    s["hidden"] += ["throat_offset", "index_depth", "pocket_pickup"]
    # Two ground lands form a replaceable cam insert. Each can rise or fall.
    s["cam_lands"] = rng.choice([-.002, .002], size=2).tolist()
    # A replaceable tail insert has its own hand, grind and station along the rail.
    # Leave a level runout for the over-centre snap on even the shortest keeper.
    s["tail_end"] = s["keeper_throw"] - float(rng.uniform(.0006, .0013))
    s["tail_start"] = max(.0088, s["tail_end"] - float(rng.uniform(.0037, .0045)))
    s["tail_rise"] = float(rng.choice([-1, 1]) * rng.uniform(.0025, .0031))
    s["pawl_bend"] = float(rng.uniform(.00070, .00130))
    s["floor_bend"] = float(rng.uniform(.00084, .00156))
    s["hidden"] += ["cam_lands", "tail_start", "tail_end", "tail_rise", "pawl_bend", "floor_bend"]
    # The fork slots are staggered. Either hand can be fitted at the upper lip.
    s["peel_bend"] = float(rng.uniform(.00049, .00091))
    s["end_bend"] = float(rng.uniform(.00070, .00130))
    stagger = rng.uniform(.0049, .0078) * rng.choice([-1, 1])
    s["exit_offset"] = float(s["throat_offset"] + stagger)
    s["hidden"] += ["peel_bend", "end_bend", "exit_offset"]
    return s


def author_stack(A, spec):
    from pxr import PhysxSchema, UsdShade, UsdPhysics

    support = A.pmat("support", 0.5, 0.4)
    steel = A.pmat("dish_contact", spec["friction"] * 4 / 3, spec["friction"])
    for name, center, size, color in [
        ("Bench", (0.3, 0, TABLE_Z - 0.02), (1.2, 0.94, 0.04), (0.42, 0.44, 0.46)),
        ("Rack", (*spec["rack_xy"], RACK_Z - RACK_SIZE[2] / 2), RACK_SIZE, (0.14, 0.43, 0.47)),
    ]:
        A.box(f"{ROOT}/{name}", center, size, A.mat(name, color), 0.001)
        A.collider_box(f"{ROOT}/{name}Collider", center, size, support, offset=0.00015)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (8, 8, 0.05), support)
    # A dispenser holds the stack between side cheeks with a central access
    # slot on each side. The raised guides are static, independent of the dishes.
    x, y = spec["stack_xy"]
    guide = A.mat("Dispenser", (0.15, 0.35, 0.38))
    for end in (-1, 1):
        for side in (-1, 1):
            name = f"{ROOT}/Guide{end+1}_{side+1}"
            centre = (x + end * 0.0435, y + side * 0.043, TABLE_Z + 0.031)
            size = (0.073, 0.010, 0.062)
            A.box(name, centre, size, guide, 0.0006)
            A.collider_box(name + "Collider", centre, size, support, offset=0.00015)
    for i, name in enumerate(NAMES):
        prim = author_dish(A.stage, PARTS[name], (*spec["stack_xy"], TABLE_Z + 0.0001 + i * PITCH))
        UsdPhysics.MassAPI(prim).GetMassAttr().Set(MASS * spec["mass_scale"])
        PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
        rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        rb.CreateSolverPositionIterationCountAttr(32)
        rb.CreateSolverVelocityIterationCountAttr(8)
        rb.CreateSleepThresholdAttr(0.0)
        for child in prim.GetChildren():
            px = PhysxSchema.PhysxCollisionAPI.Apply(child)
            px.CreateContactOffsetAttr(0.00012)
            px.CreateRestOffsetAttr(0.0)
            UsdShade.MaterialBindingAPI.Apply(child).Bind(steel, materialPurpose="physics")


def world_xy(s, offset):
    """Convert drawing coordinates on the fixture to the robot's world axes."""
    a = s["fixture_yaw"]
    c, t = math.cos(a), math.sin(a)
    x, y = s["source_xy"]
    u, v = offset
    return [x + c * u - t * v, y + t * u + c * v]


def orient_fixture(stage, s):
    """Rotate each free root and each world attachment once, before reset."""
    angle = math.degrees(s["fixture_yaw"])
    rotation = Gf.Rotation(Gf.Vec3d(0, 0, 1), angle)
    pivot = Gf.Vec3d(*s["source_xy"], 0)
    turn = Gf.Matrix4d(1).SetRotate(rotation)
    turn.SetTranslateOnly(pivot - rotation.TransformDir(pivot))
    # The bench, station and robot stay fixed. Local child frames rotate with their bodies.
    for prim in stage.GetPrimAtPath(ROOT).GetChildren():
        name = prim.GetName()
        if name in ("Ground", "Bench", "BenchCollider", "Looks", "Joints"):
            continue
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            tr = prim.GetAttribute("xformOp:translate")
            tr.Set(turn.Transform(tr.Get()))
            UsdGeom.Xformable(prim).AddOrientOp().Set(Gf.Quatf(rotation.GetQuat()))
        elif name == "Fixtures" or prim.IsA(UsdGeom.Gprim):
            # Static meshes may already have their own local rotation and scale.
            if name == "Fixtures":
                UsdGeom.Xform.Define(stage, prim.GetPath())
            xf = UsdGeom.Xformable(prim)
            ops = xf.GetOrderedXformOps()
            op = xf.AddTransformOp(opSuffix="fixture")
            op.Set(turn)
            xf.SetXformOpOrder([op, *ops])


def slide(A, name, p, axis, travel, stiffness, target=0.0, parent=None):
    """Prismatic spring in the fixture frame, relative to the world or its moving bridge."""
    joint = UsdPhysics.PrismaticJoint.Define(A.stage, MECH + "/" + name)
    joint.CreateBody1Rel().SetTargets([Sdf.Path(ROOT + "/" + name)])
    joint.CreateAxisAttr(axis)
    joint.CreateLocalPos0Attr(Gf.Vec3f(*map(float, p)))
    if parent:
        joint.CreateBody0Rel().SetTargets([Sdf.Path(ROOT + "/" + parent)])
        joint.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
    else:
        joint.CreateLocalRot0Attr(A.stage.GetPrimAtPath(ROOT + "/" + name).GetAttribute("xformOp:orient").Get())
    joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    joint.CreateLowerLimitAttr(travel[0])
    joint.CreateUpperLimitAttr(travel[1])
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(float(stiffness))
    drive.CreateDampingAttr(5.)
    drive.CreateTargetPositionAttr(target)


def service_hardware(A, s):
    """Build in world space after rotating the original stack and stand."""
    angle = s["fixture_yaw"]
    rotation = Gf.Quatf(math.cos(angle / 2), 0, 0, math.sin(angle / 2))
    dark = A.mat("KeeperHousing", (.12, .23, .27))
    steel = A.mat("SpringSteel", (.50, .62, .65))
    white = A.mat("WitnessIvory", (.95, .94, .68))
    blue = A.mat("IndexBlue", (.05, .48, .98))
    amber = A.mat("FlexAmber", (1., .43, .015))
    red = A.mat("FaultRed", (.86, .018, .012))
    rubber = A.pmat("GuideBearing", .30, .25)

    def frame(path, p, dynamic):
        if dynamic:
            prim = S.rigid(A, path, p, 0, .018)
            UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-5, 1e-5, 1e-5))
        else:
            prim = A.xform(path, p).GetPrim()
        UsdGeom.Xformable(prim).AddOrientOp().Set(rotation)

    def piece(path, xyz, size, mat):
        A.box(path, xyz, size, mat, .0003)
        A.collider_box(path + "Col", xyz, size, rubber, offset=.00015)

    def indicators(path, xyz):
        for key, mat, height in (("Amber", amber, 0), ("Red", red, .0005)):
            pos = (xyz[0], xyz[1], xyz[2] + height)
            lamp = A.box(path + "/" + key, pos, (.012, .007, .001), mat, .0002)
            UsdGeom.Imageable(lamp).MakeInvisible()

    def strain_panel(name, position):
        # A remote annunciator on the outer edge stays in sight with a hand
        # over the spring. Both the front and top of its lens are visible.
        path = ROOT + "/" + name
        frame(path, position, False)
        height = position[2] - TABLE_Z
        A.box(path + "/Post", (0, 0, -height/2), (.006, .009, height), steel, .0005)
        A.box(path + "/Case", (0, 0, 0), (.010, .031, .024), dark, .001)
        for key, mat in (("Amber", amber), ("Red", red)):
            lens = A.box(path + "/" + key, (.0035, 0, .003),
                         (.005, .024, .020), mat, .0006)
            UsdGeom.Imageable(lens).MakeInvisible()

    strain_panel("IndexPanel", [*world_xy(s, (.120, 0)), TABLE_Z + .050])
    for i, site in enumerate(SEPARATOR_SITES):
        name = "Leaf" + str(i)
        p = [*world_xy(s, site), TABLE_Z + HEAD_Z]
        body, housing = ROOT + "/" + name, ROOT + "/" + name + "Housing"
        frame(body, p, True)
        frame(housing, p, False)
        # A recessed follower at each edge station drives the shielded peel cam.
        piece(body + "/Follower", (0, 0, -.002), (.008, .008, .004), white)
        for side in (-1, 1):
            piece(housing + f"/Side{side+1}", (side*.008, 0, -.004),
                  (.005, .024, .024), dark)
            piece(housing + f"/End{side+1}", (0, side*.0095, -.004),
                  (.011, .008, .024), dark)
        flag = A.box(housing + "/IndexFlag", (.008, 0, .0088), (.005, .010, .001),
                     blue, .0002)
        UsdGeom.Imageable(flag).MakeInvisible()
        vent_flag = A.box(housing + "/VentFlag", (-.008, 0, .0088), (.005, .010, .001),
                          A.mat("VentGreen", (.04, .95, .24)), .0002)
        UsdGeom.Imageable(vent_flag).MakeInvisible()
        direction = -1 if site[1] > 0 else 1
        piece(housing + "/Bracket", (0, direction*.012, -.025), (.020, .025, .014), steel)
        indicators(housing, (0, direction*.0095, .0086))
        working = i == s["vent_sector"]
        slide(A, name, p, "Z", (-.012, 0.), INDEX_RATE if working else 5100, INDEX_PRELOAD if working else .0001)

    # Two head-stripper tongues rest on lower stops. The underside of whichever
    # tongue overlaps the bead is lifted by the real dish collider.
    for side, name in zip((-1, 1), END_NAMES):
        p = [*world_xy(s, (side * .097, .0132)), TABLE_Z + END_Z]
        body, housing = ROOT + "/" + name, ROOT + "/" + name + "Housing"
        frame(body, p, True)
        frame(housing, p, False)
        strain_panel(name + "Panel", [*world_xy(s, (.120, side*.035)), TABLE_Z + .050])
        # A folded fork on one flexure. Both fingers transmit load to the
        # same stem. The lower finger clears the taper at the upper station.
        for level, offset in enumerate((s["throat_offset"], s["exit_offset"])):
            reach = .097 - (.075 + .00165 + side * offset)
            piece(body + f"/Tongue{level}", (-side * reach/2, 0, level*FORK_PITCH+.00035),
                  (reach, .018, .0007), steel)
        piece(housing + "/Post", (side*.0045, 0, -.012),
              (.008, .024, .048), dark)
        A.box(body + "/DialStem", (0, 0, .013), (.002, .014, .024), white, .0002)
        A.box(housing + "/ZeroLine", (side*.003, 0, .025),
              (.004, .017, .0006), white, .0001)
        indicators(housing, (side*.005, 0, .0127))
        flag = A.box(housing + "/Pickup", (side*.0045, -.008, .0127),
                     (.008, .006, .001), blue, .0002)
        UsdGeom.Imageable(flag).MakeInvisible()
        slide(A, name, p, "Z", (0., .012), 490.)

    # The wet film transmits tension between the nested floors; nesting contact
    # still determines the rest height. The first open peel cam admits air.
    joint = UsdPhysics.Joint.Define(A.stage, MECH + "/WetFilm")
    joint.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["middle"])])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["top"])])
    joint.CreateCollisionEnabledAttr(True)
    limit = UsdPhysics.LimitAPI.Apply(joint.GetPrim(), "transZ")
    limit.CreateLowAttr(-.030)
    limit.CreateHighAttr(PITCH)

    u, v = s["destination_local"]
    p = [*world_xy(s, (u + KEEPER_SITE[0], v + KEEPER_SITE[1])), TABLE_Z + KEEPER_Z]
    strain_panel("PadPanel", [*world_xy(s, (u+KEEPER_SITE[0]+.046, v+KEEPER_SITE[1])), p[2]+.014])
    body, housing = ROOT + "/Keeper", ROOT + "/KeeperHousing"
    frame(body, p, True)
    frame(housing, p, False)
    # The rim passes between two toes in neutral. Either lateral stroke
    # brings a toe over the narrow end. One side of the cam has a blind stop.
    floor = ROOT + "/KeeperFloor"
    lip = ROOT + "/KeeperLip"
    shoe = ROOT + "/KeeperShoe"
    frame(shoe, p, True)
    frame(floor, p, True)
    frame(lip, p, True)
    # The crossing web is beside the recessed pocket. The pointed driver
    # passes between two spring lips to reach the inset, backed drive faces.
    piece(body + "/Web", (-.0064, 0, -.0045), (.0024, .026, .009), steel)
    for side in (-1, 1):
        piece(body + f"/Wing{side+1}", (.002, side*.0235, -.0018), (.019, .023, .0036), steel)
        piece(body + f"/Toe{side+1}", (TOE_X, side*TOE_OFFSET, -TOE_SIZE[2]/2), TOE_SIZE, steel)
        # Split dust wipers cover the buried cheeks. The soft pile offers
        # negligible resistance beside the metal edges and has no collider.
        A.box(shoe + f"/Wiper{side+1}", (0, side*.00415, .00685),
              (.0105, .0057, .0004), dark, .0001)
        # Keep a straight bearing face through ordinary rollback of the
        # loaded return spring while the controller picks up the next move.
        top = FLOOR_Z - s["pocket_pickup"] + .0019
        piece(shoe + f"/DriveFace{side+1}", (-.0005, side*.0051, top-.0025),
              (.010, .0036, .005), steel)
        piece(lip + f"/EntryLip{side+1}", (0, side*.0079, .0038),
              (.009, .0042, .006), white)
    piece(floor + "/Pad", (0, 0, FLOOR_Z-.00065), (.0078, .0062, .0013), white)
    # The cartridge rides a roller on an enclosed, replaceable two-land track.
    # The bridge still carries the retaining toes at a constant elevation.
    frame_path = housing + "/CamCover"
    piece(frame_path, (.025, 0, -.005), (.015, .086, .003), dark)
    piece(housing + "/CamSide", (.0317, 0, -.020), (.0016, .086, .028), dark)
    for sign in (-1, 1):
        piece(housing + f"/CamEnd{sign+1}", (.025, sign*.042, -.020), (.015, .002, .028), dark)
    A.box(housing + "/SpindleBrush", (.018, 0, -.020), (.001, .082, .027), dark)
    A.box(shoe + "/WitnessStem", (.014, 0, -.002), (.0013, .003, .032), steel)
    bearing = A.pmat("CamRoller", .015, .01, combine="min")
    # The slide is guided internally. Its spindle passes through the inner side
    # of the cover and touches the track through a rounded rolling contact.
    roller = UsdGeom.Sphere.Define(A.stage, shoe + "/Roller")
    roller.CreateRadiusAttr(.0015)
    roller.AddTranslateOp().Set(Gf.Vec3d(.025, 0, -.0185))
    A.make_collider(roller.GetPrim(), bearing, offset=.0001)
    A.box(shoe + "/Spindle", (.014, 0, -.0185), (.024, .002, .002), steel)
    land1, land2 = s["cam_lands"]
    middle = land1 + land2
    end = middle + s["tail_rise"]
    stations = [(-.041, 0.), (.003, 0.), (.0058, land1), (.0086, middle),
                (s["tail_start"], middle), (s["tail_end"], end), (.041, end)]
    for j, ((u, hu), (v, hv)) in enumerate(zip(stations, stations[1:])):
        pts = [[x, s["keeper_hand"]*y, h] for x in (.0215, .0285)
               for y, top in ((u, hu), (v, hv)) for h in (-.034, top-.020)]
        rail = A.hull(housing + f"/CamLand{j}", pts, steel)
        A.make_collider(rail, bearing, offset=.0001)
    # A moving witness edge and fixed millimetre graduations share a sight plane.
    A.box(shoe + "/Witness", (.015, 0, .014), (.004, .006, .0006), white, .0001)
    for mm in range(-7, 8):
        A.box(housing + f"/Graduation{mm+7}", (.018, 0, .014+.001*mm),
              (.001, .080, .00025), steel if mm else white, .00005)
    slide(A, "KeeperShoe", (0, 0, 0), "Z", (-.009, .009), 15., -.010, "Keeper")
    # Pad depth and lip bend are relative to the moving cartridge.
    slide(A, "KeeperFloor", (0, 0, 0), "Z", (-.017, 0.), PAD_RATE, PAD_PRELOAD, "KeeperShoe")
    slide(A, "KeeperLip", (0, 0, 0), "Y", (-.008, .008), 620., parent="KeeperShoe")
    for name, offset in (("KeeperFloor", -.016), ("KeeperLip", .016)):
        panel = ROOT + "/" + name + "Housing"
        frame(panel, p, False)
        indicators(panel, (.0078, offset, .0164))
        if name == "KeeperFloor":
            flag = A.box(panel + "/Pickup", (.0078, offset-.008, .0164),
                         (.009, .006, .001), blue, .0002)
            UsdGeom.Imageable(flag).MakeInvisible()
    for side in (-1, 1):
        piece(housing + f"/Rail{side+1}", (side*.0078, 0, .0083), (.004, .109, .015), dark)
    piece(housing + "/Pedestal", (.0125, 0, -.025), (.013, .112, .040), dark)
    indicators(housing, (.0078, 0, .0164))
    slide(A, "Keeper", p, "Y", (-.037, .037), 180.)


def set_spring(env, name, target=None, stiffness=None):
    drive = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH + "/" + name), "linear")
    if target is not None:
        drive.GetTargetPositionAttr().Set(float(target))
    if stiffness is not None:
        drive.GetStiffnessAttr().Set(float(stiffness))


def extra_state(env):
    from isaacsim.core.prims import SingleRigidPrim

    s = env.spec
    if not hasattr(env, "_dish_service"):
        views = {}
        for name in ("Leaf0", "Leaf1", "Leaf2", "Keeper", "KeeperShoe", "KeeperFloor", "KeeperLip", *END_NAMES):
            view = SingleRigidPrim(prim_path=ROOT + "/" + name, name="dish_" + name)
            view.initialize()
            views[name] = view
        env._dish_service = dict(views=views, vent=False, caught=False,
                                 gap=False, blade_loaded=False, retained=False, damage=set(), lamps={}, recent={}, index_site=None, armed=False, returned=False, pawl_stop=False, floor_on=False, floor_stiff=False)
    st = env._dish_service
    # A released spring may still oscillate. Only contact on the moving body
    # transmits service load; a contact on its stationary housing cannot load it.
    loaded_bodies = {
        body[len(ROOT)+1:].split("/", 1)[0]
        for pair, contact in env.contact_tick.items()
        if env._contact_row(contact).get("N", 0.) > .001
        for body in pair.split("|") if body.startswith(ROOT + "/")
    }

    # Side load reaches the bridge through the cartridge guide. Exclude the
    # roller/track and other internal reactions while the arm is withdrawn.
    keeper_loaded = any(
        env._contact_row(contact).get("N", 0.) > .001
        and any(body.startswith(KEEPER_LINKS) for body in pair.split("|"))
        and any(body.startswith(("tool:", "robot:")) or body in PARTS for body in pair.split("|"))
        for pair, contact in env.contact_tick.items()
    )

    def display(path, state):
        for color in ("Red", "Amber"):
            lamp = UsdGeom.Imageable(env.stage.GetPrimAtPath(path + "/" + color))
            if color == state:
                lamp.MakeVisible()
            else:
                lamp.MakeInvisible()

    def mark(name, strain, panel=None):
        if not (keeper_loaded if name == "Keeper" else name in loaded_bodies):
            strain = 0.
        # Flex bands are calibrated to the allowable bending displacement.
        # A three-sample median rejects isolated solver excursions.
        readings = st["recent"].setdefault(name, [])
        readings.append(strain)
        del readings[:-3]
        if len(readings) == 3 and sorted(readings)[1] >= 1. and name not in st["damage"]:
            st["damage"].add(name)
            env.event("permanent_set", element=name, bend_fraction=round(strain, 3))
        old = st["lamps"].get(name, "")
        warning = strain >= WARNING_FRACTION or (panel is not None and old == "Amber" and strain > .20)
        state = "Red" if name in st["damage"] else "Amber" if warning else ""
        if old != state:
            if state == "Amber":
                env.event("flex_warning", element=name, bend_fraction=round(strain, 3))
            display(ROOT + "/" + name + "Housing", state)
            st["lamps"][name] = state
            if panel:
                display(ROOT + "/" + panel, state)
                if panel == "IndexPanel":
                    st["index_lamp"] = state
        return strain

    strokes = []
    for i in range(3):
        name = "Leaf" + str(i)
        depth = TABLE_Z + HEAD_Z - float(st["views"][name].get_world_pose()[0][2])
        strokes.append(depth)
        if i != s["vent_sector"]:
            mark(name, max(0., depth) / s["leaf_bend"])
        elif not st["returned"]:
            if depth >= s["index_depth"] and st["index_site"] is None:
                st["index_site"] = i
                UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + "/" + name + "Housing/IndexFlag")).MakeVisible()
                env.event("pawl_pickup", sector=i)
            shoulder = s["index_depth"]
            at_stop = depth >= shoulder
            if at_stop != st["pawl_stop"]:
                st["pawl_stop"] = at_stop
                # Match force at first touch. The pawl adds stiffness only
                # in compression, so an unloaded slide returns freely.
                target = -shoulder + INDEX_RATE*(shoulder + INDEX_PRELOAD)/1150 if at_stop else INDEX_PRELOAD
                set_spring(env, name, target=target, stiffness=1150 if at_stop else INDEX_RATE)
            strain = mark(name, max(0., depth - shoulder) / s["pawl_bend"], "IndexPanel")
            if strain >= WARNING_FRACTION and not st["armed"]:
                st["armed"] = True
                env.event("separator_indexed", sector=i)
            if st["index_site"] is not None and not st["armed"] and depth <= RETURN_DEPTH:
                st["index_site"] = None
                UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + "/" + name + "Housing/IndexFlag")).MakeInvisible()
            if st["armed"] and depth <= RETURN_DEPTH:
                st["returned"] = True
                set_spring(env, name, target=.0008, stiffness=PEEL_RATE)
                env.event("separator_pawl_reset", sector=i)
        else:
            # Green shows entry into the seam. The blade must still flex
            # around the bead before the air passage stays open.
            shoulder = s["peel_throw"]
            gap = depth >= shoulder or st["vent"]
            if gap != st["gap"]:
                st["gap"] = gap
                flag = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + "/" + name + "Housing/VentFlag"))
                if gap:
                    flag.MakeVisible()
                    env.event("blade_pickup", sector=i)
                else:
                    flag.MakeInvisible()
            if not st["retained"]:
                if st["vent"] and depth <= shoulder:
                    # The return pawl lands on the retaining flat. Keep the
                    # force continuous on the loaded stroke to avoid a jump.
                    st["retained"] = True
                    set_spring(env, name, target=-shoulder + .018*9.81/BLADE_RATE, stiffness=BLADE_RATE)
                elif gap != st["blade_loaded"]:
                    st["blade_loaded"] = gap
                    target = -shoulder + PEEL_RATE*(shoulder + .0008)/BLADE_RATE if gap else .0008
                    set_spring(env, name, target=target, stiffness=BLADE_RATE if gap else PEEL_RATE)
            strain = mark(name, max(0., depth - shoulder) / s["peel_bend"], "IndexPanel")
            if not st["vent"] and strain >= WARNING_FRACTION:
                st["vent"] = True
                env.stage.GetPrimAtPath(MECH + "/WetFilm").GetAttribute("physics:jointEnabled").Set(False)
                env.event("film_vented", sector=i)

    end_rise = [max(0., float(st["views"][name].get_world_pose()[0][2]) - TABLE_Z - END_Z)
                for name in END_NAMES]
    for name, rise in zip(END_NAMES, end_rise):
        mark(name, rise / s["end_bend"], name + "Panel")
        # The stem operates a low-travel switch. Its repeatable release
        # point makes the small proof displacement legible from a camera.
        was_on = st["lamps"].get(name + "Pickup", False)
        is_on = rise > .00010 if was_on else rise >= .00030
        if is_on != was_on:
            flag = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + "/" + name + "Housing/Pickup"))
            if is_on:
                flag.MakeVisible()
            else:
                flag.MakeInvisible()
            st["lamps"][name + "Pickup"] = is_on
    st["end_rise"] = end_rise

    angle = s["fixture_yaw"]
    bridge_pos, bridge_quat = st["views"]["Keeper"].get_world_pose()
    travel = np.dot(bridge_pos[:2] - s["keeper_xy"], [-math.sin(angle), math.cos(angle)])
    shoe_pos = st["views"]["KeeperShoe"].get_world_pose()[0]
    st["shoe_rise"] = float(shoe_pos[2] - bridge_pos[2])
    floor_depth = float(shoe_pos[2] - st["views"]["KeeperFloor"].get_world_pose()[0][2])
    lip_delta = st["views"]["KeeperLip"].get_world_pose()[0][:2] - bridge_pos[:2]
    lip_travel = float(np.dot(lip_delta, [-math.sin(angle), math.cos(angle)]))
    shoulder = s["pocket_pickup"]
    on_shoulder = floor_depth >= shoulder
    if on_shoulder != st["floor_stiff"]:
        st["floor_stiff"] = on_shoulder
        # Preserve spring force at contact with the buried backing leaf.
        target = -shoulder + PAD_RATE*(shoulder+PAD_PRELOAD)/BACK_RATE if on_shoulder else PAD_PRELOAD
        set_spring(env, "KeeperFloor", target=target, stiffness=BACK_RATE if on_shoulder else PAD_RATE)
    floor_on = floor_depth >= shoulder - (.00025 if st["floor_on"] else 0.)
    if floor_on != st["floor_on"]:
        st["floor_on"] = floor_on
        flag = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + "/KeeperFloorHousing/Pickup"))
        if floor_on:
            flag.MakeVisible()
        else:
            flag.MakeInvisible()
    mark("KeeperFloor", max(0., floor_depth - shoulder) / s["floor_bend"], "PadPanel")
    mark("KeeperLip", abs(lip_travel) / LIP_BEND)
    direction = s["keeper_hand"]
    along = float(travel * direction)
    # The stop is a bending leaf on the blind side and at the far end of
    # the live cam. Both deflect before they yield permanently.
    bend = max(0., -along - KEEPER_PLAY, along - s["keeper_throw"] - SNAP)
    mark("Keeper", bend / s["keeper_bend"])
    # The leading cam spring seats the roller against the downhill component
    # of the pad load. A second, softer spring takes over beyond its lead-in.
    if bend > 0.:
        target = -KEEPER_PLAY if along < 0 else s["keeper_throw"] + SNAP
        spring = (target*direction, 4400.)
    elif st["caught"]:
        spring = ((s["keeper_throw"] + SNAP)*direction, 180.)
    elif along <= 0.:
        spring = (0., 180.)
    elif along < .003:
        spring = (0., 1350.)
    else:
        spring = (-.003*(1350.-180.)/180.*direction, 180.)
    if spring != st.get("keeper_spring"):
        set_spring(env, "Keeper", target=spring[0], stiffness=spring[1])
        st["keeper_spring"] = spring

    top = env.part_state("top")["pos"]
    on_rack = "rack|top" in env.contact_tick and env._contact_row(env.contact_tick["rack|top"]).get("N", 0.) > .001
    seat_xy, seat_z = s["seat_tolerances"]
    aligned = (math.dist(top[:2], s["destination_xy"]) <= seat_xy and
               abs(top[2] - RACK_Z) <= seat_z)
    if on_rack and aligned and along >= s["keeper_throw"] and not st["caught"]:
        st["caught"] = True
        set_spring(env, "Keeper", target=direction*(s["keeper_throw"] + SNAP))
        env.event("keeper_over_centre")
    elif st["caught"] and not on_rack and not aligned:
        st["caught"] = False
        st["keeper_spring"] = None
        env.event("keeper_unloaded")
    st["travel"] = float(travel)
    st["strokes"] = strokes
    return dict(film_vented=st["vent"], keeper_caught=st["caught"], keeper_travel=float(travel),
                keeper_pose=dict(pos=bridge_pos.tolist(), quat_wxyz=bridge_quat.tolist()),
                keeper_shoe_rise=st["shoe_rise"], keeper_floor_depth=floor_depth, keeper_lip_travel=lip_travel,
                separator_travel=strokes, end_rise=end_rise, pawl_returned=st["returned"], damage=sorted(st["damage"]))


def clinic(A):
    """Visual-only equipment repair room, outside the working envelope."""
    enamel = A.mat("ClinicEnamel", (0.71, 0.79, 0.79))
    teal = A.mat("ClinicTeal", (0.048, 0.30, 0.33))
    steel = A.mat("BrushedHandles", (0.33, 0.42, 0.46))
    blue = A.mat("SterilePack", (0.18, 0.54, 0.74))

    def box(name, xyz, size, mat):
        A.box("/World/Clinic/" + name, xyz, size, mat, 0.003)

    box("Floor", (0, 0, -0.005), (6, 6, 0.012), steel)
    for index, side in enumerate((-1, 1)):
        box(f"Wall{index}", (0, side * 2, 1.55), (5, 0.05, 3.1), enamel)
        box(f"Rail{index}", (0, side * 1.96, 1.16), (5, 0.03, 0.12), teal)
        box(f"End{index}", (side * 2.45, 0, 1.55), (0.05, 4, 3.1), enamel)
        for leg in (-1, 1):
            box(
                f"Leg{index}_{leg+1}",
                (0.34 + leg * 0.51, side * 0.40, (TABLE_Z - 0.04) / 2),
                (0.065, 0.065, TABLE_Z - 0.04),
                steel,
            )
    for i in range(5):
        x = (i - 2) * 0.54
        box(f"Cabinet{i}", (x, -1.67, 0.45), (0.53, 0.53, 0.9), teal)
        for j in range(3):
            h = 0.20 + j * 0.27
            box(f"Drawer{i}_{j}", (x, -1.39, h), (0.51, 0.024, 0.25), enamel)
            box(f"Handle{i}_{j}", (x, -1.36, h + 0.05), (0.18, 0.032, 0.017), steel)
        box(f"Bin{i}", (x, -1.65, 1.02), (0.38, 0.31, 0.16), blue if i % 2 else teal)
        box(f"Label{i}", (x, -1.49, 1.03), (0.16, 0.012, 0.06), enamel)
    box("Counter", (0, -1.65, 0.92), (2.76, 0.62, 0.04), steel)
    box("Top", (0, 0, 3.10), (5, 4, 0.04), enamel)


def trim(A, s):
    """Non-colliding details parented to the corresponding parts."""
    silver = A.mat("SatinSteel", (0.65, 0.72, 0.76))
    teal = A.mat("MedicalBlue", (0.03, 0.34, 0.46))
    for n in NAMES:
        for child in A.stage.GetPrimAtPath(PARTS[n]).GetChildren():
            UsdShade.MaterialBindingAPI.Apply(child).Bind(silver if "Rim" in child.GetName() else teal)
    # Painted strip on the rolled bead. Use the graded polyline as its centre.
    # Mitre each corner so both edges stay a constant distance from each segment.
    line = np.array(s["bead_line"])
    line[:, 2] += .00004  # keep the paint clear of the coplanar silver face
    edges = np.roll(line[:, :2], -1, axis=0) - line[:, :2]
    normals = edges[:, [1, 0]] * [1, -1] / np.linalg.norm(edges, axis=1)[:, None]
    mitres = normals + np.roll(normals, 1, axis=0)
    offset = mitres * (s["bead_ink_half_width"] / (mitres * normals).sum(axis=1))[:, None]
    inner, outer = line.copy(), line.copy()
    inner[:, :2] -= offset
    outer[:, :2] += offset
    faces = [(i, N+i, N+(i+1)%N, (i+1)%N) for i in range(N)]
    A.mesh(PARTS["top"] + "/BeadStripe", np.vstack((inner, outer)), faces,
           A.mat("BeadInk", (.008, .012, .016)))
    x, y = s["rack_xy"]
    A.box(ROOT + "/StandGrip", (x, y - 0.0478, TABLE_Z + 0.006), (0.080, 0.001, 0.008), silver, 0.0004)


def build_scene(A, spec, backdrop=True):
    local = dict(spec)
    local["destination_xy"] = (np.array(spec["source_xy"]) + spec["destination_local"]).tolist()
    local["rack_xy"] = local["destination_xy"]
    author_stack(A, local)
    trim(A, local)
    orient_fixture(A.stage, spec)
    service_hardware(A, spec)
    S.add_station(A, spec, cabinet=True)
    if backdrop:
        clinic(A)
    return {"seed": spec["seed"]}
