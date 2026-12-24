"""Brake service stand. SI world coordinates, local shop dimensions in mm."""

import math
import numpy as np

TASK_ID = "reattach-the-brake-noodle"
TITLE = "Reattach the brake noodle"
GOAL = "Seat the bent cable guide in the swinging brake holder and leave it engaged after release."
LEVEL = "hard"
FAST_CONTACTS = True
ROOT = "/World/Cell"
RIG = ROOT + "/Brake"
JOINTS = RIG + "/Joints"
PARTS = {
    name: RIG + "/" + name for name in ("left", "right", "holder", "guide", "wire")
}
SEALABLE = dict.fromkeys(PARTS, False)
DECLARED_JOINTS = [JOINTS]
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.87, -1.04, 1.46), (0.275, -0.02, 1.075), 41.0)
PIP_OFF = (-0.057, -0.167, 0.079)
PIP_FOCAL = 51.0
BT = 0.864
OPEN = 2.9
LENGTH = 0.0444
GUIDE = np.array([3.250675213, 0, 2.804385284])
REST_Y = -0.0832083756
MASS = dict(left=0.072, right=0.072, holder=0.012, guide=0.018, wire=0.00070)
PALETTE = dict(
    left=(0.08, 0.27, 0.39),
    right=(0.08, 0.27, 0.39),
    holder=(0.93, 0.38, 0.08),
    guide=(0.75, 0.82, 0.85),
    wire=(0.55, 0.59, 0.63),
    rim=(0.13, 0.15, 0.17),
    stand=(0.22, 0.31, 0.33),
    bench=(0.56, 0.51, 0.41),
)


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    return dict(
        seed=int(seed),
        task=TASK_ID,
        robot_base=[0, 0, BT + 0.008],
        clear_top_z=1.07,
        station=dict(
            center_xy=[-0.02, -0.60], top_z=BT + 0.32, opening=[0.25, 0.22], depth=0.27
        ),
        origin=[
            round(float(rng.uniform(0.38, 0.42)), 5),
            round(float(rng.uniform(-0.04, 0.04)), 5),
            1.0,
        ],
        stop_deg=round(float(rng.uniform(34, 36)), 3),
        preload_N=round(float(rng.uniform(2, 7.5)), 3),
        hidden=["preload_N"],
    )


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.8, 0.85], "z": [0.86, 1.56]}


def rotate_y(deg, xyz):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    x, y, z = xyz
    return np.array([c * x + s * z, y, -s * x + c * z])


def poses(spec):
    origin = np.asarray(spec["origin"])
    r = origin + [0.034, 0, -0.1]
    left = origin + [-0.040, 0, -0.1]
    guide = origin + GUIDE * 0.001
    tip = guide + rotate_y(math.degrees(REST_Y), [-0.004, 0, 0])
    span = tip - left - rotate_y(-OPEN, [0, 0, 0.1])
    return dict(
        wire=(tip, math.degrees(math.atan2(-span[2], span[0]))),
        left=(left, -OPEN),
        right=(r, OPEN),
        holder=(r + rotate_y(OPEN, [0, 0, 0.1]), OPEN - spec["stop_deg"]),
        guide=(guide, math.degrees(REST_Y)),
    )


def shapes(include_wire=True):
    """The same convex pieces are consumed by the USD and local dynamics builders."""
    for name in ("left", "right"):
        yield name, "box", ([0, 0, 50], [12, 8, 100])
        yield name, "cylinder", ([0, -4, 100], [0, 4, 100], 6)
    for side in (-1, 1):
        profile = [(-34, -4.5), (-4, -4.5), (0, -2.6), (0, 2.6), (-4, 4.5), (-34, 4.5)]
        yield "holder", "hull", [[x, side * y, z] for x, z in profile for y in (4, 5)]
        yield "holder", "cylinder", ([0, side * 4, 0], [0, side * 5, 0], 2.6)
    r = 2.7
    a = np.linspace(-math.pi / 2, math.acos(1.2 / r), 17)
    ys = np.r_[r * np.cos(a), 1.2]
    zs = np.r_[r * np.sin(a), 4.5]
    for side in (-1, 1):
        for i in range(len(zs) - 1):
            yield (
                "holder",
                "hull",
                [
                    [x, side * y, zs[j]]
                    for j in (i, i + 1)
                    for y in (ys[j], 5)
                    for x in (-35.5, -34)
                ],
            )
    yield (
        "holder",
        "hull",
        [
            [x, y, z]
            for x, z in [(-35.5, -3.1), (-34, -4.5), (-34, -r), (-35.5, -r)]
            for y in (-5, 5)
        ],
    )
    # A 24-sided prism keeps both end caps within the convex hull budget. The maximum
    # radial errors are 0.018 mm at the pilot and 0.030 mm at the shoulder.
    for start, end, radius in ((-4, 0, 2), (0, 3, 3.5)):
        yield (
            "guide",
            "hull",
            [
                [x, radius * math.cos(a), radius * math.sin(a)]
                for x in (start, end)
                for a in np.linspace(0, math.tau, 24, endpoint=False)
            ],
        )
    yield "guide", "cylinder", ([3, 0, 0], [6, 0, 0], 3)
    path = [
        [6 + 12 * math.sin(t), 0, 12 - 12 * math.cos(t)]
        for t in np.linspace(0, math.pi / 2, 13)
    ] + [[18, 0, 33]]
    for a, b in zip(path, path[1:]):
        yield "guide", "capsule", (a, b, 3)
    if include_wire:
        yield "wire", "capsule", ([-1000 * LENGTH + 0.8, 0, 0], [-0.8, 0, 0], 0.8)
    yield "rim", "cylinder", ([-4, -60, -43], [-4, 60, -43], 18)
    yield "stand", "box", ([-3, 0, -131], [140, 145, 10])
    for x in (-40, 34):
        yield "stand", "box", ([x, 0, -115], [13, 24, 22])
    for y in (-51, 51):
        yield "stand", "box", ([-4, y, -93.5], [12, 10, 65])
    yield "bench", "box", ([-150, 0, -161], [1100, 960, 50])


def author_rig(stage, spec):
    from pxr import UsdGeom, UsdPhysics, Gf, UsdShade
    from scipy.spatial import ConvexHull

    try:
        from pxr import PhysxSchema
    except ImportError:
        PhysxSchema = None

    def v(x):
        return Gf.Vec3f(*map(float, x))

    def quat(degrees):
        a = math.radians(degrees) / 2
        return Gf.Quatf(math.cos(a), v([0, math.sin(a), 0]))

    def transform(obj, p):
        obj.AddTranslateOp().Set(Gf.Vec3d(*map(float, p)))

    origin = spec["origin"]
    UsdGeom.Xform.Define(stage, RIG)
    material = UsdShade.Material.Define(stage, RIG + "/Finish")
    pm = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    pm.CreateStaticFrictionAttr(0.22)
    pm.CreateDynamicFrictionAttr(0.22)
    pm.CreateRestitutionAttr(0.0)
    for name, (pos, angle) in poses(spec).items():
        body = UsdGeom.Xform.Define(stage, PARTS[name])
        transform(body, pos)
        body.AddOrientOp().Set(quat(angle))
        prim = body.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim).CreateRigidBodyEnabledAttr(True)
        mass = UsdPhysics.MassAPI.Apply(prim)
        mass.CreateMassAttr(MASS[name])
        if name == "guide":
            mass.CreateCenterOfMassAttr(v([0.013, 0, 0.010]))
        if PhysxSchema:
            rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            rb.CreateSolverPositionIterationCountAttr(128)
            rb.CreateSolverVelocityIterationCountAttr(4)
            rb.CreateSleepThresholdAttr(0.0)
            if name == "wire":
                # Dissipate free spin of the round sliding cable after the eye unloads.
                rb.CreateAngularDampingAttr(8.0)
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
    for i, (name, kind, params) in enumerate(shapes()):
        path = f"{RIG}/{name}/piece{i}"
        offset = np.zeros(3) if name in PARTS else np.array(origin)
        if kind == "box":
            pos, size = np.array(params) * 0.001
            geom = UsdGeom.Cube.Define(stage, path)
            geom.CreateSizeAttr(1.0)
            transform(geom, offset + pos)
            geom.AddScaleOp().Set(v(size))
        elif kind == "hull":
            # Cook hulls in millimetres to preserve the thin bore segments.
            # Apply the unit conversion on the USD mesh transform.
            pts = np.asarray(params)
            hull = ConvexHull(pts)
            faces = hull.simplices.copy()
            for face in faces:
                a, b, c = pts[face]
                if np.dot(np.cross(b - a, c - a), a - pts.mean(0)) < 0:
                    face[:] = face[::-1]
            geom = UsdGeom.Mesh.Define(stage, path)
            geom.AddScaleOp().Set(v([0.001] * 3))
            geom.CreatePointsAttr([v(p) for p in pts])
            geom.CreateFaceVertexCountsAttr([3] * len(faces))
            geom.CreateFaceVertexIndicesAttr(faces.ravel().tolist())
            geom.CreateSubdivisionSchemeAttr("none")
            UsdPhysics.MeshCollisionAPI.Apply(geom.GetPrim()).CreateApproximationAttr(
                "convexHull"
            )
        else:
            a, b, r = params
            a, b = np.array(a) * 0.001, np.array(b) * 0.001
            length = float(np.linalg.norm(b - a))
            geom = (UsdGeom.Cylinder if kind == "cylinder" else UsdGeom.Capsule).Define(
                stage, path
            )
            geom.CreateAxisAttr("Z")
            geom.CreateRadiusAttr(r * 0.001)
            geom.CreateHeightAttr(length)
            transform(geom, offset + (a + b) / 2)
            rot = Gf.Rotation(
                Gf.Vec3d(0, 0, 1), Gf.Vec3d(*map(float, (b - a) / length))
            )
            geom.AddOrientOp().Set(Gf.Quatf(rot.GetQuat()))
        geom.CreateDisplayColorAttr([v(PALETTE[name])])
        prim = geom.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            material, materialPurpose="physics"
        )
        if PhysxSchema:
            col = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            col.CreateContactOffsetAttr(0.00015)
            col.CreateRestOffsetAttr(0.0)

    def joint(cls, label, parent, child, a, b=(0, 0, 0)):
        j = cls.Define(stage, JOINTS + "/" + label)
        if parent:
            j.CreateBody0Rel().SetTargets([PARTS[parent]])
        j.CreateBody1Rel().SetTargets([PARTS[child]])
        j.CreateLocalPos0Attr(v(a))
        j.CreateLocalPos1Attr(v(b))
        j.CreateCollisionEnabledAttr(False)
        return j

    def drive(j, axis, k, d, target):
        api = UsdPhysics.DriveAPI.Apply(j.GetPrim(), axis)
        api.CreateTypeAttr("force")
        api.CreateStiffnessAttr(k)
        api.CreateDampingAttr(d)
        api.CreateTargetPositionAttr(target)

    scale = math.pi / 180
    for name, sign in (("left", -1), ("right", 1)):
        j = joint(UsdPhysics.RevoluteJoint, name, None, name, poses(spec)[name][0])
        j.CreateAxisAttr("Y")
        j.CreateLowerLimitAttr(min(0, sign * OPEN))
        j.CreateUpperLimitAttr(max(0, sign * OPEN))
        drive(
            j,
            "angular",
            4 * scale,
            0.0048 * scale,
            sign * (OPEN + math.degrees(spec["preload_N"] / 40)),
        )
    j = joint(UsdPhysics.RevoluteJoint, "Swing", "right", "holder", [0, 0, 0.1])
    j.CreateAxisAttr("Y")
    j.CreateLowerLimitAttr(-spec["stop_deg"])
    j.CreateUpperLimitAttr(math.degrees(0.35))
    drive(j, "angular", 0, 0.00009 * scale, 0)
    support = joint(UsdPhysics.Joint, "Housing", None, "guide", poses(spec)["guide"][0])
    for ax, k, d, target in (
        ("transX", 25, 1.1, 0),
        ("transY", 65, 1.6, 0),
        ("transZ", 25, 1.1, 0.17658 / 25),
        ("rotX", 0.04 * scale, 0.00018 * scale, 0),
        (
            "rotY",
            0.03 * scale,
            0.00014 * scale,
            math.degrees(REST_Y - 0.17658 * 0.012124 / 0.03),
        ),
        ("rotZ", 0.04 * scale, 0.00018 * scale, 0),
    ):
        drive(support, ax, k, d, target)
    # Free to pivot at the ferrule. The opposite end slides through the arm eye
    # until the cable runs out of slack. The eye cannot push the arms apart.
    joint(UsdPhysics.SphericalJoint, "Tip", "guide", "wire", [-0.004, 0, 0])
    eye = joint(UsdPhysics.Joint, "Wire", "wire", "left", [-LENGTH, 0, 0], [0, 0, 0.1])
    for axis, lo, hi in (
        ("transX", 0.0, 1.0),
        ("transY", 1.0, -1.0),
        ("transZ", 1.0, -1.0),
    ):
        limit = UsdPhysics.LimitAPI.Apply(eye.GetPrim(), axis)
        limit.CreateLowAttr(lo)
        limit.CreateHighAttr(hi)


def build_scene(A, spec, backdrop=True):
    from robodiy_sim import author as S

    from workshop import finishes, room

    author_rig(A.stage, spec)
    finishes(A, RIG, PARTS, shapes(), spec["origin"])
    if backdrop:
        room(A, spec["origin"])
    return {"station": S.add_station(A, spec), "mechanism": RIG}


def add_lights(A, spec):
    from robodiy_sim import author as S

    return S.add_rect_lights(
        A,
        [
            ("Key", (0.72, -0.54, 2.15), (0.95, 0.72), 1730, 5500),
            ("Front", (0.36, -0.94, 1.27), (1.0, 0.53), 1300, 5400),
            ("Fill", (-0.4, -0.3, 1.8), (0.85, 0.65), 950, 6100),
            ("Edge", (0.54, 0.84, 1.82), (0.8, 0.36), 1390, 6100),
        ],
        (0.4, 0, 1.0),
        dome=(S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr", 440.0, 110.0),
    )


def CAMERAS(spec):
    return {
        "overview": (*MAIN_CAM[:2], 24.0),
        "front": ((0.4, -0.35, 1.069), (0.4, 0, 0.982), 34.0),
        "side": ((0.158, 0.213, 1.164), (0.4, 0, 0.998), 41.0),
    }


def pip_focus(env):
    return env.spec["origin"]


def still_views(spec):
    # Use the video aperture. Rescale the fixed views from the live camera aperture.
    center = np.asarray(spec["origin"])
    views = {
        k: (eye, aim, f * 36 / 20.955) for k, (eye, aim, f) in CAMERAS(spec).items()
    }
    return dict(
        views,
        main=MAIN_CAM,
        detail=((center + PIP_OFF).tolist(), center.tolist(), PIP_FOCAL),
    )


def name_of(path):
    for name in ("bench", "stand", "rim"):
        if path.startswith(RIG + "/" + name + "/"):
            return name
    return None


def extra_state(env):
    return {}


def privileged_observation(env):
    return {
        "objects": {k: env.part_state(k) for k in PARTS},
        "fixtures": {
            "origin": env.spec["origin"],
            "station": env.spec["station"],
            "bore_m": 0.0054,
            "slot_m": 0.0024,
            "ferrule_m": 0.004,
        },
    }


def public_inventory(open_set=True):
    return [
        {
            "id": "T00",
            "name": "stock fingers",
            "kind": "parallel_jaw",
            "notes": "Franka Hand, 0-80 mm opening",
        }
    ]
