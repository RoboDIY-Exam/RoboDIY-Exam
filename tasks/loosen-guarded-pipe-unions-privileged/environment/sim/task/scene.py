"""Two independently seated union nuts. The joints model rotation, without axial feed."""

import math

import numpy as np

ROOT = "/World/Cell"
TASK_ID = "loosen-guarded-pipe-unions-standard"
TITLE = "Loosen guarded pipe unions"
GOAL = "Loosen both pipe unions by one full turn each without overloading the manifold, then withdraw."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
TABLE_Z, BASE_Z = 0.70, 0.76
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.55, -1.45, 1.55), (0.36, 0.02, 0.98), 27.0)
PIP_OFF, PIP_FOCAL = (0.05, -0.08, 0.24), 42.0
MECH_A, MECH_B = ROOT + "/UnionA", ROOT + "/UnionB"
PARTS = {"union_a": MECH_A + "/Nut", "union_b": MECH_B + "/Nut"}
SEALABLE = {"union_a": False, "union_b": False}
DECLARED_JOINTS = [MECH_A + "/ThreadJoint", MECH_B + "/ThreadJoint"]
IK_SMOOTH = True
# Aggregate all collision-shape impulses for a body pair, rather than the largest
# individual hull. Guarded motion and protected-force checks use the same signal.
FAST_CONTACTS = True


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    x = float(rng.uniform(0.427, 0.433))
    y = float(rng.uniform(-0.002, 0.002))

    def fitting(side, flats):
        return {
            "axis_xy": [x, side * 0.115 + y],
            "af": flats,
            "height": 0.012,
            "top_z": 0.913,
            "yaw_deg": float(rng.uniform(-25.0, 25.0)),
            "thread_hand": str(rng.choice(["left", "right"])),
            "friction_Nm": float(rng.uniform(0.35, 0.65)),
        }

    return {
        "seed": int(seed),
        "robot_base": [0.0, 0.0, BASE_Z],
        "worktop_z": TABLE_Z,
        "clear_top_z": 1.02,
        "pipe_radius": 0.006,
        "pipe_top_z": 1.65,
        "guard_inner_radius": 0.032,
        "guard_outer_radius": 0.039,
        "guard_rim_z": float(rng.uniform(0.966, 0.970)),
        "station": {
            "center_xy": [0.06, 0.60],
            "top_z": BASE_Z + 0.30,
            "opening": [0.28, 0.22],
            "depth": 0.27,
        },
        "unions": {"union_a": fitting(-1, 0.026), "union_b": fitting(1, 0.030)},
        "hidden": ["unions.*.thread_hand", "unions.*.friction_Nm"],
    }


def CAMERAS(spec):
    return {
        "wide": MAIN_CAM,
        "well_a": ((0.475, -0.18, 1.235), (0.43, -0.115, 0.91), 42.0),
        "well_b": ((0.475, 0.05, 1.235), (0.43, 0.115, 0.91), 42.0),
        "side": ((0.89, -0.88, 1.14), (0.43, 0.0, 0.94), 40.0),
    }


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.75, 0.85], "z": [TABLE_Z, 1.48]}


def _hull(A, path, poly, z0, z1, mat, pm=None):
    prim = A.hull(path, [[x, y, z] for z in (z0, z1) for x, y in poly], mat)
    if pm is not None:
        A.make_collider(prim, pm, 0.0004)
    return prim


def _nut(A, name, u, spec):
    """Six convex wall sectors leave a real central bore around the fixed pipe."""
    from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
    from robodiy_sim import author as S

    stage = A.stage
    mech = MECH_A if name == "union_a" else MECH_B
    body = PARTS[name]
    x, y = u["axis_xy"]
    z = u["top_z"]
    root = UsdGeom.Xform.Define(stage, mech)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    art = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim())
    art.CreateEnabledSelfCollisionsAttr(False)
    art.CreateSolverPositionIterationCountAttr(64)
    art.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(mech + "/Base", (x, y, z - 0.025)).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mass = UsdPhysics.MassAPI.Apply(base)
    mass.CreateMassAttr(0.5)
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fixed = UsdPhysics.FixedJoint.Define(stage, mech + "/FixToWorld")
    fixed.CreateBody1Rel().SetTargets([mech + "/Base"])
    fixed.CreateLocalPos0Attr().Set(Gf.Vec3f(x, y, z - 0.025))
    fixed.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    S.rigid(A, body, (x, y, z), u["yaw_deg"], 0.05)
    mi = UsdPhysics.MassAPI.Apply(stage.GetPrimAtPath(body))
    mi.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-5, 1e-5, 1e-5))
    metal = A.mat("UnionBrass", (0.73, 0.49, 0.18), 0.32, 0.82)
    pm = A.pmat("union_steel", 0.4, 0.35)
    # Inner hex has 16 mm across flats; the pipe is 12 mm diameter. The declared
    # joint maintains the axis. No collider fills the bore.
    for k in range(6):
        angle = math.radians(k * 60)
        n = np.array([math.cos(angle), math.sin(angle)])
        t = np.array([-n[1], n[0]])
        outer, inner = u["af"] / 2, 0.008
        poly = [
            outer * n - outer / math.sqrt(3) * t,
            outer * n + outer / math.sqrt(3) * t,
            inner * n + inner / math.sqrt(3) * t,
            inner * n - inner / math.sqrt(3) * t,
        ]
        _hull(A, body + f"/Wall{k}", poly, -u["height"], 0.0, metal, pm)
    mark = A.mat("WitnessPaint", (0.92, 0.16, 0.05), 0.55)
    A.box(body + "/Witness", (u["af"] / 2 - 0.0015, 0.0, 0.00015), (0.002, 0.007, 0.0003), mark, 0.00005)
    joint = UsdPhysics.RevoluteJoint.Define(stage, mech + "/ThreadJoint")
    joint.CreateBody0Rel().SetTargets([mech + "/Base"])
    joint.CreateBody1Rel().SetTargets([body])
    joint.CreateAxisAttr("Z")
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0.025))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), u["yaw_deg"]).GetQuat()
    joint.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    joint.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    joint.CreateCollisionEnabledAttr(False)
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(0.0)
    drive.CreateDampingAttr(100.0)
    drive.CreateMaxForceAttr(u["friction_Nm"])
    drive.CreateTargetVelocityAttr(0.0)
    lo, hi = (-0.3, 7200.0) if u["thread_hand"] == "right" else (-7200.0, 0.3)
    joint.CreateLowerLimitAttr(lo)
    joint.CreateUpperLimitAttr(hi)
    PhysxSchema.PhysxJointAPI.Apply(joint.GetPrim()).CreateMaxJointVelocityAttr(720.0)


def build_scene(A, spec, backdrop=True):
    from robodiy_sim import author as S

    pm = A.pmat("fixture", 0.5, 0.4)
    floor = A.mat("FloorConcrete", (0.42, 0.44, 0.43), 0.85)
    A.box(ROOT + "/Room/Floor", (0.3, 0.0, -0.008), (5.0, 5.0, 0.016), floor, 0.002)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (12.0, 12.0, 0.05), pm)
    if backdrop:
        wall = A.mat("WallPaint", (0.73, 0.76, 0.72), 0.8)
        A.box(ROOT + "/Room/Wall", (-0.85, 0.0, 1.4), (0.12, 5.0, 2.8), wall, 0.002)
        A.box(
            ROOT + "/Room/Stripe",
            (-0.787, 0.0, 0.95),
            (0.005, 5.0, 0.10),
            A.mat("SafetyBlue", (0.10, 0.30, 0.50), 0.6),
            0.001,
        )
    bench = A.texmat(
        "BenchSteel", "ambientCG/Metal009_2K-JPG", "Metal009_2K-JPG", color=(0.6, 0.64, 0.66), uv=(3, 3)
    )
    frame = A.mat("FrameGreen", (0.11, 0.25, 0.21), 0.55, 0.25)
    A.box(ROOT + "/Bench/Top", (0.57, 0.0, TABLE_Z - 0.02), (0.82, 1.06, 0.04), bench, 0.003)
    A.collider_box(ROOT + "/Bench/TopCol", (0.57, 0.0, TABLE_Z - 0.02), (0.82, 1.06, 0.04), pm)
    for x in (0.21, 0.93):
        for y in (-0.47, 0.47):
            A.box(
                ROOT + f"/Bench/Leg{x}{y}".replace(".", "p").replace("-", "m"),
                (x, y, 0.34),
                (0.055, 0.055, 0.68),
                frame,
                0.003,
            )
    yellow = A.mat("PedestalYellow", (0.82, 0.58, 0.06), 0.5)
    A.box(ROOT + "/Pedestal", (0, 0, BASE_Z / 2), (0.30, 0.30, BASE_Z), yellow, 0.005)
    A.collider_box(ROOT + "/PedestalCol", (0, 0, BASE_Z / 2), (0.30, 0.30, BASE_Z), pm)
    S.add_station(
        A, spec, floor_z=0.0, base_color=(0.18, 0.21, 0.23), stripe=(0.92, 0.65, 0.05), cabinet=True
    )
    pipe = A.mat("PipeSteel", (0.40, 0.48, 0.52), 0.3, 0.8)
    paint = A.mat("GuardBlue", (0.12, 0.32, 0.45), 0.55, 0.25)
    for name, u in spec["unions"].items():
        x, y = u["axis_xy"]
        z0, z1 = TABLE_Z, spec["pipe_top_z"]
        prim = A.prism(
            ROOT + f"/Pipe/{name}/Riser", (x, y, (z0 + z1) / 2), spec["pipe_radius"], z1 - z0, pipe, 32
        )
        A.make_collider(prim, pm, 0.0004)
        # Service wells physically block the native hand. The small front window
        # is an inspection opening, not a missing collision wall.
        S.ring_colliders(
            A,
            ROOT + f"/Guard/{name}/Well",
            (x, y),
            spec["guard_inner_radius"],
            spec["guard_outer_radius"],
            0.893,
            spec["guard_rim_z"],
            pm,
            n=48,
            skip=lambda a: abs((a + 90.0 + 180.0) % 360.0 - 180.0) < 20.0,
            visual_mat=paint,
        )
        S.ring_colliders(
            A, ROOT + f"/Guard/{name}/Seat", (x, y), 0.009, 0.039, 0.893, 0.900, pm, n=24, visual_mat=pipe
        )
        sleeve = A.prism(ROOT + f"/Guard/{name}/Sleeve", (x, y, 0.7965), 0.029, 0.193, paint, 32)
        A.make_collider(sleeve, pm, 0.0004)
        _nut(A, name, u, spec)
    # The header is above the task workspace, so the pipe has no accessible end.
    header = A.prism(
        ROOT + "/Pipe/Header",
        (spec["unions"]["union_a"]["axis_xy"][0], 0.0, spec["pipe_top_z"]),
        0.011,
        0.31,
        pipe,
        32,
        axis="Y",
    )
    A.make_collider(header, pm, 0.0004)
    return {"mechanism": "Revolute seat stops and friction without axial feed"}


def add_lights(A, spec):
    from robodiy_sim import author as S

    return S.add_rect_lights(
        A,
        [
            ("Key", (1.0, -1.2, 2.4), (1.5, 1.2), 2200.0, 5200.0),
            ("Fill", (-0.4, 0.9, 2.0), (1.1, 1.0), 1400.0, 5800.0),
            ("Top", (0.5, 0.0, 2.6), (1.4, 0.7), 1800.0, 4800.0),
        ],
        (0.5, 0.0, 0.95),
        dome=(S.TEX + "/university_workshop_2k.hdr", 850.0, 25.0),
    )


def name_of(path):
    if "/Pipe/" in path:
        return "pipe"
    if "/Guard/" in path:
        return "guard"
    if "/Base" in path:
        return "fixture"
    if "/Bench/" in path:
        return "bench"
    if "/Pedestal" in path:
        return "pedestal"
    return None


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def extra_state(env):
    states = getattr(env, "_nut_turns", None)
    if states is None:
        states = env._nut_turns = {}
    result = {}
    for name in PARTS:
        yaw = _yaw(env.part_state(name)["quat_wxyz"])
        state = states.setdefault(name, {"prev": yaw, "angle": 0.0})
        state["angle"] += (yaw - state["prev"] + 180.0) % 360.0 - 180.0
        state["prev"] = yaw
        result[name + "_rotation_deg"] = round(state["angle"], 4)
    return result


def hud(env):
    states = getattr(env, "_nut_turns", {})
    return "Measured turns: " + " | ".join(name + f" {s['angle']:+.0f} deg" for name, s in states.items())


def privileged_observation(env):
    objects = {}
    for name, u in env.spec["unions"].items():
        state = env.part_state(name)
        objects[name] = {
            "top_center_xyz": np.round(state["pos"], 6).tolist(),
            "quat_wxyz": np.round(state["quat_wxyz"], 6).tolist(),
            "across_flats_m": u["af"],
            "height_m": u["height"],
            "note": "Two opposing flats are perpendicular to local x.",
        }
    return {
        "objects": objects,
        "fixtures": {
            k: env.spec[k]
            for k in ["guard_inner_radius", "guard_rim_z", "pipe_radius", "pipe_top_z", "station"]
        },
    }


def public_inventory(open_set=True):
    return [
        {"id": "T00", "name": "stock fingers", "kind": "parallel_jaw", "notes": "0-80 mm opening"},
        {"id": "printer", "name": "3D printer", "kind": "flange_tool or finger_pair"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    tcp = np.asarray(env.tcp())
    name = min(
        PARTS, key=lambda n: float(np.linalg.norm(np.asarray(env.part_state(n)["pos"])[:2] - tcp[:2]))
    )
    return env.part_state(name)["pos"]


def post_build(H, spec):
    """Measure all robot links, including forearm contacts outside the tool."""
    from pxr import UsdPhysics, PhysxSchema

    measured = []
    for i in range(8):
        path = "/World/Franka/panda_link" + str(i)
        prim = H["stage"].GetPrimAtPath(path)
        if prim.IsValid() and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
            measured.append(path)
    return {"robot_link_contact_reports": measured}
