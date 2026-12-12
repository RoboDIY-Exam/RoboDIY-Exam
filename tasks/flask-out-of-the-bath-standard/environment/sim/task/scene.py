"""Scene module of the RoboDIY Exam task flask-out-of-the-bath.

Take the middle flask out of the hot water bath's clamp and stand it on the cork mat.

A molecular-biology lab. On the bench stands a shaking water bath: a steel tank (300 x 270 mm inside, 250 mm deep) full
of hot water to 200 mm. In it, in a row across the tank, three 250 mL Erlenmeyer flasks stand in spring clamps on the
tank's floor, 85 mm apart; the middle one is to come out. Its clamp holds it until it is pulled
straight up harder than that (hidden: 6-10 N). Beside the bath a cork mat lies on the bench. The water is hot: nothing
of the robot itself may touch the bath or go below the water's surface, and the stock fingers (47 mm below the hand)
cannot reach a flask's neck (80-120 mm under the water's surface) without the hand going in.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or a flask
can touch is a real PhysX collider (the bench, the tank: its floor and walls, the two other flasks, the mat: static;
the flask: its cone, neck and lip, a rigid body); the water and the lab are visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the clamp's grip, a fixed joint world -> flask at its pose,
breakForce = the hidden hold, breakTorque = the hold x 50 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "flask-out-of-the-bath"
TITLE = "Flask out of the bath"
GOAL = "Take the middle flask out of the hot water bath's clamp and stand it on the cork mat."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 105000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · clamp grip = declared joint (its hold hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the clamp holds the flask."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.05, -0.95, 1.40), (0.45, -0.02, 0.95), 30.0)
PIP_OFF = (0.10, -0.16, 0.06)
PIP_FOCAL = 45.0
PARTS = {"flask": ROOT + "/Flask"}
SEALABLE = {"flask": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
CLAMP_J = ROOT + "/Mech/ClampGrip"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

TANK = (0.300, 0.270, 0.250, 0.012, 0.020)     # the bath's tank: inside x, y, deep; its walls; its base under the floor
WATER = 0.200                                 # the water's depth
PITCH = 0.085                                 # the flasks across the tank (y)
FB_R, F_CONE, F_NECK_R, F_TOP, F_LIP = 0.040, 0.100, 0.016, 0.141, (0.019, 0.004)   # a flask: base radius, cone tall, neck radius, neck's top, lip
F_MASS, F_MU = 0.35, 0.30
HOLD = (6.0, 10.0)                            # the clamp's hold (N; hidden)
MAT = (0.060, 0.008)                          # the cork mat: radius, thick
TOL = {"tilt_deg": 3.0, "up_mm": 1.0, "off_mm": 25.0, "spill_deg": 20.0}


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.53 + j(0.010), 0.06 + j(0.010)                             # the bath
    hold = float(rng.uniform(*HOLD))
    mx, my = 0.40 + j(0.012), -0.22 + j(0.012)                            # the mat
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    floor = BT + TANK[4]; rim = floor + TANK[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(rim + 0.06, 5),
        "bath": {"center_xy": r5([bx, by]), "inside": list(TANK[:2]), "floor_z": round(floor, 5), "rim_z": round(rim, 5),
                 "water_z": round(floor + WATER, 5), "wall": TANK[3]},
        "flask": {"pos": r5([bx, by, floor]), "hold_N": round(hold, 3)},
        "others_xy": [r5([bx, by - PITCH]), r5([bx, by + PITCH])],
        "mat": {"center_xy": r5([mx, my]), "top_z": round(BT + MAT[1], 5), "r": MAT[0]},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["flask.hold_N (how hard the clamp holds the flask)"],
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
def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _frustum(r0, r1, z0, z1, n=32, cx=0.0, cy=0.0):
    return [[cx + r * math.cos(a), cy + r * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, n, endpoint=False) for r, z in ((r0, z0), (r1, z1))]


def _slab(A, path, c, sz, look, pm):
    A.box(path, c, sz, look, .003)
    A.collider_box(path + "Col", c, sz, pm)


def _flask_parts(base_xyz=(0.0, 0.0, 0.0)):
    """A flask's convex pieces (its frame at the middle of its base): the cone, the neck, the lip."""
    bx, by, bz = base_xyz
    cone = _frustum(FB_R, F_NECK_R, bz, bz + F_CONE, 32, bx, by)
    neck = _frustum(F_NECK_R, F_NECK_R, bz + F_CONE, bz + F_TOP, 24, bx, by)
    lip = _frustum(F_LIP[0], F_LIP[0], bz + F_TOP, bz + F_TOP + F_LIP[1], 24, bx, by)
    return [("Cone", cone), ("Neck", neck), ("Lip", lip)]


def add_task(A, spec):
    """The water bath (static: its base, floor and walls; the water visual), the two other flasks (static), the cork
    mat (static), the middle flask (a rigid body)."""
    b = spec["bath"]; bx, by = b["center_xy"]; floor = b["floor_z"]; rim = b["rim_z"]
    X, Y, D, W, Bh = TANK; P = ROOT + "/Bath"; pm = A.pmat("bath_steel", .45, .4)
    steel = A.mat("BathSteel", (.74, .75, .77), .25, .9); shell = A.mat("BathShell", (.86, .87, .88), .4, .3)
    _slab(A, P + "/Base", (bx, by, BT + Bh / 2), (X + 2 * W, Y + 2 * W, Bh), shell, pm)
    for name, c, sz in (("WallXm", (bx - X / 2 - W / 2, by, floor + D / 2), (W, Y + 2 * W, D)), ("WallXp", (bx + X / 2 + W / 2, by, floor + D / 2), (W, Y + 2 * W, D)),
                        ("WallYm", (bx, by - Y / 2 - W / 2, floor + D / 2), (X, W, D)), ("WallYp", (bx, by + Y / 2 + W / 2, floor + D / 2), (X, W, D))):
        _slab(A, P + "/" + name, c, sz, shell if name.endswith("Xm") or name.endswith("Yp") else shell, pm)
    A.box(P + "/Floor", (bx, by, floor + 0.0005), (X, Y, 0.001), steel, .0005)
    A.box(P + "/Water", (bx, by, b["water_z"] - 0.001), (X - 0.002, Y - 0.002, 0.002), A.mat("BathWater", (.55, .75, .85), .05, opacity=0.45), .0005)
    A.box(P + "/Panel", (bx - X / 2 - W - 0.004, by, BT + 0.12), (0.008, 0.14, 0.10), A.mat("BathPanel", (.12, .13, .15), .4), .002)
    A.box(P + "/Display", (bx - X / 2 - W - 0.0085, by - 0.03, BT + 0.14), (0.001, 0.05, 0.022), A.mat("BathLED", (.05, .4, .2), .3, 0, emissive=(.4, 5., 1.5)), .0005)
    glass = A.mat("FlaskGlass", (.85, .92, .95), .05, opacity=0.35); liquid = A.mat("Medium", (.95, .75, .35), .3, opacity=0.6)
    clamp = A.mat("ClampSteel", (.70, .71, .73), .3, .9)
    for k, (ox, oy) in enumerate(spec["others_xy"]):
        for name, pts in _flask_parts((ox, oy, floor)):
            _hull(A, ROOT + f"/Other{k}/{name}Col", pts, pm=pm); _hull(A, ROOT + f"/Other{k}/{name}", pts, glass)
        A.prism(ROOT + f"/Other{k}/Liquid", (ox, oy, floor + 0.03), FB_R - 0.008, 0.055, liquid, 32, r_top=FB_R - 0.022)
    for k, (ox, oy) in enumerate([b["center_xy"]] + list(spec["others_xy"])):
        A.prism(ROOT + f"/Clamp{k}", (ox, oy, floor + 0.012), FB_R + 0.004, 0.024, clamp, 32)
    m = spec["mat"]; mx, my = m["center_xy"]
    A.prism(ROOT + "/Mat/Disc", (mx, my, BT + MAT[1] / 2), MAT[0], MAT[1], A.mat("CorkMat", (.62, .45, .28), .9), 48)
    _hull(A, ROOT + "/Mat/DiscCol", _frustum(MAT[0], MAT[0], BT, BT + MAT[1], 32, mx, my), pm=A.pmat("cork", .7, .6))
    # the middle flask
    f = spec["flask"]; F = PARTS["flask"]
    S._rigid(A, F, tuple(float(v) for v in f["pos"]), 0.0, F_MASS)
    pmf = A.pmat("flask_glass", F_MU, F_MU - 0.05)
    for name, pts in _flask_parts():
        _hull(A, F + f"/{name}Col", pts, pm=pmf); _hull(A, F + f"/{name}", pts, glass)
    A.prism(F + "/Liquid", (0.0, 0.0, 0.03), FB_R - 0.008, 0.055, liquid, 32, r_top=FB_R - 0.022)
    A.prism(F + "/Band", (0.0, 0.0, F_TOP - 0.010), F_NECK_R + 0.0008, 0.012, A.mat("FlaskBand", (.95, .45, .05), .5), 24)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(F)).CreateAngularDampingAttr(0.5)
    return {"bath": P, "flask": F}


def post_build(H, spec):
    """Declared mechanism: the clamp's grip, a fixed joint world -> flask at its pose (breakForce = the hidden hold,
    breakTorque = the hold x 50 mm)."""
    stage = H["stage"]; f = spec["flask"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, CLAMP_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["flask"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in f["pos"]])); k.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(f["hold_N"])); k.CreateBreakTorqueAttr(float(f["hold_N"]) * 0.050)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"clamp": CLAMP_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))





# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Bath/" in p: return "bath"
    if "/Other" in p: return "other flask"
    if "/Mat/" in p: return "mat"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def fk_geom(spec, st):
    """The flask: its base's middle (world, its frame), its tilt (deg), whether it is in the bath (its base below the rim,
    within the tank), its base above the mat's top (m) and off the mat's middle (m)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    b = spec["bath"]; m = spec["mat"]
    inside = bool(abs(c[0] - b["center_xy"][0]) < TANK[0] / 2 and abs(c[1] - b["center_xy"][1]) < TANK[1] / 2 and c[2] < b["rim_z"])
    return {"base": c, "tilt": tilt, "inside": inside, "up": float(c[2] - m["top_z"]),
            "off": float(math.hypot(c[0] - m["center_xy"][0], c[1] - m["center_xy"][1])),
            "neck_mid": c + R[:, 2] * (F_CONE + F_TOP) / 2}


def extra_state(env):
    """30 Hz: fk_free (latched: it rose 3 mm off the tank's floor: the clamp let go), fk_out (latched: its base above the
    rim), fk_tilt_deg, fk_up_mm (its base above the mat's top), fk_off_mm (its base's middle off the mat's middle),
    fk_low_z. Events: flask_free, flask_out, flask_on_mat."""
    st = getattr(env, "_fk", None)
    if st is None:
        st = env._fk = {"free": False, "out": False, "on": False}
    sp = env.spec; g = fk_geom(sp, env.part_state("flask"))
    if not st["free"] and g["base"][2] > sp["bath"]["floor_z"] + 0.003:
        st["free"] = True
        env.event("flask_free", label="the clamp lets the flask go")
    if not st["out"] and g["base"][2] > sp["bath"]["rim_z"]:
        st["out"] = True
        env.event("flask_out", label="the flask is out of the bath")
    if not st["on"] and abs(g["up"]) < 0.001 and g["off"] < TOL["off_mm"] / 1000 and g["tilt"] < TOL["tilt_deg"]:
        st["on"] = True
        env.event("flask_on_mat", label="the flask stands on the cork mat")
    return {"fk_free": bool(st["free"]), "fk_out": bool(st["out"]), "fk_tilt_deg": round(g["tilt"], 3), "fk_up_mm": round(1000 * g["up"], 3),
            "fk_off_mm": round(1000 * g["off"], 2), "fk_low_z": round(float(g["base"][2]), 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the clamp's grip is a fixed joint world -> flask, breakForce = the hidden hold, breakTorque = the hold x 50 mm; "
                    "nothing changes it at run time. No pose writes to parts."}


def hud(env):
    try:
        g = fk_geom(env.spec, env.part_state("flask"))
        where = "in the bath" if g["inside"] else f"{1000 * g['up']:+.0f} mm above the mat"
        return f"Measured: flask {where} · tilt {g['tilt']:.1f}°"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("flask"); g = fk_geom(sp, st)
    objs = {"flask": {"pos": np.round(g["base"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                      "neck_mid_xyz": np.round(g["neck_mid"], 5).tolist(), "tilt_deg": round(g["tilt"], 3), "in_bath": g["inside"],
                      "base_r_m": FB_R, "neck_r_m": F_NECK_R, "cone_tall_m": F_CONE, "neck_top_m": F_TOP, "lip": list(F_LIP),
                      "mass_kg": F_MASS, "friction": F_MU,
                      "note": "pos = the middle of its base; held in its clamp until pulled up harder than the clamp holds (not reported)"}}
    b = sp["bath"]; m = sp["mat"]
    fx = {"bath": {"center_xy": b["center_xy"], "inside_m": b["inside"], "floor_z": b["floor_z"], "rim_z": b["rim_z"],
                   "water_z": b["water_z"], "wall_m": b["wall"]},
          "other_flasks_xy": sp["others_xy"],
          "mat": {"center_xy": m["center_xy"], "top_z": m["top_z"], "r_m": m["r"]},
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
    b = env.spec["bath"]
    return np.array([b["center_xy"][0], b["center_xy"][1], b["water_z"]])


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    rim = BT + TANK[4] + TANK[2]
    return {
        "overview": MAIN_CAM,
        "bath": ((0.30, -0.10, rim + 0.25), (0.53, 0.06, rim - 0.08), 32.0),       # from in front and above, into the tank
        "mat": ((0.40, -0.50, BT + 0.25), (0.40, -0.22, BT + 0.01), 34.0),          # the cork mat
    }
