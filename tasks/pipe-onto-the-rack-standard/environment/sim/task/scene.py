"""Scene module of the RoboDIY Exam task pipe-onto-the-rack (Isaac Sim 5.1, two arms).

With both arms, lift the steel pipe off its V-blocks and lay it in the rack's two saddles, keeping it level.

A maintenance bay in a warehouse. Two Franka arms stand side by side on a steel fitter's bench (right arm /World/Franka
at y = -0.32, left arm /World/Franka2 at y = +0.32, both facing +x; robodiy_sim.bimanual), each with its own tool
station. In front of them a steel pipe (100 mm across, 900 mm long, along y) lies in two V-blocks on the bench. It is
heavy (3.6-4.2 kg, hidden) and one end is heavier than the other (a sand plug: its centre of mass up to 80 mm off its
middle, hidden): too heavy and too long for one arm, wider than the fingers open. Beyond it (+x) a pipe rack: two
saddles on posts, 200 mm higher. The sand forbids tilting it more than 5 deg.

Coordinates: metres, Z up; bench top z = 0.80, the arms' bases on riser plates at z = 0.812. Everything the arms, the
tools and the pipe can touch is a real PhysX collider (the bench; the V-blocks and the saddles: two inclined faces each;
the saddles' posts; the pipe: a 24-sided prism); the bay is visual only. No declared joints.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "pipe-onto-the-rack"
TITLE = "Pipe onto the rack"
GOAL = "With both arms, lift the steel pipe off its V-blocks and lay it in the rack's two saddles, keeping it level."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 103000
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · the pipe's mass and which end is heavier are not reported"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: the pipe's mass, which end is heavier."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.55, -0.95, 1.50), (0.50, 0.0, 0.95), 30.0)
PIP_OFF = (0.10, -0.18, 0.08)
PIP_FOCAL = 40.0
PARTS = {"pipe": ROOT + "/Pipe"}
SEALABLE = {"pipe": False}
DECLARED_JOINTS = []                          # no declared mechanism
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

PIPE_R, PIPE_L, PIPE_WALL = 0.050, 0.900, 0.004
PIPE_MU = 0.40
VB = (0.110, 0.040, 0.050, 0.040)             # a V-block: x, y, tall, the V's depth (90 deg)
VB_Y = 0.36                                   # the V-blocks and the saddles at y = +-
SADDLE_TOP = 0.250                            # the saddles' tops above the bench
POST = 0.040                                  # a saddle's post: square
REST_UP = VB[2] - VB[3] + PIPE_R / math.sin(math.radians(45.0))   # the pipe's axis above a V's base when it rests in it
TILT_MAX = 5.0


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    vx = 0.45 + j(0.010)                                                   # the V-blocks
    py = j(0.010)                                                          # the pipe's middle along y
    rx = 0.62 + j(0.010)                                                   # the rack
    mass = float(rng.uniform(3.6, 4.2)); com = j(0.080)                    # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    z_low = BT + REST_UP; z_rack = BT + SADDLE_TOP - VB[2] + REST_UP
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, -0.32, BT + 0.012],
        "clear_top_z": round(BT + SADDLE_TOP + 0.12, 5),
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "vblocks": {"x": round(vx, 5), "y": [-VB_Y, VB_Y], "top_z": round(BT + VB[2], 5), "rest_axis_z": round(z_low, 5)},
        "rack": {"x": round(rx, 5), "y": [-VB_Y, VB_Y], "saddle_top_z": round(BT + SADDLE_TOP, 5), "rest_axis_z": round(z_rack, 5)},
        "pipe": {"pos": r5([vx, py, z_low]), "mass_kg": round(mass, 4), "com_offset_m": round(com, 5)},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["pipe.mass_kg (how heavy the pipe is)", "pipe.com_offset_m (which end is heavier, and how much)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.40, 0.95], "y": [-1.10, 1.10], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    saved_root = S.ROOT
    try:   # second station (left arm): same builder under its own prim path
        S.ROOT = ROOT + "/Left"
        info["station_left"] = S.add_station(A, {"station": spec["station_left"]})
    finally:
        S.ROOT = saved_root
    info["task"] = add_task(A, spec)
    return info


# ------------------------------------------------------------------------------------------------------------ the bay
def add_backdrop(A, spec):
    """Visual-only maintenance bay in a warehouse: concrete floor with yellow aisle markings, a painted block wall, steel
    shelving with totes and drums, a rack of spare gearboxes, high-bay lamp panels. No task collision."""
    P = "/World/Bay"; info = {"props": []}
    conc = S.TEX + "/concrete_floor_worn_001/concrete_floor_worn_001"
    floor = S.textured(A, "BayConcrete", conc + "_Diffuse_2k.jpg", conc + "_Rough_2k.jpg", conc + "_nor_gl_2k.jpg", uv=(6, 6), tint=(.92, .92, .9))
    A.box(P + "/Floor", (0.3, 0.0, -0.006), (8.0, 8.0, 0.012), floor, .001, 1.0)
    yellow = A.mat("AisleYellow", (.85, .62, .05), .6)
    for y in (-1.25, 1.45):
        A.box(P + f"/Aisle{y:+.2f}".replace(".", "p").replace("+", "P").replace("-", "M"), (0.6, y, 0.0005), (5.0, 0.08, 0.001), yellow, .0003)
    wall = S.textured(A, "BayWall", S.GENERATED + "/wall_paint.png", rough=0.85, tint=(.92, .95, .98))
    A.box(P + "/BackWall", (-1.86, 0.0, 2.0), (0.12, 8.0, 4.0), wall, .002, 3.0)
    A.box(P + "/SideWall", (0.3, 3.2, 2.0), (8.0, 0.12, 4.0), wall, .002, 3.0)
    A.box(P + "/WallBand", (-1.795, 0.0, 1.10), (0.012, 8.0, 0.10), A.mat("WallBand", (.10, .32, .55), .5), .001)
    for name, asset, xy, yaw in [("ShelvingA", "industrialsteelshelving_a08", (-1.45, -1.30), 90.0),
                                 ("ShelvingB", "industrialsteelshelving_a08", (-1.45, 0.35), 90.0),
                                 ("ShelvingC", "industrialsteelshelving_a08", (-0.20, 2.75), 0.0),
                                 ("ToteA", "tote_b02", (1.20, -1.70), 10.0), ("ToteB", "tote_b02", (1.20, -1.70 + 0.45), -5.0),
                                 ("DrumA", "steeldrum_a03", (1.55, 1.25), 0.0), ("DrumB", "steeldrum_a03", (1.95, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    # rack of spare gearbox housings (visual)
    rack = A.mat("RackOrange", (.80, .36, .06), .45, .3); grey = A.mat("RackDeck", (.50, .52, .53), .5, .4)
    cast = A.mat("CastIronGreen", (.20, .28, .25), .55, .3)
    rx, ry = 1.30, 0.95
    for sy in (-1, 1):
        A.box(P + f"/Rack/Post{'N' if sy < 0 else 'P'}", (rx, ry + sy * 0.54, 0.75), (0.06, 0.06, 1.50), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Deck{k}", (rx, ry, 0.30 + 0.50 * k), (0.50, 1.10, 0.03), grey, .002)
        for m in range(2):
            A.box(P + f"/Rack/Gearbox{k}_{m}", (rx - 0.02, ry - 0.25 + 0.50 * m, 0.30 + 0.50 * k + 0.075), (0.26, 0.30, 0.12), cast, .008)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Steel fitter's bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a 40 mm steel-
    plated top on welded square legs, a lower shelf, a bench vice at its far corner (visual), the arms on riser plates."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.36, .38, .40), .38, .85)
    frame = A.mat("BenchFrameGrey", (.20, .30, .38), .5, .4)
    x0, x1, y0, y1 = -0.34, 0.80, -0.78, 0.78
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), top, .003, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("bench_steel", .5, .45))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .04, x1 - .04]:
        for y in [y0 + .04, 0.0, y1 - .04]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.04) / 2), (0.05, 0.05, BT - 0.04), frame, .003)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), frame, .002)
    for nm_, by in (("RiserR", -0.32), ("RiserL", 0.32)):
        A.box(P + "/" + nm_, (0.0, by, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    # bench vice at the far +y corner (visual only)
    V = P + "/Vice"; vx, vy = 0.64, 0.62
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- the task parts
def _hull(A, path, pts, look=None, pm=None, offset=0.0005):
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _vee(A, path, cx, cy, z0, look, pm):
    """A V-block (or a saddle) at (cx, cy), its base at z0: two convex halves, each from the V's bottom line out to the
    block's side (the V's faces at 45 deg)."""
    X, Y, H, D = VB
    zb = z0 + H - D
    for s, tag in ((-1, "A"), (1, "B")):
        pts = [[cx + s * x, cy + y, z] for y in (-Y / 2, Y / 2) for x, z in ((0.0, z0), (0.0, zb), (D, z0 + H), (X / 2, z0 + H), (X / 2, z0))]
        _hull(A, f"{path}{tag}", pts, look)
        _hull(A, f"{path}{tag}Col", pts, pm=pm)


def add_task(A, spec):
    """The two V-blocks and the rack (two saddles on posts), static; the pipe (a rigid body)."""
    pm = A.pmat("block_steel", .45, .4)
    blue = A.mat("VBlockBlue", (.12, .26, .52), .45, .4); rackc = A.mat("RackYellow", (.88, .64, .08), .5, .3)
    v = spec["vblocks"]
    for k, y in enumerate(v["y"]):
        _vee(A, ROOT + f"/VBlock{k}/V", v["x"], y, BT, blue, pm)
    r = spec["rack"]
    for k, y in enumerate(r["y"]):
        zp = BT + SADDLE_TOP - VB[2]
        _vee(A, ROOT + f"/Rack/Saddle{k}", r["x"], y, zp, rackc, pm)
        A.box(ROOT + f"/Rack/Post{k}", (r["x"], y, (BT + zp) / 2), (POST, POST, zp - BT), rackc, .003)
        A.collider_box(ROOT + f"/Rack/Post{k}Col", (r["x"], y, (BT + zp) / 2), (POST, POST, zp - BT), pm)
        A.box(ROOT + f"/Rack/Foot{k}", (r["x"], y, BT + 0.004), (0.14, 0.10, 0.008), rackc, .002)
    # the pipe: its frame at its middle, its axis along y; the centre of mass off the middle (the sand plug)
    p = spec["pipe"]; P = PARTS["pipe"]
    pp = S._rigid(A, P, tuple(float(x) for x in p["pos"]), 0.0, float(p["mass_kg"]))
    UsdPhysics.MassAPI(pp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, float(p["com_offset_m"]), 0.0))
    PhysxSchema.PhysxRigidBodyAPI(pp).CreateAngularDampingAttr(1.0)
    n = 24
    pts = [[PIPE_R / math.cos(math.pi / n) * math.cos(2 * math.pi * k / n + math.pi / n), y,
            PIPE_R / math.cos(math.pi / n) * math.sin(2 * math.pi * k / n + math.pi / n)] for k in range(n) for y in (-PIPE_L / 2, PIPE_L / 2)]
    _hull(A, P + "/Col", pts, pm=A.pmat("pipe_steel", PIPE_MU, PIPE_MU - 0.05))
    steel = A.mat("PipeSteel", (.44, .45, .47), .35, .9); inner = A.mat("PipeInside", (.12, .12, .13), .6, .6)
    A.prism(P + "/Body", (0.0, 0.0, 0.0), PIPE_R, PIPE_L, steel, 48, axis="Y")
    for s in (-1, 1):
        A.prism(P + f"/End{'AB'[s > 0]}", (0.0, s * (PIPE_L / 2 + 0.0003), 0.0), PIPE_R - PIPE_WALL, 0.0004, inner, 48, axis="Y")
    A.prism(P + "/Band", (0.0, 0.0, 0.0), PIPE_R + 0.0004, 0.03, A.mat("PipeBand", (.75, .12, .08), .5), 48, axis="Y")
    return {"pipe": P}


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual)."""
    from robodiy_sim import bimanual as BIM
    return dict(BIM.add_second_arm(H, spec, None))


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))




# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/VBlock" in p: return "vblock"
    if "/Rack/" in p: return "rack"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def pipe_geom(spec, st):
    """The pipe: its middle, its axis (unit, toward +y), its tilt (deg: the axis from level), its axis's height at each
    saddle's y (m)."""
    c = np.asarray(st["pos"], float); a = _R(st["quat_wxyz"])[:, 1]
    if a[1] < 0:
        a = -a
    tilt = math.degrees(math.asin(max(-1.0, min(1.0, abs(float(a[2]))))))
    zs = [float(c[2] + a[2] * (y - c[1]) / a[1]) if abs(a[1]) > 1e-6 else float(c[2]) for y in (-VB_Y, VB_Y)]
    xs = [float(c[0] + a[0] * (y - c[1]) / a[1]) if abs(a[1]) > 1e-6 else float(c[0]) for y in (-VB_Y, VB_Y)]
    return {"c": c, "a": a, "tilt": tilt, "z_at": zs, "x_at": xs}


def extra_state(env):
    """30 Hz: pipe_tilt_deg, pipe_tilt_max_deg, pipe_up_mm (its middle's axis above where it rests in the V-blocks),
    pipe_rack_dz_mm (the larger of its axis's offsets from the saddles' rest height at the two saddles), pipe_rack_dx_mm
    (the larger of its axis's offsets from the rack's x at the two saddles), pipe_dy_mm (its middle off y = 0),
    lifted (latched). Events: pipe_lifted, pipe_over_rack, pipe_on_rack."""
    st = getattr(env, "_pp", None)
    if st is None:
        st = env._pp = {"tmax": 0.0, "lifted": False, "over": False, "on": False}
    sp = env.spec; g = pipe_geom(sp, env.part_state("pipe"))
    st["tmax"] = max(st["tmax"], g["tilt"])
    up = float(g["c"][2] - sp["vblocks"]["rest_axis_z"])
    rdz = max(abs(z - sp["rack"]["rest_axis_z"]) for z in g["z_at"]); rdx = max(abs(x - sp["rack"]["x"]) for x in g["x_at"])
    if not st["lifted"] and up > 0.020:
        st["lifted"] = True
        env.event("pipe_lifted", label="the pipe is off its V-blocks")
    if not st["over"] and rdx < 0.010 and min(g["z_at"]) > sp["rack"]["saddle_top_z"]:
        st["over"] = True
        env.event("pipe_over_rack", label="the pipe is over the rack")
    if not st["on"] and rdz < 0.003 and rdx < 0.006 and g["tilt"] < 1.5:
        st["on"] = True
        env.event("pipe_on_rack", label="the pipe lies in the rack's saddles")
    return {"pipe_tilt_deg": round(g["tilt"], 3), "pipe_tilt_max_deg": round(st["tmax"], 3), "pipe_up_mm": round(1000 * up, 2),
            "pipe_rack_dz_mm": round(1000 * rdz, 2), "pipe_rack_dx_mm": round(1000 * rdx, 2), "pipe_dy_mm": round(1000 * float(g["c"][1]), 2),
            "lifted": bool(st["lifted"])}


def audit_extra(env):
    return {"declared_joint_changes": [], "note": "no declared joints: the V-blocks and the rack are static colliders, the pipe a free "
                                                  "rigid body (its centre of mass off its middle). No pose writes to parts."}


def hud(env):
    try:
        g = pipe_geom(env.spec, env.part_state("pipe"))
        return f"Measured: pipe tilt {g['tilt']:.2f}° · its middle {1000 * (g['c'][2] - env.spec['vblocks']['rest_axis_z']):+.0f} mm · active arm: {getattr(env, 'arm', 'right')}"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("pipe"); g = pipe_geom(sp, st)
    objs = {"pipe": {"pos": np.round(g["c"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                     "axis_xyz": np.round(g["a"], 5).tolist(), "tilt_deg": round(g["tilt"], 3), "r_m": PIPE_R, "length_m": PIPE_L,
                     "axis_z_at_saddles": [round(z, 5) for z in g["z_at"]], "axis_x_at_saddles": [round(x, 5) for x in g["x_at"]],
                     "friction": PIPE_MU,
                     "note": "pos = the middle of its axis; its axis runs along y; how heavy it is and where its centre of mass "
                             "lies are not reported"}}
    v = sp["vblocks"]; r = sp["rack"]
    fx = {"vblocks": {"x": v["x"], "y": v["y"], "top_z": v["top_z"], "rest_axis_z": v["rest_axis_z"], "size_m": list(VB[:3]),
                      "vee": "90 deg, 40 mm deep"},
          "rack": {"x": r["x"], "saddles_y": r["y"], "saddle_top_z": r["saddle_top_z"], "rest_axis_z": r["rest_axis_z"],
                   "saddle_size_m": list(VB[:3]), "vee": "90 deg, 40 mm deep", "post_m": POST},
          "worktop_z": BT,
          "arms": {"right": {"base_xyz": sp["arms"]["right"]["base"], "tool_station_center_xy": sp["station"]["center_xy"]},
                   "left": {"base_xyz": sp["arms"]["left"]["base"], "tool_station_center_xy": sp["station_left"]["center_xy"]}},
          "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers), on BOTH arms",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 26, "fingertip_thickness": 9, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector of each arm at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at each arm's tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 3 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]




def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return np.asarray(env.part_state("pipe")["pos"], float)


def CAMERAS(spec):
    """The bay's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist cameras on the hands are
    added by the platform (wrist, wrist_left)."""
    return {
        "overview": MAIN_CAM,
        "front": ((0.95, -0.10, BT + 0.35), (0.50, 0.0, BT + 0.12), 40.0),          # from beyond the rack, low
        "side": ((0.52, -0.95, BT + 0.30), (0.52, 0.0, BT + 0.15), 34.0),           # along the pipe
    }
