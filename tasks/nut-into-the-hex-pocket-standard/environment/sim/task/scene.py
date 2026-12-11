"""Scene module of the RoboDIY Exam task nut-into-the-hex-pocket.

Seat the hex nut in the hex pocket at the bottom of the fixture's bore.

A maintenance bay in a warehouse (the bay and the fitter's bench of the gear task). On the bench stands a round steel
fixture boss (60 mm across, 50 mm tall, bolted down). Down its middle runs a bore 22 mm across and 38 mm deep; in the
bore's floor is a hex pocket for an M8 nut (14 mm across its flats, 7 mm deep), turned some way that is not reported.
An M8 nut (13 mm across its flats, 6.5 mm thick, a hole 8 mm across, 5 g) was dropped down the bore: it lies flat on
the pocket's rim, turned off the pocket, resting on its corners. It drops in only when turned to the pocket within a few
degrees. The bore is narrower than the stock fingertips (26 mm wide): they cannot reach the nut.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the nut can
touch is a real PhysX collider (the bench; the boss: its base, six pieces round the pocket, 24 sectors round the bore;
the nut: twelve pieces round its hole); the bay is visual only. The boss is static; the nut is a free rigid body. No
declared joints.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "nut-into-the-hex-pocket"
TITLE = "Nut into the hex pocket"
GOAL = "Seat the hex nut in the hex pocket at the bottom of the fixture's bore."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 101000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the pocket's turn is not reported"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how the hex pocket is turned."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.20, -0.75, 1.30), (0.48, 0.0, 0.86), 30.0)
PIP_OFF = (0.06, -0.08, 0.10)
PIP_FOCAL = 55.0
PARTS = {"nut": ROOT + "/Nut"}
SEALABLE = {"nut": False}
DECLARED_JOINTS = []                          # no declared mechanism: the pocket and the nut are plain colliders
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BOSS_R, BOSS_H = 0.030, 0.050                 # the fixture boss: radius, tall
BORE_R, BORE_FLOOR = 0.011, 0.012             # its bore: radius; its floor this high above the bench
POCKET_AF, POCKET_D = 0.0140, 0.007           # the hex pocket: across flats, deep
NUT_AF, NUT_T, NUT_HOLE = 0.0130, 0.0065, 0.0040   # the nut: across flats, thick, its hole's radius
NUT_MASS, NUT_MU = 0.005, 0.40
SEAT_TOL = {"up_mm": 0.5, "tilt_deg": 3.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.50 + j(0.015), 0.02 + j(0.015)                            # the boss
    pocket = float(rng.uniform(0.0, 60.0))                                # hidden: how the pocket is turned
    off = float(rng.uniform(15.0, 45.0))                                  # the nut, turned off it
    nx, ny = j(0.0003), j(0.0003)
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    floor = BT + BORE_FLOOR
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(BT + BOSS_H + 0.05, 5),
        "boss": {"center_xy": r5([bx, by]), "radius": BOSS_R, "top_z": round(BT + BOSS_H, 5), "bore_r": BORE_R,
                 "bore_floor_z": round(floor, 5)},
        "pocket": {"center_xy": r5([bx, by]), "across_flats": POCKET_AF, "floor_z": round(floor - POCKET_D, 5), "yaw_deg": round(pocket, 3)},
        "nut": {"pos": r5([bx + nx, by + ny, floor + NUT_T / 2 + 0.0002]), "yaw_deg": round((pocket + off) % 60.0, 3)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["pocket.yaw_deg (how the hex pocket is turned)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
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
    """Steel fitter's bench (x -0.34..0.80, y -0.50..0.72; the tool station stands beyond its -y end): a 40 mm steel-
    plated top on welded square legs, a lower shelf, a bench vice at its far corner (visual), the robot on a riser plate."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.36, .38, .40), .38, .85)
    frame = A.mat("BenchFrameGrey", (.20, .30, .38), .5, .4)
    dark = A.mat("BenchDark", (.06, .06, .07), .6)
    x0, x1, y0, y1 = -0.34, 0.80, -0.50, 0.72
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), top, .003, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("bench_steel", .5, .45))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .04, x1 - .04]:
        for y in [y0 + .04, y1 - .04]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.04) / 2), (0.05, 0.05, BT - 0.04), frame, .003)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), frame, .002)
    A.box(P + "/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    # bench vice at the far +y corner (visual only)
    V = P + "/Vice"; vx, vy = 0.62, 0.58
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- the task parts
def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _hex_r(af, yaw, a):
    """The radius of a hex (af across its flats, its first flat's normal at yaw deg) at angle a (rad)."""
    d = (math.degrees(a) - yaw) % 60.0
    return af / 2 / math.cos(math.radians(d if d <= 30.0 else 60.0 - d))


def _between(cx, cy, r_in, r_out, a0, a1, z0, z1):
    """A convex piece between radius functions r_in(a) and r_out(a), from angle a0 to a1 (rad), z0..z1; corners of a
    hex boundary inside (a0, a1) are taken in."""
    pts = []
    for r in (r_in, r_out):
        angs = [a0, a1]
        if getattr(r, "corners", None):
            angs += [a for a in r.corners if a0 < a < a1]
        for a in angs:
            rr = r(a)
            for z in (z0, z1):
                pts.append([cx + rr * math.cos(a), cy + rr * math.sin(a), z])
    return pts


def _hexfun(af, yaw):
    f = lambda a: _hex_r(af, yaw, a)   # noqa: E731
    f.corners = [math.radians(yaw + 30.0 + 60.0 * k) % (2 * math.pi) for k in range(6)]
    f.corners += [c + 2 * math.pi for c in f.corners]
    return f


def _circ(r):
    return lambda a: r   # noqa: E731


def add_task(A, spec):
    """The fixture boss (static: its base, the pocket's layer, the bore's wall) and the nut (a rigid body)."""
    b = spec["boss"]; bx, by = b["center_xy"]; p = spec["pocket"]; pyaw = p["yaw_deg"]
    P = ROOT + "/Boss"; pm = A.pmat("boss_steel", .45, .4)
    steel = A.mat("BossSteel", (.42, .44, .46), .35, .9); dark = A.mat("BoreDark", (.08, .08, .09), .7, .6)
    z_floor = BT + BORE_FLOOR; z_pf = z_floor - POCKET_D
    # base under the pocket
    base = [[bx + BOSS_R * math.cos(a), by + BOSS_R * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, 32, endpoint=False) for z in (BT, z_pf)]
    _hull(A, P + "/BaseCol", base, pm=pm); _hull(A, P + "/Base", base, steel)
    # the pocket's layer: six pieces between the hex and the boss's rim (each 60 deg, its own hex side)
    hexf = _hexfun(POCKET_AF, pyaw); outer = _circ(BOSS_R)
    for k in range(6):
        a0 = math.radians(pyaw + 30.0 + 60.0 * k); a1 = a0 + math.radians(60.0)
        for half, (u0, u1) in enumerate(((a0, (a0 + a1) / 2), ((a0 + a1) / 2, a1))):
            pts = _between(bx, by, hexf, outer, u0, u1, z_pf, z_floor)
            _hull(A, P + f"/PocketCol{k}{half}", pts, pm=pm); _hull(A, P + f"/Pocket{k}{half}", pts, steel)
    # the bore's wall
    for k in range(24):
        a0 = 2 * math.pi * k / 24; a1 = a0 + 2 * math.pi / 24
        pts = _between(bx, by, _circ(BORE_R / math.cos(math.pi / 24)), outer, a0, a1, z_floor, BT + BOSS_H)
        _hull(A, P + f"/BoreCol{k:02d}", pts, pm=pm); _hull(A, P + f"/Bore{k:02d}", pts, steel)
    A.prism(P + "/PocketFloor", (bx, by, z_pf + 0.0001), 0.0068, 0.0002, dark, 6)
    A.prism(P + "/TopRing", (bx, by, BT + BOSS_H + 0.0002), BOSS_R - 0.0015, 0.0004, A.mat("BossFace", (.58, .60, .62), .25, .95), 48)
    A.prism(P + "/TopHole", (bx, by, BT + BOSS_H + 0.0005), BORE_R + 0.0004, 0.0003, dark, 48)
    for k in range(4):                                        # bolt heads on the boss's flange (visual)
        hx, hy = _rot(45.0 + 90.0 * k, BOSS_R + 0.012, 0.0)
        A.prism(P + f"/Bolt{k}", (bx + hx, by + hy, BT + 0.004), 0.006, 0.008, A.mat("BoltBlack", (.06, .06, .07), .5, .6), 6)
    A.prism(P + "/Flange", (bx, by, BT + 0.002), BOSS_R + 0.020, 0.004, steel, 48)
    # the nut
    n = spec["nut"]; N = PARTS["nut"]
    S._rigid(A, N, tuple(float(v) for v in n["pos"]), float(n["yaw_deg"]), NUT_MASS)
    pmn = A.pmat("nut_steel", NUT_MU, NUT_MU - 0.05); zinc = A.mat("NutZinc", (.70, .70, .66), .3, .9)
    nh = _hexfun(NUT_AF, 0.0); hole = _circ(NUT_HOLE / math.cos(math.pi / 12))
    for k in range(12):
        a0 = math.radians(30.0 * k); a1 = a0 + math.radians(30.0)
        pts = _between(0.0, 0.0, hole, nh, a0, a1, -NUT_T / 2, NUT_T / 2)
        _hull(A, N + f"/Col{k:02d}", pts, pm=pmn, offset=0.0002); _hull(A, N + f"/Vis{k:02d}", pts, zinc)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(N)).CreateAngularDampingAttr(0.5)
    return {"boss": P, "nut": N}


def post_build(H, spec):
    return {}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))




# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Boss/" in p: return "boss"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def nut_geom(spec, st):
    """The nut: its underside's middle above the pocket's floor (m), its middle off the bore's axis (m), its tilt (deg),
    its turn (deg, about z), its turn from the pocket's (deg, -30..30)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); p = spec["pocket"]
    under = c - R[:, 2] * NUT_T / 2
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(float(R[2, 2]))))))
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    rel = (yaw - p["yaw_deg"] + 30.0) % 60.0 - 30.0
    return {"up": float(under[2] - p["floor_z"]), "off": float(math.hypot(c[0] - p["center_xy"][0], c[1] - p["center_xy"][1])),
            "tilt": tilt, "yaw": yaw, "rel": rel}


def extra_state(env):
    """30 Hz: nut_up_mm (its underside above the pocket's floor), nut_off_mm (its middle off the bore's axis),
    nut_tilt_deg, nut_rel_deg (its turn from the pocket's, -30..30), seated (latched). Event: nut_seated."""
    st = getattr(env, "_nt", None)
    if st is None:
        st = env._nt = {"seated": False}
    g = nut_geom(env.spec, env.part_state("nut"))
    if not st["seated"] and g["up"] * 1000 <= SEAT_TOL["up_mm"] and g["tilt"] <= SEAT_TOL["tilt_deg"]:
        st["seated"] = True
        env.event("nut_seated", label="the nut drops into its pocket")
    return {"nut_up_mm": round(1000 * g["up"], 3), "nut_off_mm": round(1000 * g["off"], 3), "nut_tilt_deg": round(g["tilt"], 3),
            "nut_rel_deg": round(g["rel"], 2), "seated": bool(st["seated"])}


def audit_extra(env):
    return {"declared_joint_changes": [], "note": "no declared joints: the boss, its bore and its hex pocket are static colliders, the nut "
                                                  "a free rigid body. No pose writes to parts."}


def hud(env):
    try:
        g = nut_geom(env.spec, env.part_state("nut"))
        return f"Measured: nut {1000 * g['up']:+.1f} mm above the pocket's floor · tilt {g['tilt']:.1f}° · turned {g['yaw'] % 60.0:.1f}° (mod 60)"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("nut"); g = nut_geom(sp, st); R = _R(st["quat_wxyz"]); c = np.asarray(st["pos"], float)
    objs = {"nut": {"pos": np.round(c, 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                    "top_center_xyz": np.round(c + R[:, 2] * NUT_T / 2, 5).tolist(), "yaw_deg": round(g["yaw"], 3),
                    "across_flats_m": NUT_AF, "thick_m": NUT_T, "hole_r_m": NUT_HOLE, "mass_kg": NUT_MASS, "friction": NUT_MU,
                    "tilt_deg": round(g["tilt"], 3), "underside_above_pocket_floor_m": round(g["up"], 5),
                    "off_axis_m": round(g["off"], 5),
                    "note": "pos = its middle; yaw_deg = the turn of the normal of one of its flats (a hex: the same every 60 deg)"}}
    b = sp["boss"]; p = sp["pocket"]
    fx = {"boss": {"center_xy": b["center_xy"], "radius_m": BOSS_R, "top_z": b["top_z"], "bore_r_m": BORE_R, "bore_floor_z": b["bore_floor_z"]},
          "pocket": {"center_xy": p["center_xy"], "across_flats_m": POCKET_AF, "floor_z": p["floor_z"], "depth_m": POCKET_D,
                     "note": "how the pocket is turned is not reported"},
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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]




def pip_focus(env):
    if env.focus is not None:
        return env.focus
    b = env.spec["boss"]
    return np.array([b["center_xy"][0], b["center_xy"][1], b["top_z"]])


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    top = BT + BOSS_H
    return {
        "overview": MAIN_CAM,
        "boss": ((0.40, -0.10, top + 0.20), (0.50, 0.02, top), 30.0),                # from in front and above, onto the bore
        "bore": ((0.50, 0.02, top + 0.35), (0.50, 0.02, BT + BORE_FLOOR), 12.0),     # straight down the bore
    }
