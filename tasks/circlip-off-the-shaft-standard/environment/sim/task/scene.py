"""Scene module of the RoboDIY Exam task circlip-off-the-shaft.

Take the retaining ring off the gear's shaft and put it in the parts dish.

A maintenance bay in a warehouse (concrete floor, block wall, steel shelving). On a steel fitter's bench stands a small
gearbox housing (120 x 100 x 50 mm, bolted down); on its top a spur gear (64 mm across, 14 mm thick) sits on a shaft
20 mm across, held down by an external retaining ring (a circlip: spring steel, 1.2 mm thick, 25 mm across outside) in
the shaft's groove, flat on the gear's face. The ring's two lugs, with a 2 mm square hole each (6 mm apart), stick out
on one side; the shaft's end stands 5 mm above the ring. The ring only comes off the shaft once its lugs have been
spread apart (each at least 0.7 mm): squeezing it, pinching it or pulling it up does nothing, and nothing fits under
it. The stock fingertips (9 mm) do not go into the lug holes or between the lugs (1 mm apart). How hard the lugs
spring back (20-35 N at the release spread) is hidden. A parts dish stands on the bench beside the gearbox.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool can touch is
a real PhysX collider (bench, the housing, the gear, the shaft, the ring: a ring of convex sectors round the shaft, its
two lugs: four boxes round each hole; the dish: its floor and a ring of wall sectors); the bay around is visual only.
The housing, the gear, the shaft and the dish are static.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the ring is a floating articulation /World/Cell/Mech/Circlip: its C-shaped band the root link, each lug a link on a
    prismatic slide along the band's tangent at the gap (0 to 1.5 mm apart from its rest place) with a spring drive
    (preloaded 0.5 mm closed; the hidden stiffness): spreading the lugs is pushing them apart against the springs;
  * the groove: a breakable fixed joint world -> band (outside the articulation, /World/Cell/Mech/RingLock) at the
    ring's place in the groove, unbreakable (10^6 N) until both lugs have been spread 0.7 mm; then the runtime hook
    lowers its break force to 0.3 N (and keeps it there): the spread ring lifts off.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "circlip-off-the-shaft"
TITLE = "Circlip off the shaft"
GOAL = "Take the retaining ring off the gear's shaft and put it in the parts dish."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 59000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · circlip = declared lug slides with springs (stiffness hidden) + groove joint released by the spread"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the circlip's lugs spring back."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.45), (0.44, -0.04, 0.86), 30.0)
PIP_OFF = (0.10, -0.12, 0.08)
PIP_FOCAL = 50.0
ART = ROOT + "/Mech/Circlip"
PARTS = {"ring": ART + "/Ring", "lug_l": ART + "/LugL", "lug_r": ART + "/LugR"}
SEALABLE = {"ring": False, "lug_l": False, "lug_r": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SLIDE_L, SLIDE_R = ART + "/SlideL", ART + "/SlideR"
LOCK_J = ROOT + "/Mech/RingLock"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

HOUS = (0.120, 0.100, 0.050)                  # the gearbox housing: x, y, height
GEAR_R, GEAR_T = 0.032, 0.014                 # the spur gear: radius, thickness
SHAFT_R = 0.010                               # the shaft (20 mm)
RING_T = 0.0012                               # the circlip: thickness
RING_RI, RING_RI_COL, RING_RO = 0.0100, 0.0108, 0.0126    # its band: inner radius (visual; collider: 0.8 mm clear of the shaft), outer
BAND_A = 28.0                                 # the band runs from +28 deg to 332 deg round the shaft (the gap at 0 deg)
SHAFT_UP = 0.005                              # the shaft's end above the ring's top
LUG_C = (0.0130, 0.0030)                      # a lug's centre: radial, tangential (the other at -y)
LUG_SZ = (0.0050, 0.0050)                     # a lug: radial, tangential (walls 1.5 mm round the hole)
HOLE = 0.0020                                 # its square hole
TRAVEL = 0.0015                               # a lug's slide: 0 .. 1.5 mm away from the other
PRELOAD = 0.0005                              # the spring's target 0.5 mm beyond closed (it holds the lug on its stop)
FREE_AT = 0.0007                              # both lugs spread this far: the ring comes out of the groove
SPREAD_N = (20.0, 35.0)                       # the spring's force at the release spread (hidden)
RING_MASS, LUG_MASS = 0.050, 0.020          # raised for solver stability against the fingers (the ring is carried by 2 x 70 N)
LOOSE_BREAK_N = 0.3
DISH_RI, DISH_WALL, DISH_H, DISH_FLOOR = 0.055, 0.003, 0.022, 0.003


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    hx, hy, hyaw = 0.48 + j(0.020), 0.06 + j(0.025), j(15.0)
    lug_dir = float(rng.uniform(-90.0, 90.0))                 # where the ring's lugs point (world yaw)
    tx, ty = 0.36 + j(0.015), -0.20 + j(0.020)
    spread_n = float(rng.uniform(*SPREAD_N))  # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + HOUS[2]; gear_top = top + GEAR_T
    ring_z = gear_top + 0.00005
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": gear_top + 0.06,
        "housing": {"center_xy": r5([hx, hy]), "yaw_deg": round(hyaw, 3), "size": list(HOUS), "top_z": round(top, 5)},
        "gear": {"center_xy": r5([hx, hy]), "radius": GEAR_R, "thickness": GEAR_T, "top_z": round(gear_top, 5)},
        "shaft": {"center_xy": r5([hx, hy]), "radius": SHAFT_R, "top_z": round(ring_z + RING_T + SHAFT_UP, 5)},
        "ring": {"center_xy": r5([hx, hy]), "bottom_z": round(ring_z, 6), "lug_dir_deg": round(lug_dir, 3),
                 "thickness": RING_T, "r_in": RING_RI, "r_out": RING_RO, "lug_center": list(LUG_C), "hole": HOLE,
                 "spread_N": round(spread_n, 3), "stiffness_N_per_m": round(spread_n / (FREE_AT + PRELOAD), 1)},
        "dish": {"center_xy": r5([tx, ty]), "r_in": DISH_RI, "floor_z": round(BT + DISH_FLOOR, 5), "rim_z": round(BT + DISH_H, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["ring.spread_N / ring.stiffness_N_per_m (how hard the lugs spring back)"],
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
    V = P + "/Vice"; vx, vy = 0.62, 0.58
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}


# ----------------------------------------------------------------------------------------------------------- helpers
def _tube(A, path, ro, ri, z0, z1, mat, n=48, outer=True, inner=True, ends=True):
    """Visual tube mesh about the local z axis: outer and inner walls and the two annular ends."""
    pts, faces = [], []
    for r in (ro, ri):
        for z in (z0, z1):
            for k in range(n):
                a = 2 * math.pi * k / n
                pts.append([r * math.cos(a), r * math.sin(a), z])
    o0, o1, i0, i1 = 0, n, 2 * n, 3 * n
    for k in range(n):
        q = (k + 1) % n
        if outer: faces.append([o0 + k, o0 + q, o1 + q, o1 + k])
        if inner: faces.append([i0 + q, i0 + k, i1 + k, i1 + q])
        if ends:
            faces.append([o1 + k, o1 + q, i1 + q, i1 + k])
            faces.append([o0 + q, o0 + k, i0 + k, i0 + q])
    return A.mesh(path, pts, faces, mat)


def _arc(A, path, ri, ro, z0, z1, a0, a1, mat, n=48):
    """Visual C-shaped band: the annulus ri..ro, z0..z1 from angle a0 to a1 (degrees), with its two end faces."""
    pts, faces = [], []
    m = n + 1
    for r in (ro, ri):
        for z in (z0, z1):
            for k in range(m):
                a = math.radians(a0 + (a1 - a0) * k / n)
                pts.append([r * math.cos(a), r * math.sin(a), z])
    o0, o1, i0, i1 = 0, m, 2 * m, 3 * m
    for k in range(n):
        q = k + 1
        faces.append([o0 + k, o0 + q, o1 + q, o1 + k])
        faces.append([i0 + q, i0 + k, i1 + k, i1 + q])
        faces.append([o1 + k, o1 + q, i1 + q, i1 + k])
        faces.append([o0 + q, o0 + k, i0 + k, i0 + q])
    faces.append([o0, o1, i1, i0])
    faces.append([o0 + n, i0 + n, i1 + n, o1 + n])
    return A.mesh(path, pts, faces, mat)


def box_pts(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _sectors(A, path, r_in, r_out, z0, z1, a0, a1, n, pm, offset=0.0003):
    """Collider sectors of the annulus r_in..r_out from angle a0 to a1 (degrees); the inner chords clear r_in."""
    da = (a1 - a0) / n
    ri = r_in / math.cos(math.radians(da) / 2)
    for k in range(n):
        b0, b1 = math.radians(a0 + da * k), math.radians(a0 + da * (k + 1))
        pts = [[r * math.cos(a), r * math.sin(a), z] for a in (b0, b1) for r in (ri, r_out) for z in (z0, z1)]
        _hull(A, path + f"{k:02d}", pts, pm=pm, offset=offset)


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def _lug_boxes(side):
    """A lug's four walls round its square hole, in the lug's frame (its centre, the ring's bottom plane): (name, lo, hi)."""
    rx, ty = LUG_SZ[0] / 2, LUG_SZ[1] / 2; h = HOLE / 2
    return [("In", (-rx, -ty, 0.0), (-h, ty, RING_T)), ("Out", (h, -ty, 0.0), (rx, ty, RING_T)),
            ("Near", (-h, -ty, 0.0), (h, -h, RING_T)), ("Far", (-h, h, 0.0), (h, ty, RING_T))]


# --------------------------------------------------------------------------------------------------- the task parts
def add_task(A, spec):
    st = A.stage
    h = spec["housing"]; hx, hy = h["center_xy"]; hyaw = h["yaw_deg"]; HX, HY, HZ = HOUS
    cast = A.mat("GearboxGreen", (.20, .30, .26), .55, .3)
    machined = A.mat("MachinedSteel", (.62, .64, .66), .25, .9)
    gearm = A.mat("GearSteel", (.46, .48, .50), .3, .9)
    dark = A.mat("GrooveDark", (.10, .10, .11), .5, .6)
    bolt = A.mat("BoltBlack", (.05, .05, .055), .4, .7)
    spring = A.mat("SpringSteelBlue", (.10, .12, .16), .25, .9)
    pm_s = A.pmat("gear_steel", .3, .25)
    # ---- the gearbox housing, the gear and the shaft: static colliders
    PH = ROOT + "/Gearbox"
    A.xform(PH, (hx, hy, BT), hyaw)
    A.box(PH + "/Housing", (0, 0, HZ / 2), (HX, HY, HZ), cast, .004)
    _hull(A, PH + "/HousingCol", box_pts([-HX / 2, -HY / 2, 0.0], [HX / 2, HY / 2, HZ]), pm=pm_s)
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.prism(PH + f"/Bolt{sx + 1}{sy + 1}", (sx * (HX / 2 - 0.012), sy * (HY / 2 - 0.012), HZ + 0.003), 0.006, 0.006, bolt, 6)
    A.prism(PH + "/Boss", (0, 0, HZ + 0.001), 0.040, 0.002, machined, 48)
    PG = ROOT + "/Gear"
    A.xform(PG, (hx, hy, BT + HZ), 0.0)
    A.prism(PG + "/Body", (0, 0, GEAR_T / 2), GEAR_R - 0.0025, GEAR_T, gearm, 48)
    for k in range(32):                                               # teeth (visual)
        a = 360.0 * k / 32; c, s = _rot(a, GEAR_R - 0.0012, 0.0)
        A.xform(PG + f"/T{k:02d}", (c, s, 0.0), a)
        A.box(PG + f"/T{k:02d}/Tooth", (0, 0, GEAR_T / 2), (0.0030, 0.0034, GEAR_T), gearm, .0004)
    A.prism(PG + "/Face", (0, 0, GEAR_T - 0.0001), GEAR_R - 0.004, 0.0002, machined, 48)
    gp = [[GEAR_R * math.cos(2 * math.pi * k / 32), GEAR_R * math.sin(2 * math.pi * k / 32), z] for k in range(32) for z in (0.0, GEAR_T)]
    _hull(A, PG + "/Col", gp, pm=pm_s)
    shaft_top = spec["shaft"]["top_z"] - (BT + HZ)
    sp_ = [[SHAFT_R * math.cos(2 * math.pi * k / 32), SHAFT_R * math.sin(2 * math.pi * k / 32), z] for k in range(32) for z in (GEAR_T, shaft_top)]
    _hull(A, PG + "/ShaftCol", sp_, pm=pm_s)
    A.prism(PG + "/Shaft", (0, 0, (GEAR_T + shaft_top) / 2), SHAFT_R, shaft_top - GEAR_T, machined, 48)
    A.prism(PG + "/ShaftEnd", (0, 0, shaft_top - 0.0003), SHAFT_R - 0.0008, 0.0006, dark, 48)
    A.prism(PG + "/Groove", (0, 0, GEAR_T + RING_T / 2 + 0.00005), SHAFT_R + 0.00002, RING_T + 0.0004, dark, 48)
    # ---- the parts dish: static
    d = spec["dish"]; dx, dy = d["center_xy"]; PD = ROOT + "/Dish"
    A.xform(PD, (dx, dy, BT), 0.0)
    dish = A.mat("DishSteel", (.70, .71, .72), .3, .9); pm_d = A.pmat("dish_steel", .35, .3)
    _tube(A, PD + "/Wall", DISH_RI + DISH_WALL, DISH_RI, 0.0, DISH_H, dish)
    A.prism(PD + "/Floor", (0, 0, DISH_FLOOR / 2), DISH_RI + 0.0005, DISH_FLOOR, A.mat("DishFloor", (.55, .56, .57), .4, .8), 48)
    _hull(A, PD + "/FloorCol", [[DISH_RI * math.cos(2 * math.pi * k / 24), DISH_RI * math.sin(2 * math.pi * k / 24), z] for k in range(24) for z in (0.0, DISH_FLOOR)], pm=pm_d)
    _sectors(A, PD + "/WallCol", DISH_RI, DISH_RI + DISH_WALL, 0.0, DISH_H, 0.0, 360.0, 24, pm_d)
    # ---- the circlip: a floating articulation (band = root link; two lugs on spring slides)
    r = spec["ring"]; cx, cy = r["center_xy"]; yaw = r["lug_dir_deg"]; z0 = r["bottom_z"]
    art = UsdGeom.Xform.Define(st, ART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    pm_r = A.pmat("circlip_oily", .15, .12, "min")                     # oily spring steel: friction does not spread it
    RP = PARTS["ring"]
    rp = S._rigid(A, RP, (float(cx), float(cy), float(z0)), yaw, RING_MASS)
    UsdPhysics.MassAPI(rp).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-5, 1e-5, 2e-5))
    _arc(A, RP + "/Band", RING_RI, RING_RO, 0.0, RING_T, BAND_A, 360.0 - BAND_A, spring, 56)
    _sectors(A, RP + "/Col", RING_RI_COL, RING_RO, 0.0, RING_T, BAND_A, 360.0 - BAND_A, 28, pm_r, 0.0002)
    k_spring = float(r["stiffness_N_per_m"])
    for side, path, jp in ((1, PARTS["lug_l"], SLIDE_L), (-1, PARTS["lug_r"], SLIDE_R)):
        lx, ly = LUG_C[0], side * LUG_C[1]
        wx, wy = _rot(yaw, lx, ly)
        lp = S._rigid(A, path, (float(cx + wx), float(cy + wy), float(z0)), yaw, LUG_MASS)
        UsdPhysics.MassAPI(lp).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-6, 2e-6, 4e-6))
        for nm_, lo, hi in _lug_boxes(side):
            c = [(a + b) / 2 for a, b in zip(lo, hi)]; sz = [b - a for a, b in zip(lo, hi)]
            A.box(path + "/" + nm_, tuple(c), tuple(sz), spring, .0001)
            _hull(A, path + "/Col" + nm_, box_pts(lo, hi), pm=pm_r, offset=0.0005)
        sj = UsdPhysics.PrismaticJoint.Define(st, jp)
        sj.CreateBody0Rel().SetTargets([Sdf.Path(RP)]); sj.CreateBody1Rel().SetTargets([Sdf.Path(path)])
        sj.CreateAxisAttr("Y"); sj.CreateCollisionEnabledAttr(False)
        sj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(lx), float(ly), 0.0)); sj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
        sj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); sj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        if side > 0:
            sj.CreateLowerLimitAttr(0.0); sj.CreateUpperLimitAttr(TRAVEL)
        else:
            sj.CreateLowerLimitAttr(-TRAVEL); sj.CreateUpperLimitAttr(0.0)
        dv = UsdPhysics.DriveAPI.Apply(sj.GetPrim(), "linear")
        dv.CreateTypeAttr("force"); dv.CreateStiffnessAttr(k_spring); dv.CreateDampingAttr(10.0)
        dv.CreateTargetPositionAttr(float(-side * PRELOAD)); dv.CreateMaxForceAttr(1.0e3)
    return {"gearbox": PH, "gear": PG, "dish": PD, "circlip": ART}


def post_build(H, spec):
    """Declared mechanism: the groove = a breakable fixed joint world -> the ring's band (outside the articulation) at
    its place on the shaft, 10^6 N until both lugs have been spread 0.7 mm (then 0.3 N: extra_state)."""
    stage = H["stage"]; r = spec["ring"]; cx, cy = r["center_xy"]
    k = UsdPhysics.FixedJoint.Define(stage, LOCK_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["ring"])])
    k.CreateLocalPos0Attr(Gf.Vec3f(float(cx), float(cy), float(r["bottom_z"]))); k.CreateLocalRot0Attr(_q(r["lug_dir_deg"]))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    PhysxSchema.PhysxJointAPI.Apply(k.GetPrim())
    k.CreateBreakForceAttr(1.0e6); k.CreateBreakTorqueAttr(1.0e6)
    k.CreateExcludeFromArticulationAttr(True); k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"ring_lock": LOCK_J, "lug_slides": [SLIDE_L, SLIDE_R]}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Gearbox" in p: return "housing"
    if "/Gear/" in p: return "gear"
    if "/Dish" in p: return "dish"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def ring_geom(env):
    """The ring now: its frame (the shaft's axis at its bottom face), each lug's spread from its rest place (mm), its lift
    off its place in the groove and its distance from the shaft's axis and the dish's centre."""
    sp = env.spec; r = sp["ring"]
    s = env.part_state("ring"); p = np.asarray(s["pos"], float); R = _R(s["quat_wxyz"])
    out = {"pos": p, "R": R}
    for nm_, side in (("lug_l", 1), ("lug_r", -1)):
        q = np.asarray(env.part_state(nm_)["pos"], float)
        out[nm_] = q
        out["spread_" + nm_[-1]] = 1000.0 * (side * float(R[:, 1] @ (q - p)) - LUG_C[1])
    c = np.array(r["center_xy"]); d = np.array(sp["dish"]["center_xy"])
    out["up_mm"] = 1000.0 * (float(p[2]) - r["bottom_z"])
    out["axis_r_mm"] = 1000.0 * float(np.linalg.norm(p[:2] - c))
    out["dish_r_mm"] = 1000.0 * float(np.linalg.norm(p[:2] - d))
    out["dish_low_mm"] = 1000.0 * (float(p[2]) - sp["dish"]["floor_z"])
    out["tilt_deg"] = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    return out


def extra_state(env):
    """30 Hz: lug_spread_l_mm, lug_spread_r_mm (each lug's spread from its rest place), spread (latched: both lugs 0.7 mm:
    the runtime hook lowered the groove joint's break force to 0.3 N), ring_up_mm (the band above its place in the
    groove), off_shaft (latched: 15 mm from the shaft's axis, or above the shaft's end), forced (latched: the band moved
    0.5 mm before the spread: never expected), dish_r_mm, dish_low_mm (the ring's centre from the dish's centre and above
    its floor), ring_tilt_deg; the events ring_spread, ring_off_shaft."""
    st = getattr(env, "_cl", None)
    if st is None:
        st = env._cl = {"spread": False, "off": False, "forced": False, "changes": [], "max_l": 0.0, "max_r": 0.0}
    g = ring_geom(env); sl, sr = g["spread_l"], g["spread_r"]
    st["max_l"] = max(st["max_l"], sl); st["max_r"] = max(st["max_r"], sr)
    tnow = round(float(env.world.current_time), 4)
    if not st["spread"] and sl >= 1000.0 * FREE_AT and sr >= 1000.0 * FREE_AT:
        jt = UsdPhysics.Joint(env.stage.GetPrimAtPath(LOCK_J))
        jt.GetBreakForceAttr().Set(LOOSE_BREAK_N); jt.GetBreakTorqueAttr().Set(0.01)
        st["spread"] = True
        st["changes"].append({"joint": LOCK_J, "change": f"breakForce -> {LOOSE_BREAK_N} N, breakTorque -> 0.01 N m (lugs spread)",
                              "t": tnow, "spread_mm": [round(sl, 3), round(sr, 3)]})
        env.event("ring_spread", spread_mm=[round(sl, 2), round(sr, 2)], label="the lugs are spread: the ring is out of the groove")
    moved = max(abs(g["up_mm"]), g["axis_r_mm"])
    if not st["spread"] and not st["forced"] and moved > 0.5:
        st["forced"] = True
        env.event("ring_forced", moved_mm=round(moved, 2), label="the ring moved before it was spread")
    top = env.spec["shaft"]["top_z"]
    if not st["off"] and (g["axis_r_mm"] > 15.0 or float(g["pos"][2]) > top + 0.001):
        st["off"] = True
        env.event("ring_off_shaft", label="the ring is off the shaft")
    return {"lug_spread_l_mm": round(sl, 3), "lug_spread_r_mm": round(sr, 3), "spread": bool(st["spread"]),
            "ring_up_mm": round(g["up_mm"], 2), "off_shaft": bool(st["off"]), "forced": bool(st["forced"]),
            "dish_r_mm": round(g["dish_r_mm"], 2), "dish_low_mm": round(g["dish_low_mm"], 2),
            "ring_tilt_deg": round(g["tilt_deg"], 2)}


def audit_extra(env):
    st = getattr(env, "_cl", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "lug_spread_max_mm": [round(st.get("max_l", 0.0), 3), round(st.get("max_r", 0.0), 3)],
            "note": "the circlip is a floating articulation (its band the root, each lug a link on a prismatic slide with a "
                    "spring drive of the hidden stiffness, preloaded 1 mm onto its stop); the groove is a breakable fixed "
                    "joint world -> band (10^6 N), lowered once to 0.3 N by the runtime hook when both lugs are spread 0.7 mm. "
                    "No pose writes to parts."}


def hud(env):
    try:
        g = ring_geom(env)
        return f"Measured: lugs spread {g['spread_l']:.2f} / {g['spread_r']:.2f} mm (0.7 each frees the ring); ring {g['up_mm']:.1f} mm up"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; r = sp["ring"]; g = ring_geom(env); R = g["R"]
    up = R[:, 2] * RING_T
    holes = [np.round(g["lug_l"] + up, 5).tolist(), np.round(g["lug_r"] + up, 5).tolist()]
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    s = env.part_state("ring")
    objs = {"ring": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(),
                     "lug_dir_deg": round(yaw, 3), "lug_holes_xyz": holes,
                     "lug_spread_mm": [round(g["spread_l"], 3), round(g["spread_r"], 3)],
                     "thickness_m": RING_T, "inner_diameter_m": 2 * RING_RI, "outer_diameter_m": 2 * RING_RO,
                     "lug_hole_m": HOLE, "lug_size_m": list(LUG_SZ),
                     "note": "pos = the centre of the ring's underside (on the shaft's axis while it is on); its x axis points "
                             "from the axis to the gap between the lugs; lug_holes_xyz = the centres of the two square holes "
                             "at the lugs' top face; spreading both lugs 0.7 mm frees the ring from the groove; how hard they "
                             "spring back is not reported"}}
    fx = {"housing": {"center_xy": sp["housing"]["center_xy"], "yaw_deg": sp["housing"]["yaw_deg"], "size_m": list(HOUS),
                      "top_z": sp["housing"]["top_z"], "note": "a gearbox housing bolted to the bench (it does not move)"},
          "gear": {"center_xy": sp["gear"]["center_xy"], "diameter_m": 2 * GEAR_R, "top_z": sp["gear"]["top_z"],
                   "note": "static; the ring lies on its top face"},
          "shaft": {"center_xy": sp["shaft"]["center_xy"], "diameter_m": 2 * SHAFT_R, "top_z": sp["shaft"]["top_z"]},
          "dish": {"center_xy": sp["dish"]["center_xy"], "inner_diameter_m": 2 * DISH_RI, "floor_z": sp["dish"]["floor_z"],
                   "rim_z": sp["dish"]["rim_z"], "note": "a steel parts dish (static)"},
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
    return env.tcp()


def CAMERAS(spec):
    """The bay's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance cell would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    t = BT + HOUS[2] + GEAR_T
    return {
        "overview": MAIN_CAM,
        "gear_top": ((0.60, -0.10, t + 0.28), (0.48, 0.06, t), 22.0),       # from above, onto the gear's face and the ring
        "side": ((0.70, 0.30, t + 0.10), (0.48, 0.06, t), 32.0),            # low from the side: the ring on the shaft
        "dish": ((0.50, -0.40, BT + 0.30), (0.36, -0.20, BT + 0.01), 26.0),  # onto the parts dish
    }
