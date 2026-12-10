"""Scene module of the RoboDIY Exam task tube-from-the-full-rack.

Take the red-capped tube out of the full rack and stand it in the empty rack.

A molecular-biology lab. On the bench in front of the robot stands a full rack of 15 mL tubes: 4 rows of 6, 21 mm
apart, their caps 17.5 mm across, so only 3.5 mm lie between neighbouring caps. One tube, somewhere inside the rack,
has a red cap. Beside it stands an empty rack (2 rows of 3 wells, 18 mm across). The tube sits snugly in its well: it
comes up only once the lift exceeds a hidden force (1.5-4 N). The stock fingertips (9 mm thick) do not fit between
the caps.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything the red-capped
tube and the tools can touch is a real PhysX collider (the bench top, both racks' plates and wells, the other 23
tubes: static); the room around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the snug fit: a breakable D6 joint world -> tube (/World/Cell/Mech/TubeStick) that holds the tube's height and
    keeps it upright (transZ, rotX, rotY locked; the other axes free), with the tube hanging 2 mm above the rack's
    base; PhysX breaks it when its constraint force exceeds the hidden force.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "tube-from-the-full-rack"
TITLE = "Take the red-capped tube from the full rack"
GOAL = "Take the red-capped tube out of the full rack and stand it in a well of the empty rack."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 38000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the tube's snug fit = declared breakable joint (force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how snugly the tube sits in its well."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.15, -0.70, 1.35), (0.44, 0.0, 0.88), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 50.0
PARTS = {"tube": ROOT + "/Tube"}
SEALABLE = {"tube": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
STICK_J = ROOT + "/Mech/TubeStick"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

ROWS, COLS, PITCH = 4, 6, 0.021               # the full rack: rows along y, columns along x
BASE_T = 0.006                                # both racks' base plates
PLATE_Z0, PLATE_T = 0.060, 0.008              # both racks' top plates: bottom above the bench, thickness
TUBE_R, TUBE_L = 0.008, 0.108                 # tube body: radius, length (its conical tip is inside the body's length)
CAP_R, CAP_H = 0.00875, 0.012                 # the screw cap
HANG = 0.002                                  # the red-capped tube hangs this far above the base while it sticks
WELL_R = 0.009                                # the wells: 18 mm across
DEST_ROWS, DEST_COLS, DEST_PITCH = 2, 3, 0.025
TUBE_MASS = 0.030


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    rx, ry = 0.46 + j(0.015), 0.12 + j(0.030)
    row, col = int(rng.integers(1, ROWS - 1)), int(rng.integers(1, COLS - 1))     # an inner place: neighbours all round
    dx, dy = 0.40 + j(0.015), -0.12 + j(0.020)
    stick = float(rng.uniform(1.5, 4.0))     # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    wells = [[rx + (c - (COLS - 1) / 2) * PITCH, ry + (r - (ROWS - 1) / 2) * PITCH] for r in range(ROWS) for c in range(COLS)]
    dwells = [[dx + (c - (DEST_COLS - 1) / 2) * DEST_PITCH, dy + (r - (DEST_ROWS - 1) / 2) * DEST_PITCH] for r in range(DEST_ROWS) for c in range(DEST_COLS)]
    t = wells[row * COLS + col]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + BASE_T + HANG + TUBE_L + CAP_H + 0.06,
        "rack": {"center_xy": r5([rx, ry]), "rows": ROWS, "cols": COLS, "pitch": PITCH, "wells_xy": [r5(w) for w in wells],
                 "base_top_z": round(BT + BASE_T, 5), "plate_z": [round(BT + PLATE_Z0, 5), round(BT + PLATE_Z0 + PLATE_T, 5)]},
        "tube": {"row": row, "col": col, "xy": r5(t), "bottom_z": round(BT + BASE_T + HANG, 5), "r": TUBE_R, "length": TUBE_L,
                 "cap_r": CAP_R, "cap_h": CAP_H, "top_z": round(BT + BASE_T + HANG + TUBE_L + CAP_H, 5), "mass": TUBE_MASS,
                 "stick_N": round(stick, 4)},
        "dest": {"center_xy": r5([dx, dy]), "rows": DEST_ROWS, "cols": DEST_COLS, "pitch": DEST_PITCH, "wells_xy": [r5(w) for w in dwells],
                 "well_r": WELL_R, "base_top_z": round(BT + BASE_T, 5), "plate_z": [round(BT + PLATE_Z0, 5), round(BT + PLATE_Z0 + PLATE_T, 5)]},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["tube.stick_N (how snugly the red-capped tube sits)"],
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
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_hull(A, path, poly_xy, z0, z1, mat=None, pm=None, offset=.0004, invisible=False):
    pts = [[x, y, z] for x, y in poly_xy for z in (z0, z1)]
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if invisible:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _well(A, path, cx, cy, r_in, r_out, z0, z1, pm, n=12, offset=.0003):
    """A round well through a plate: n convex sectors (world frame) round (cx, cy), inner faces tangent to r_in."""
    half = math.pi / n
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c, s = math.cos(a + da), math.sin(a + da)
            for rr in (r_in / math.cos(half), r_out / math.cos(half)):
                for z in (z0, z1):
                    pts.append([cx + rr * c, cy + rr * s, z])
        h = A.hull(f"{path}/Seg{k:02d}", pts, None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()


def _rack_visual(A, P, cx, cy, nx, ny, pitch, wells, mat, dark):
    """The rack's visual body: base and top plates with dark well mouths, two end walls."""
    W, D = nx * pitch + 0.020, ny * pitch + 0.020
    A.box(P + "/Base", (cx, cy, BT + BASE_T / 2), (W, D, BASE_T), mat, .002)
    A.box(P + "/Top", (cx, cy, BT + PLATE_Z0 + PLATE_T / 2), (W, D, PLATE_T), mat, .002)
    for s in (-1, 1):
        A.box(P + f"/End{s + 1}", (cx + s * (W / 2 - 0.003), cy, BT + (PLATE_Z0 + PLATE_T) / 2), (0.006, D, PLATE_Z0 + PLATE_T), mat, .002)
    for k, (x, y) in enumerate(wells):
        A.prism(P + f"/Mouth{k:02d}", (x, y, BT + PLATE_Z0 + PLATE_T + 0.0002), WELL_R, 0.0004, dark, 20)
    A.collider_box(P + "/BaseCol", (cx, cy, BT + BASE_T / 2), (W, D, BASE_T), A.pmat("rack_pp", .4, .35), .0003)
    return W, D


def _tube_visual(A, P, cap_mat):
    tube = A.mat("TubePP", (.92, .93, .90), .15, opacity=0.55)
    A.prism(P + "/Body", (0, 0, 0.012 + (TUBE_L - 0.012) / 2), TUBE_R, TUBE_L - 0.012, tube, 24)
    A.prism(P + "/Tip", (0, 0, 0.006), 0.003, 0.012, tube, 24, r_top=TUBE_R)
    A.prism(P + "/Liquid", (0, 0, 0.040), TUBE_R - 0.0008, 0.060, A.mat("SampleLiquid", (.85, .70, .35), .2, opacity=0.7), 20)
    A.box(P + "/Label", (TUBE_R + 0.0002, 0, 0.075), (0.0004, 0.010, 0.030), A.mat("TubeLabel", (.95, .95, .93), .6), .0001)
    A.prism(P + "/Cap", (0, 0, TUBE_L + CAP_H / 2), CAP_R, CAP_H, cap_mat, 28)


def add_task(A, spec):
    rk = spec["rack"]; rx, ry = rk["center_xy"]; tb = spec["tube"]; de = spec["dest"]
    rack_mat = A.mat("RackBlue", (.20, .42, .78), .45); dark = A.mat("WellDark", (.05, .06, .08), .7)
    blue_cap = A.mat("CapBlue", (.12, .28, .70), .45); red_cap = A.mat("CapRed", (.78, .10, .08), .45)
    pm_tube = A.pmat("tube_pp", .35, .3); pm_rack = A.pmat("rack_pp", .4, .35)
    # ---- the full rack: 23 static tubes and the red-capped one's well
    P = ROOT + "/Rack"
    _rack_visual(A, P, rx, ry, COLS, ROWS, PITCH, rk["wells_xy"], rack_mat, dark)
    for k, (x, y) in enumerate(rk["wells_xy"]):
        if k == tb["row"] * COLS + tb["col"]:
            _well(A, P + "/TargetWell", x, y, WELL_R, WELL_R + 0.003, BT + PLATE_Z0, BT + PLATE_Z0 + PLATE_T, pm_rack)
            continue
        Q = P + f"/Tube{k:02d}"
        A.xform(Q, (x, y, BT + BASE_T), 0.0)
        _tube_visual(A, Q, blue_cap)
        _prism_hull(A, P + f"/Col{k:02d}Body", [(x + u, y + v) for u, v in _poly(TUBE_R, 20)], BT + BASE_T, BT + BASE_T + TUBE_L, None, pm_tube, .0003, invisible=True)
        _prism_hull(A, P + f"/Col{k:02d}Cap", [(x + u, y + v) for u, v in _poly(CAP_R, 20)], BT + BASE_T + TUBE_L, BT + BASE_T + TUBE_L + CAP_H, None, pm_tube, .0003, invisible=True)
    # ---- the empty rack
    D = ROOT + "/EmptyRack"
    _rack_visual(A, D, de["center_xy"][0], de["center_xy"][1], DEST_COLS, DEST_ROWS, DEST_PITCH, de["wells_xy"], rack_mat, dark)
    for k, (x, y) in enumerate(de["wells_xy"]):
        _well(A, D + f"/Well{k}", x, y, WELL_R, WELL_R + 0.003, BT + PLATE_Z0, BT + PLATE_Z0 + PLATE_T, pm_rack)
    # ---- the red-capped tube: a free rigid body hanging 0.5 mm above the base, held by the declared snug fit
    x, y = tb["xy"]
    tp = S._rigid(A, PARTS["tube"], (x, y, tb["bottom_z"]), 0.0, TUBE_MASS)
    PhysxSchema.PhysxRigidBodyAPI(tp).CreateEnableSpeculativeCCDAttr(True)
    UsdPhysics.MassAPI(tp).CreateDiagonalInertiaAttr(Gf.Vec3f(4e-5, 4e-5, 1e-6))
    _prism_hull(A, PARTS["tube"] + "/BodyCol", _poly(TUBE_R, 20), 0.0, TUBE_L, None, pm_tube, .0003, invisible=True)
    _prism_hull(A, PARTS["tube"] + "/CapCol", _poly(CAP_R, 20), TUBE_L, TUBE_L + CAP_H, None, pm_tube, .0003, invisible=True)
    _tube_visual(A, PARTS["tube"] + "/Vis", red_cap)
    return {"rack": P, "empty_rack": D, "tube": PARTS["tube"]}


def post_build(H, spec):
    """Declared mechanism: the snug fit = a breakable D6 joint world -> tube that locks the tube's height and keeps it
    upright (transZ, rotX, rotY 0..0; the other axes free); PhysX breaks it when its constraint force exceeds the
    hidden force."""
    stage = H["stage"]; tb = spec["tube"]; x, y = tb["xy"]
    k = UsdPhysics.Joint.Define(stage, STICK_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["tube"])])
    kp = k.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(kp, "transZ"); la.CreateLowAttr(0.0); la.CreateHighAttr(0.0)
    for ax in ("rotX", "rotY"):                                       # low > high: the axis is locked
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(x), float(y), float(tb["bottom_z"]))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(tb["stick_N"])); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"tube_stick": STICK_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/EmptyRack" in p: return "empty rack"
    if "/Rack/Tube" in p or ("/Rack/Col" in p and ("Body" in p or "Cap" in p)): return "other tube"
    if "/Rack" in p: return "rack"
    if "/Bench/" in p: return "bench"
    return None


def _tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def tube_geom(spec, st):
    """The tube's lift (mm above where it hung), its tilt (deg), the nearest empty-rack well (index, xy distance m) and
    its bottom's height above the bench (mm)."""
    p = np.asarray(st["pos"], float)
    lift = 1000.0 * (p[2] - spec["tube"]["bottom_z"])
    d = [float(np.hypot(p[0] - w[0], p[1] - w[1])) for w in spec["dest"]["wells_xy"]]
    k = int(np.argmin(d))
    return lift, _tilt_deg(st["quat_wxyz"]), k, d[k], 1000.0 * (p[2] - BT)


def extra_state(env):
    """30 Hz: tube_lift_mm, tube_tilt_deg, dest_well (nearest empty-rack well), dest_off_m, tube_bottom_mm (above the
    bench); the first time it has risen 1 mm, the event tube_freed."""
    st = getattr(env, "_tb", None)
    if st is None:
        st = env._tb = {"freed": False}
    lift, tilt, k, d, zb = tube_geom(env.spec, env.part_state("tube"))
    if not st["freed"] and lift > 1.0:
        st["freed"] = True
        env.event("tube_freed", lift_mm=round(lift, 2), label="declared: the tube came loose")
    return {"tube_lift_mm": round(lift, 2), "tube_tilt_deg": round(tilt, 3), "dest_well": k, "dest_off_m": round(d, 5),
            "tube_bottom_mm": round(zb, 2), "tube_freed": bool(st["freed"])}


def hud(env):
    try:
        lift, tilt, k, d, zb = tube_geom(env.spec, env.part_state("tube"))
        return f"Measured: tube {lift:.0f} mm up, tilted {tilt:.1f} deg; nearest empty well {1000 * d:.0f} mm off"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; tb = sp["tube"]
    s = env.part_state("tube")
    lift, tilt, k, d, zb = tube_geom(sp, s)
    objs = {"tube": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "r_m": TUBE_R,
                     "length_m": TUBE_L, "cap_r_m": CAP_R, "cap_h_m": CAP_H, "mass_kg": TUBE_MASS, "lift_m": round(lift / 1000, 5),
                     "row": tb["row"], "col": tb["col"],
                     "note": "pos = the middle of the tube's bottom; the cap's flat top is its highest point; how snugly it sits is not reported"}}
    fx = {"full_rack": {"center_xy": sp["rack"]["center_xy"], "rows": ROWS, "cols": COLS, "pitch_m": PITCH, "wells_xy": sp["rack"]["wells_xy"],
                        "base_top_z": sp["rack"]["base_top_z"], "plate_z": sp["rack"]["plate_z"], "well_r_m": WELL_R,
                        "note": "rows along y, columns along x; every well but the red-capped tube's holds a blue-capped tube (static)"},
          "empty_rack": {"center_xy": sp["dest"]["center_xy"], "wells_xy": sp["dest"]["wells_xy"], "well_r_m": WELL_R,
                         "base_top_z": sp["dest"]["base_top_z"], "plate_z": sp["dest"]["plate_z"]},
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
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "racks_top": ((0.30, -0.02, BT + 0.55), (0.44, 0.0, BT + 0.10), 30.0),    # both racks from above
        "racks_side": ((0.45, -0.50, BT + 0.18), (0.44, 0.0, BT + 0.08), 30.0),   # from the side
    }
