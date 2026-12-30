"""Two Franka arms extract a flush oil bushing from a loose jacketed hub.

The declared D6 press fit is released only by sustained outward axial tension.
A radial step distinguishes the backed pockets from straight oil drains. The porous liners, oil-port
lips, gallery cover, rolled seal, hub jacket, sight band and tray insert have overload witnesses.
See card.md for contact geometry, force measurement and material assumptions.
"""
from collections import deque
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "pull-bushing-with-two-arms"
TITLE = "Pull the bushing with two arms"
GOAL = "Pull the bronze bushing out of the loose aluminium hub and stand it upright in the parts tray; the hub stays on the bench."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 33000
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · press fit = declared joint (pull-out force hidden)"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: pull-out force, groove depth and backing direction."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.45, -0.80, 1.42), (0.40, 0.0, 0.88), 28.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
PARTS = {"bushing": ROOT + "/Bushing", "hub": ROOT + "/Hub"}
SEALABLE = {"bushing": False, "hub": False}
DECLARED_JOINTS = [ROOT + "/Retention/"]
FIT_K, FIT_STOP, FIT_HOLD = 5.0e4, 0.0015, 0.1  # the press fit: spring (N/m), hard stop above the pressed-in place (m), how long the pull must last (s)
FIT_J = ROOT + "/Retention/press_fit"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
DAMAGE_MARK = {"sight": PARTS["hub"] + "/SightWitness", "hem": PARTS["hub"] + "/HemWitness", "hub": PARTS["hub"] + "/JacketWitness", "bushing": PARTS["bushing"] + "/LinerWitness",
               "tray": ROOT + "/Tray/LinerWitness", "cover": PARTS["hub"] + "/CoverWitness",
               "lip": PARTS["bushing"] + "/LipWitness"}
FAST_CONTACTS = True
# Unsupported oil-film liner and split aluminium oil jacket are represented by rigid
# shapes. Plastic set and cracking are irreversible contact-load records.
WARNING_FRACTION = .54
# Half a tenth of a newton of allowance at a damage boundary. Mirrored in verify.py.
LOAD_ALLOWANCE_N = 0.05
POSE_ALLOWANCE_MM = 0.25
WARNING_MARK = {k: PARTS[k] + "/StrainFilm" for k in ("hub", "bushing")}
LOWER_POCKET_HEIGHT = .004
TRAY_LIMIT_N = 12.0
COVER_LIMIT_N = 18.0
LIP_LIMIT_N = 10.0
HEM_LIMIT_N = 16.0
SIGHT_LIMIT_N = 36.0
SIGHT_TOP = .030
SIGHT_PROJECTION = .00075
REGISTER_R = .00685
POCKET_EXTENSION = .0034
RELIEF_R = 0.0077
RELIEF_HALF_WIDTH = 0.0020

HUB_R, HUB_H, HUB_MASS = 0.030, 0.056, 0.45   # aluminium hub: 60 mm across, 56 mm tall
BORE_R = 0.0113                               # the bore (22.6 mm across)
BUSH_RO, BUSH_RI = 0.0110, 0.0060             # bushing: 22 mm outside, 12 mm inside
BRONZE = 8800.0                               # kg/m3
TRAY = (0.140, 0.100, 0.025)                  # parts tray outside: x, y, height
TRAY_WALL, TRAY_FLOOR = 0.004, 0.003


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def _backed_sector(angle, land_angle):
    """The three 15-degree segments centred on each backing lug."""
    return abs((angle - land_angle + 90.) % 180. - 90.) < 22.5


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    hx, hy, hyaw = 0.50 + j(0.015), 0.0 + j(0.020), j(180.0)
    length = float(rng.uniform(0.016, 0.022))
    tx, ty, tyaw = 0.40 + j(0.020), -0.26 + j(0.020), j(10.0)
    pull_N = float(rng.uniform(30.0, 45.0))   # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + HUB_H
    groove_depth = float(rng.uniform(.0038, min(.0134, length - .0105)))
    land_angle = int(rng.choice((150, 30, 90)))  # opposed backing lugs, in the bushing frame
    drain_angle = int(rng.choice([a for a in (30, 90, 150) if a != land_angle]))
    jacket_limit = round(108. * (1.30 - .60*rng.random()), 3)
    liner_limit = round(30. * (1.30 - .60*rng.random()), 3)
    lower_shoulder = bool(rng.random() < .5)
    mass = BRONZE * math.pi * (BUSH_RO ** 2 - BUSH_RI ** 2) * length
    mass -= BRONZE * math.pi * (RELIEF_R ** 2 - BUSH_RI ** 2) * 2 * RELIEF_HALF_WIDTH
    mass -= BRONZE * math.pi * (RELIEF_R**2 - BUSH_RI**2) * POCKET_EXTENSION * (6/24)
    mass -= BRONZE * math.pi * (REGISTER_R**2 - BUSH_RI**2) * POCKET_EXTENSION * (6/24)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, -0.32, BT + 0.012],
        "clear_top_z": top + 0.05,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "hub": {"center_xy": r5([hx, hy]), "yaw_deg": round(hyaw, 3), "r": HUB_R, "height": HUB_H, "top_z": round(top, 5),
                "mass": HUB_MASS, "mu": 0.4, "jacket_limit_N": jacket_limit},
        "bore": {"radius": BORE_R, "depth": round(length, 5)},
        "bushing": {"r_out": BUSH_RO, "r_in": BUSH_RI, "length": round(length, 5), "mass": round(mass, 5), "mu": 0.5,
                    "center_xy": r5([hx, hy]), "bottom_z": round(top - length, 5), "pull_out_force_N": round(pull_N, 4),
                    "liner_limit_N": liner_limit, "lower_shoulder": lower_shoulder,
                    "land_angle_deg": land_angle, "drain_angle_deg": drain_angle, "groove_depth": groove_depth},
        "tray": {"center_xy": r5([tx, ty]), "yaw_deg": round(tyaw, 3), "size": list(TRAY), "floor_z": round(BT + TRAY_FLOOR, 5)},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["hub.jacket_limit_N", "bushing.liner_limit_N", "bushing.lower_shoulder",
                   "bushing.pull_out_force_N (how hard the press fit holds the bushing)", "bushing.groove_depth (extraction groove)", "bushing.land_angle_deg (backed pickup sectors)", "bushing.drain_angle_deg (straight drain sectors)"],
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
def _tube(A, path, ro, ri, z0, z1, mat, n=48, outer=True, inner=True, ends=True):
    """Visual tube (or bore wall) mesh about the local z axis: outer and inner walls and the two annular ends."""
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


def _prism_hull(A, path, r, n, z0, z1, pm, offset=.0005):
    """Invisible convex n-gon prism collider in the parent body's frame (vertices on radius r)."""
    pts = [[r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n), z] for k in range(n) for z in (z0, z1)]
    h = A.hull(path, pts, None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
    return h


def add_task(A, spec):
    h = spec["hub"]; hx, hy = h["center_xy"]; yaw = h["yaw_deg"]
    b = spec["bushing"]; L = b["length"]; zf = HUB_H - L                    # the bore's floor: the bushing stands on it
    steel = A.mat("HubAlu", (.62, .64, .66), .30, .9)
    machined = A.mat("MachinedAlu", (.80, .81, .83), .18, .95)
    dark = A.mat("HubDark", (.08, .08, .09), .4, .7)
    pm_h = A.pmat("hub_alu", h["mu"], h["mu"] - .05)
    pm_b = A.pmat("bore_fit", .05, .05, combine="min")      # the bore's wall: the press fit is the declared joint, not friction
    # ---- the hub: a free aluminium body, its frame at the centre of its underside
    PH = PARTS["hub"]
    prim = S.rigid(A, PH, (hx, hy, BT), yaw, h["mass"])
    Iz = 0.5 * h["mass"] * HUB_R ** 2; Ix = h["mass"] * (3 * HUB_R ** 2 + HUB_H ** 2) / 12.0
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(Ix, Ix, Iz))
    UsdPhysics.MassAPI(prim).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, HUB_H / 2))
    A.prism(PH + "/Base", (0, 0, zf / 2), HUB_R, zf, steel, 48)
    _tube(A, PH + "/Body", HUB_R, BORE_R, zf, HUB_H, steel, n=48)
    _tube(A, PH + "/Face", HUB_R - .003, BORE_R + .003, HUB_H, HUB_H + 0.0001, machined, n=48, outer=False, inner=False)
    A.prism(PH + "/BoreFloor", (0, 0, zf + 0.0001), BORE_R, 0.0002, dark, 32)
    A.box(PH + "/Keyway", (BORE_R + 0.0012, 0, HUB_H - 0.012), (0.0026, 0.005, 0.024), dark, .0002)
    A.prism(PH + "/SetScrew", (HUB_R - 0.0004, 0.0, HUB_H * 0.62), 0.0035, 0.0012, dark, 6, axis="X")
    for k in range(3):                                                      # turned grooves on the body
        _tube(A, PH + f"/Groove{k}", HUB_R + 0.00015, HUB_R - 0.0005, 0.010 + 0.012 * k, 0.0112 + 0.012 * k, dark, n=48, inner=False)
    _prism_hull(A, PH + "/Col/Foot", HUB_R, 24, 0.0, .004, pm_h)
    _prism_hull(A, PH + "/Col/Base", HUB_R - .003, 24, .004, zf, pm_h)
    S.ring_colliders(A, PH + "/Col/Bore", (0.0, 0.0), BORE_R, BORE_R + 0.003, zf, HUB_H, pm_b, n=24)
    S.ring_colliders(A, PH + "/Col/Web", (0., 0.), BORE_R + .003, HUB_R - .003, zf, HUB_H, pm_h, n=24)
    jacket_material = A.pmat("grip_jacket", .95, .85, combine="max")
    for band, z0, z1 in (("Sight", .004, SIGHT_TOP), ("Ring", SIGHT_TOP, HUB_H - .0008), ("Hem", HUB_H - .0008, HUB_H)):
        radius = HUB_R + SIGHT_PROJECTION if band == "Sight" else HUB_R
        S.ring_colliders(A, PH + "/Col/" + band, (0., 0.), HUB_R - .003, radius, z0, z1, jacket_material, n=24)
    _tube(A, PH + "/RolledHem", HUB_R + .00016, HUB_R - .003, HUB_H - .0008, HUB_H + .00012, steel)
    rubber = A.mat("GripJacket", (.13, .15, .16), .82)
    _tube(A, PH + "/GripJacket", HUB_R + .0001, HUB_R, .004, HUB_H, rubber)
    sight_mat = A.mat("SightGlass", (.12, .52, .48), .17, .2)
    _tube(A, PH + "/SightBand", HUB_R + SIGHT_PROJECTION, HUB_R, .004, SIGHT_TOP, sight_mat)
    for k in range(4):
        a = math.pi * k / 2
        A.prism(PH + f"/OilGallery{k}", (.021 * math.cos(a), .021 * math.sin(a), HUB_H + .00013),
                .002, .0001, dark, 16)
    # ---- the bushing: a free bronze tube in the bore, pressed in (post_build), its top flush with the hub's top face
    cx, cy = b["center_xy"]
    I = 1.0e-5                                                              # raised for solver stability
    prim = S.rigid(A, PARTS["bushing"], (cx, cy, b["bottom_z"]), 0.0, b["mass"])
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(I, I, I))
    bronze = A.mat("Bronze", (.72, .50, .25), .3, .95)
    groove = L - b["groove_depth"]
    pm_bronze = A.pmat("bronze", b["mu"], b["mu"] - .1)
    pocket_floor = groove - RELIEF_HALF_WIDTH - POCKET_EXTENSION
    liner_top = pocket_floor - LOWER_POCKET_HEIGHT if b["lower_shoulder"] else pocket_floor
    if b["lower_shoulder"]:
        # The register is the roof of a second undercut on the backed diameter.
        _tube(A, PARTS["bushing"] + "/LowerPocket", BUSH_RO, RELIEF_R, liner_top, pocket_floor, bronze)
        S.ring_colliders(A, PARTS["bushing"] + "/Col/LowerPocket", (0., 0.), RELIEF_R, BUSH_RO,
                         liner_top, pocket_floor, pm_bronze, n=24)
        S.ring_colliders(A, PARTS["bushing"] + "/Col/LowerLinerFill", (0., 0.), BUSH_RI, RELIEF_R,
                         liner_top, pocket_floor, pm_bronze, n=24, visual_mat=bronze,
                         skip=lambda a: _backed_sector(a, b["land_angle_deg"]))
    for name, ri, z0, z1 in (("LowerLiner", BUSH_RI, 0., liner_top),
                             ("PocketFoot", RELIEF_R, pocket_floor, groove - RELIEF_HALF_WIDTH),
                             ("PickupGroove", RELIEF_R, groove - RELIEF_HALF_WIDTH, groove + RELIEF_HALF_WIDTH),
                             ("UpperLip", BUSH_RI, groove + RELIEF_HALF_WIDTH, groove + RELIEF_HALF_WIDTH + .0004),
                             ("UpperLiner", BUSH_RI, groove + RELIEF_HALF_WIDTH + .0004, L)):
        surface = bronze if name.endswith("Liner") else machined
        _tube(A, PARTS["bushing"] + "/" + name, BUSH_RO, ri, z0, z1, surface)
        S.ring_colliders(A, PARTS["bushing"] + "/Col/" + name, (0., 0.), ri, BUSH_RO, z0, z1, pm_bronze, n=24)
    # Below the common mouth the short ports close, the drains remain wide
    # and the clamping lands have a smaller concentric register.
    land, drain = b["land_angle_deg"], b["drain_angle_deg"]
    S.ring_colliders(A, PARTS["bushing"] + "/Col/PortFloor", (0., 0.), BUSH_RI, RELIEF_R + .0001,
                     pocket_floor, groove - RELIEF_HALF_WIDTH, pm_bronze, n=24,
                     skip=lambda a: _backed_sector(a, land) or _backed_sector(a, drain), visual_mat=bronze)
    S.ring_colliders(A, PARTS["bushing"] + "/Col/Register", (0., 0.), REGISTER_R, RELIEF_R + .0001,
                     pocket_floor, groove - RELIEF_HALF_WIDTH, pm_bronze, n=24,
                     skip=lambda a: not _backed_sector(a, land), visual_mat=machined)
    for i, angle in enumerate(range(30, 360, 60)):
        dx, dy = _rot(angle, .0085, 0.)
        A.prism(PARTS["bushing"] + f"/DrillMark{i}", (dx, dy, L + .00032), .00145, .0002, machined, 20)
    _tube(A, PARTS["bushing"] + "/Chamfer", BUSH_RI + 0.0006, BUSH_RI, L - 0.0001, L + 0.00005, A.mat("BronzeBright", (.86, .66, .38), .2, .95),
          outer=False, inner=False)
    # ---- the parts tray (static)
    t = spec["tray"]; tx, ty = t["center_xy"]; TX, TY, TZ = TRAY; w = TRAY_WALL
    blue = A.mat("TrayBlue", (.08, .30, .62), .55)
    pm_t = A.pmat("tray_pp", .5, .45)
    PT = ROOT + "/Tray"
    A.xform(PT, (tx, ty, BT), t["yaw_deg"])
    parts = [("Floor", (0, 0, TRAY_FLOOR / 2), (TX, TY, TRAY_FLOOR)),
             ("WallN", (0, -TY / 2 + w / 2, TZ / 2), (TX, w, TZ)), ("WallP", (0, TY / 2 - w / 2, TZ / 2), (TX, w, TZ)),
             ("WallL", (-TX / 2 + w / 2, 0, TZ / 2), (w, TY - 2 * w, TZ)), ("WallR", (TX / 2 - w / 2, 0, TZ / 2), (w, TY - 2 * w, TZ))]
    for nm_, c, sz in parts:
        A.box(PT + "/" + nm_, c, sz, blue, .0015)
        A.collider_box(PT + "/Col" + nm_, c, sz, pm_t)
    film = A.mat("InspectionLiner", (.28, .54, .68), .38)
    A.box(PT + "/FormedLiner", (0., 0., TRAY_FLOOR), (TX - 2*w, TY - 2*w, .0001), film, .00002)
    dye = A.mat("WitnessRed", (.86, .025, .012), .55)
    witnesses = (
        _tube(A, DAMAGE_MARK["hub"], HUB_R + .0003, HUB_R - .0025, HUB_H, HUB_H + .0003, dye),
        _tube(A, DAMAGE_MARK["bushing"], BUSH_RO+.00010, BUSH_RI, L-.0032, L+.0005, dye),
        A.box(DAMAGE_MARK["tray"], (0., TY/2 - w - .004, TRAY_FLOOR + .0001),
              (TX - 2*w, .006, .0002), dye, .00004))
    cover = _tube(A, DAMAGE_MARK["cover"], .024, .019, HUB_H+.0002, HUB_H+.0004, dye)
    lip = _tube(A, DAMAGE_MARK["lip"], .008, BUSH_RI, L+.00025, L+.0004, dye)
    hem = _tube(A, DAMAGE_MARK["hem"], HUB_R + .0004, HUB_R - .001, HUB_H - .001, HUB_H + .0005, dye)
    sight = _tube(A, DAMAGE_MARK["sight"], HUB_R + SIGHT_PROJECTION + .0003, HUB_R, .018, .022, dye)
    amber = A.mat("JacketStrainAmber", (.98, .21, .005), .55, emissive=(.8, .12, .002))
    violet = A.mat("LinerStrainViolet", (.66, .005, .95), .55, emissive=(.55, .002, .8))
    jacket_film = _tube(A, WARNING_MARK["hub"], HUB_R+.00024, HUB_R-.002,
                        HUB_H-.008, HUB_H+.00018, amber)
    liner_film = _tube(A, WARNING_MARK["bushing"], BUSH_RO+.00004, BUSH_RI+.0006,
                       L-.003, L+.00024, violet)
    for witness in (*witnesses, cover, lip, hem, sight, jacket_film, liner_film):
        UsdGeom.Imageable(witness).MakeInvisible()
    return {"hub": PH, "bushing": PARTS["bushing"], "tray": PT}


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual); then the declared
    mechanism: the press fit = a D6 joint between the hub and the bushing: transZ (along the hub's axis) a
    stiff spring toward the pressed-in place with a hard stop above it, the other axes free (the bore holds the bushing
    sideways, its floor carries it). It never breaks by itself: extra_state switches it off."""
    from robodiy_sim import bimanual as BIM
    info = dict(BIM.add_second_arm(H, spec, None))
    stage = H["stage"]; b = spec["bushing"]; yaw = math.radians(spec["hub"]["yaw_deg"])
    # Keep the CPU contact solver's ordering stable across repeated episodes.
    physics_scene = stage.GetPrimAtPath(H["info"]["physics_scene"])
    PhysxSchema.PhysxSceneAPI(physics_scene).CreateEnableEnhancedDeterminismAttr(True)
    UsdGeom.Scope.Define(stage, ROOT + "/Retention")
    j = UsdPhysics.Joint.Define(stage, FIT_J)
    j.GetBody0Rel().SetTargets([Sdf.Path(PARTS["hub"])]); j.GetBody1Rel().SetTargets([Sdf.Path(PARTS["bushing"])])
    prim = j.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(prim, "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(FIT_STOP)   # downward the bore's floor stops it
    dr = UsdPhysics.DriveAPI.Apply(prim, "transZ"); dr.CreateTypeAttr("force"); dr.CreateTargetPositionAttr(0.0)
    dr.CreateStiffnessAttr(FIT_K); dr.CreateDampingAttr(100.0)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    j.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, float(HUB_H - b["length"])))
    j.CreateLocalRot0Attr(Gf.Quatf(float(math.cos(-yaw / 2)), 0.0, 0.0, float(math.sin(-yaw / 2))))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
    info["press_fit"] = FIT_J
    return info


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Tray" in p: return "tray"
    if "/Bench/" in p: return "bench"
    return None


def _up_mm(env):
    """How far the bushing's underside is above its pressed-in place in the hub (mm, along the hub's axis)."""
    hs = env.part_state("hub"); bs = env.part_state("bushing")
    w, x, y, z = [float(v) for v in hs["quat_wxyz"]]
    axis = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
    d = np.asarray(bs["pos"], float) - np.asarray(hs["pos"], float)
    return 1000.0 * (float(d @ axis) - (HUB_H - env.spec["bushing"]["length"]))


def _low_mm(env, up):
    """How far the lowest edge of the bushing's underside is above the bore's floor (mm), its middle being up mm above it."""
    a, c = (np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
            for w, x, y, z in (env.part_state(k)["quat_wxyz"] for k in ("hub", "bushing")))
    return up - 1000.0 * BUSH_RO * float(np.linalg.norm(np.cross(a, c)))


def _lift_mm(env):
    return 1000.0 * (float(env.part_state("hub")["pos"][2]) - BT)


def on_contact_wants(n0, n1):
    return n0 in ("hub", "bushing") and n1.startswith(("robot:", "tool:"))


def _load_pair(env, header):
    # The standard logger groups both fingers under one tool name. Preserve the
    # actual rigid link and orient every impulse ON the part before summing it.
    from pxr import PhysicsSchemaTools
    paths = [str(PhysicsSchemaTools.intToSdfPath(i)) for i in (header.collider0, header.collider1)]
    for i, path in enumerate(paths):
        body = env.name_of(paths[1-i])
        if not body.startswith(("robot:", "tool:")):
            continue
        part = env.name_of(path)
        if part not in PARTS:
            continue
        link = paths[1-i].split("/")[3]
        vulnerable = (part == "hub" and ("/Col/Ring/" in path or "/Col/Hem/" in path or "/Col/Sight/" in path) or
                      part == "bushing" and ("/Col/UpperLiner/" in path or "/Col/LowerLiner/" in path or "/Col/LowerLinerFill/" in path or "/Col/PortFloor/" in path))
        directional = None
        if part == "hub" and "/Col/Hem/" in path:
            directional = "hem"
        if part == "hub" and "/Col/Web/" in path:
            directional = "cover"
        if part == "bushing" and "/Col/UpperLip/" in path:
            sector = int(path.rsplit("Seg", 1)[1]) * 15
            angle = env.spec["bushing"]["land_angle_deg"]
            if env.spec["bushing"]["lower_shoulder"] or not _backed_sector(sector, angle):
                directional = "lip"
        return (part, body, link), vulnerable, "/Col/Sight/" in path, directional, 1. if i == 0 else -1.
    return None


def on_contact(env, n0, n1, points):
    # Read the native headers once per physics step that includes hand contact.
    # The hook's named points alone do not distinguish the two opposing fingers.
    st = getattr(env, "_loads", None)
    if st is None:
        return
    tick = env.world.current_time_step_index
    if st["tick"] == tick:
        return
    st["tick"] = tick
    headers, data = env.sim_if.get_contact_report()
    for h in headers:
        if not h.num_contact_data:
            continue
        ids = (h.collider0, h.collider1)
        if ids not in st["pairs"]:
            st["pairs"][ids] = _load_pair(env, h)
        pair = st["pairs"][ids]
        if pair is None:
            continue
        key, vulnerable, sight, directional, sign = pair
        impulse = np.zeros(3)
        for k in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
            v = data[k].impulse
            impulse += (v[0], v[1], v[2])
        impulse *= sign
        if sight:
            totals = st["sight"]
            totals[key] = totals.get(key, 0.) + impulse
        if directional:
            totals = st["directional"][directional]
            totals[key] = totals.get(key, 0.) + impulse
        for table in (("all", "fragile") if vulnerable else ("all",)):
            sums = st[table]
            if key not in sums:
                sums[key] = np.zeros(3)
            sums[key] += impulse


def _loads(env):
    st = getattr(env, "_loads", None)
    if st is None:
        st = env._loads = {"windows": {k: deque(maxlen=3) for k in ("hub", "bushing", "tray", "cover", "lip", "hem", "sight")},
                           "all": {}, "fragile": {}, "sight": {}, "directional": {"cover": {}, "lip": {}, "hem": {}}, "damage": {}, "warnings": {}, "tick": -1, "pairs": {}}
    samples = {"hub": 0., "bushing": 0., "tray": 0.}
    touch = {"hub": 0., "bushing": 0.}
    for table, forces in (("all", touch), ("fragile", samples)):
        for (part, body, link), impulse in st[table].items():
            forces[part] += 30. * float(np.linalg.norm(impulse))
        st[table].clear()
    samples["sight"] = sum(30. * float(np.linalg.norm(v)) for v in st["sight"].values())
    st["sight"].clear()
    tray = env.contact_tick.get("bushing|tray")
    if tray:
        samples["tray"] = float(env._contact_row(tray)["N"])
    # Only the component that bends the feature counts. Seated compression
    # cannot tear the lip and an unloading hand cannot pull the cover inwards.
    for name, part, sign in (("cover", "hub", -1.), ("hem", "hub", -1.), ("lip", "bushing", 1.)):
        totals = st["directional"][name]
        samples[name] = 0.
        if totals:
            w, x, y, z = env.part_state(part)["quat_wxyz"]
            axis = np.array([2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)])
            samples[name] = sum(max(0., sign * 30. * float(i @ axis)) for i in totals.values())
            totals.clear()
    med = {}
    for k, limit in (("hub", env.spec["hub"]["jacket_limit_N"]), ("bushing", env.spec["bushing"]["liner_limit_N"]), ("tray", TRAY_LIMIT_N),
                     ("cover", COVER_LIMIT_N), ("lip", LIP_LIMIT_N), ("hem", HEM_LIMIT_N), ("sight", SIGHT_LIMIT_N)):
        window = st["windows"][k]
        window.append(samples[k])
        med[k] = sorted(window)[1] if len(window) == 3 else 0.
        if k in WARNING_MARK and k not in st["warnings"] and med[k] >= WARNING_FRACTION * limit:
            st["warnings"][k] = round(float(env.world.current_time), 5)
            UsdGeom.Imageable(env.stage.GetPrimAtPath(WARNING_MARK[k])).MakeVisible()
            env.event("strain_film_changed", surface=k, load_N=round(med[k], 3))
        if med[k] > limit + LOAD_ALLOWANCE_N and k not in st["damage"]:
            st["damage"][k] = round(float(env.world.current_time), 5)
            UsdGeom.Imageable(env.stage.GetPrimAtPath(DAMAGE_MARK[k])).MakeVisible()
            env.event("permanent_damage", surface=k, load_N=round(med[k], 3), limit_N=limit)
    return {"load_median_N": med, "damage": st["damage"].copy(), "strain_films": st["warnings"].copy(), "robot_part_N": touch}


def extra_state(env):
    """30 Hz: how far the bushing has come up out of its seat in the hub (bushing_up_mm); the pull on the
    declared press fit (its spring's stretch): above the hidden force for FIT_HOLD, clear of the bore's floor, it lets go
    (event press_fit_released); how far the hub's underside is above the bench (hub_lift_mm)."""
    st = getattr(env, "_bs", None)
    if st is None:
        st = env._bs = {"freed": False, "lifted": False, "since": None}
    up = _up_mm(env); lift = _lift_mm(env)
    if not st["freed"]:
        t = float(env.world.current_time); pull = FIT_K * up / 1000.0
        if pull <= env.spec["bushing"]["pull_out_force_N"] or _low_mm(env, up) < 0.02: st["since"] = None
        elif st["since"] is None: st["since"] = t
        st["freed"] = st["since"] is not None and round(t - st["since"], 5) >= FIT_HOLD
    if st["freed"] and st["since"] is not None:
        st["since"] = None
        UsdPhysics.Joint(env.stage.GetPrimAtPath(FIT_J)).GetJointEnabledAttr().Set(False)
        env.event("press_fit_released", up_mm=round(up, 2), label="declared: the press fit let go of the bushing")
    if not st["lifted"] and lift > 3.0 + POSE_ALLOWANCE_MM:
        st["lifted"] = True
        env.event("hub_lifted", lift_mm=round(lift, 2), label="the hub came up off the bench")
    return {**_loads(env), "bushing_up_mm": round(up, 2), "bushing_freed": bool(st["freed"]), "hub_lift_mm": round(lift, 2)}


def hud(env):
    try:
        L = env.spec["bushing"]["length"]
        return (f"Measured: bushing {_up_mm(env):+.1f} mm from its seat ({L * 1000:.0f} mm long) · hub {_lift_mm(env):+.1f} mm "
                f"off the bench · active arm: {getattr(env, 'arm', 'right')}")
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    hx, hy = env.spec["hub"]["center_xy"]
    return np.array([hx, hy, BT + HUB_H])


def privileged_observation(env):
    sp = env.spec; b = sp["bushing"]; h = sp["hub"]; t = sp["tray"]
    bs = env.part_state("bushing"); hs = env.part_state("hub")
    objs = {"bushing": {"pos": np.round(bs["pos"], 5).tolist(), "quat_wxyz": np.round(bs["quat_wxyz"], 5).tolist(),
                        "outer_diameter_m": 2 * BUSH_RO, "inner_diameter_m": 2 * BUSH_RI, "length_m": b["length"], "mass_kg": b["mass"],
                        "note": "pos = the centre of the bushing's underside (its axis vertical); a bronze tube, pressed into the hub's "
                                "bore with its top flush with the hub's top face"},
            "hub": {"pos": np.round(hs["pos"], 5).tolist(), "quat_wxyz": np.round(hs["quat_wxyz"], 5).tolist(),
                    "diameter_m": 2 * HUB_R, "height_m": HUB_H, "mass_kg": h["mass"],
                    "note": "pos = the centre of the hub's underside (its axis vertical); rubber-faced aluminium oil jacket over a solid foot; it stands loose "
                            "on the bench and weighs less than the press fit holds"}}
    # Optical appearance of the two exposed films, also visible in standard RGB.
    # Renderless development episodes report this alongside the workpiece geometry.
    for name, path in WARNING_MARK.items():
        visible = UsdGeom.Imageable(env.stage.GetPrimAtPath(path)).ComputeVisibility() != UsdGeom.Tokens.invisible
        objs[name]["strain_film_color"] = ({"hub": "amber", "bushing": "violet"}[name]
                                           if visible else "unchanged")
    fx = {"bore": {"diameter_m": 2 * BORE_R, "note": "a blind bore in the middle of the hub's top face, as deep as the bushing is long"},
          "press_fit": {"note": "the bushing is pressed into the hub's bore: pulled straight out it lets go once a steady pull (0.1 s) exceeds a force that is "
                                "not reported, more than the hub's weight; the bore holds it sideways"},
          "tray": {"center_xy": t["center_xy"], "yaw_deg": t["yaw_deg"], "outer_size_m": list(TRAY), "wall_m": TRAY_WALL,
                   "floor_top_z": t["floor_z"]},
          "worktop_z": BT,
          "arms": {"right": {"base_xyz": sp["arms"]["right"]["base"], "tool_station_center_xy": sp["station"]["center_xy"]},
                   "left": {"base_xyz": sp["arms"]["left"]["base"], "tool_station_center_xy": sp["station_left"]["center_xy"]}},
          "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers), on BOTH arms",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector of each arm at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at each arm's tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 3 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The bay's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance cell would have them; they do not
    follow the seed. The wrist cameras on the hands are added by the platform (wrist, wrist_left)."""
    t = BT + HUB_H
    return {
        "overview": MAIN_CAM,
        "hub": ((0.70, -0.16, t + 0.28), (0.50, 0.0, t - 0.02), 26.0),      # from the front, above: the hub and its top face
        "tray": ((0.58, -0.44, BT + 0.40), (0.40, -0.26, BT), 26.0),         # the parts tray
    }
