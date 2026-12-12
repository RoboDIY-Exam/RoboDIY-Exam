"""Scene module of the RoboDIY Exam task lid-off-the-coolant-tank.

Lift the flush lid off the coolant tank's access port and lay it on the two battens.

A maintenance bay in a warehouse (the bay and the fitter's bench of the gear task). On the bench stands a round coolant
tank (static: 300 mm across, 140 mm tall); in its top an access port 166 mm across, closed by a flush cast-iron lid
(160 mm across, 12 mm thick, 1.4 kg) resting on a ledge inside the port, its top level with the tank's. Through the
lid's middle runs a lifting slot, 40 x 10 mm, turned some way. Dried coolant holds the lid down (hidden: 6-12 N). The
lid has no edge or handle to take, the gap round it is 3 mm, and two fingertips together are wider than the slot. On
the bench beside the tank lie two wooden battens, 120 mm apart.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the lid
can touch is a real PhysX collider (the bench; the tank: its floor, wall, top ring and the port's ledge; the battens,
static; the lid: four convex pieces round its slot, a rigid body); the bay is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the dried coolant, a fixed joint world -> lid at its pose,
breakForce = the hidden hold, breakTorque = the hold x 40 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "lid-off-the-coolant-tank"
TITLE = "Lid off the coolant tank"
GOAL = "Lift the flush lid off the coolant tank's access port and lay it on the two battens."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 118000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · dried coolant = declared joint (its hold hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the dried coolant holds the lid down."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.20, -0.90, 1.45), (0.46, -0.06, 0.90), 30.0)
PIP_OFF = (0.10, -0.14, 0.12)
PIP_FOCAL = 40.0
PARTS = {"lid": ROOT + "/Lid"}
SEALABLE = {"lid": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HOLD_J = ROOT + "/Mech/DriedCoolant"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

TANK_R, TANK_H, TANK_T = 0.150, 0.140, 0.006  # the tank: outer radius, tall, its wall and top plate
PORT_R, LEDGE_R, LEDGE_T = 0.083, 0.074, 0.006   # the port's radius, the ledge's inner radius, the ledge's thickness
LID_R, LID_T, LID_MASS, LID_MU = 0.080, 0.012, 1.40, 0.35
SLOT_L, SLOT_W = 0.040, 0.010                 # the lifting slot: long, wide
HOLD = (6.0, 12.0)                            # the dried coolant's hold (N; hidden)
BATTEN = (0.030, 0.200, 0.025)                # a batten: x, y, tall
BATTEN_GAP = 0.120                            # between the battens' middles
ON_TOL = {"r_mm": 20.0, "z_mm": 2.0, "tilt_deg": 3.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    cx, cy = 0.53 + j(0.012), 0.10 + j(0.015)                   # the tank (its port's axis)
    yaw = float(rng.uniform(0.0, 180.0))                        # the lid's slot (its long axis, world)
    bx, by = 0.42 + j(0.012), -0.25 + j(0.012)                  # the battens' middle
    hold = float(rng.uniform(*HOLD))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + TANK_H; seat = top - LID_T
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(top + 0.10, 5),
        "tank": {"center_xy": r5([cx, cy]), "top_z": round(top, 5), "seat_z": round(seat, 5), "port_r": PORT_R},
        "lid": {"pos": r5([cx, cy, seat]), "yaw_deg": round(yaw, 3), "hold_N": round(hold, 3)},
        "battens": {"center_xy": r5([bx, by]), "top_z": round(BT + BATTEN[2], 5), "gap": BATTEN_GAP},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["lid.hold_N (how hard the dried coolant holds the lid down)"],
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
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _shell(A, path, prof, n, pm=None, look=None, offset=0.0003, cx=0.0, cy=0.0):
    """A ring of sectors of a shell of revolution about (cx, cy): prof = [(r_in, r_out, z), ...] from bottom to top; one
    convex piece per sector and profile step. Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            pts = []
            for (ri, ro, z) in (prof[m], prof[m + 1]):
                for a in (a0, a1):
                    for r in ((ri * c if pm is not None else ri), ro):
                        pts.append([cx + r * math.cos(a), cy + r * math.sin(a), z])
            _hull(A, path + f"{k:02d}_{m}", pts, look=look, pm=pm, offset=offset)

def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def lid_pieces(n=48):
    """The lid's four convex pieces in its own frame (origin at its underside's middle, z up, its slot along x): the two
    segments of the disc beside the slot (|y| >= 5 mm) and the two short strips beyond its ends (|y| < 5 mm, |x| >= 20
    mm)."""
    out = []
    for sy in (1, -1):
        pts = []
        for k in range(n + 1):
            a = math.pi * k / n
            x, y = LID_R * math.cos(a), LID_R * math.sin(a)
            if y >= SLOT_W / 2:
                pts += [[x, sy * y, 0.0], [x, sy * y, LID_T]]
        xe = math.sqrt(LID_R ** 2 - (SLOT_W / 2) ** 2)
        pts += [[x, sy * SLOT_W / 2, z] for x in (-xe, xe) for z in (0.0, LID_T)]
        out.append(("Side" + ("P" if sy > 0 else "N"), pts))
    for sx in (1, -1):
        xe = math.sqrt(LID_R ** 2 - (SLOT_W / 2) ** 2)
        pts = [[sx * x, y, z] for x in (SLOT_L / 2, xe) for y in (-SLOT_W / 2, SLOT_W / 2) for z in (0.0, LID_T)]
        pts += [[sx * LID_R, 0.0, z] for z in (0.0, LID_T)]
        out.append(("End" + ("P" if sx > 0 else "N"), pts))
    return out


def add_task(A, spec):
    """The tank (static: its floor, wall, top ring and the port's ledge), the battens (static), the lid (a rigid
    body)."""
    t = spec["tank"]; cx, cy = t["center_xy"]; PT = ROOT + "/Tank"
    A.xform(PT, (cx, cy, BT), 0.0)
    green = A.mat("TankGreen", (.16, .36, .24), .45, .35); steel = A.mat("TankSteel", (.58, .60, .62), .35, .85)
    dark = A.mat("TankInside", (.06, .07, .07), .7); fluid = A.mat("CoolantFluid", (.30, .55, .45), .1)
    pm = A.pmat("tank_steel", .4, .35)
    H = TANK_H; T = TANK_T
    _hull(A, PT + "/FloorCol", _prism(_poly(TANK_R, 32), 0.0, T), pm=pm)
    _shell(A, PT + "/WallCol", [(TANK_R - T, TANK_R, T), (TANK_R - T, TANK_R, H - T)], 32, pm=pm)
    _shell(A, PT + "/TopCol", [(PORT_R, TANK_R, H - T), (PORT_R, TANK_R, H)], 32, pm=pm)
    _shell(A, PT + "/LedgeCol", [(LEDGE_R, PORT_R + 0.002, H - LID_T - LEDGE_T), (LEDGE_R, PORT_R + 0.002, H - LID_T)], 32, pm=pm)
    _shell(A, PT + "/Wall", [(TANK_R - T, TANK_R, 0.0), (TANK_R - T, TANK_R, H - T)], 64, look=green)
    _shell(A, PT + "/Top", [(PORT_R, TANK_R, H - T), (PORT_R, TANK_R, H)], 64, look=green)
    _shell(A, PT + "/PortRing", [(PORT_R, PORT_R + 0.010, H), (PORT_R, PORT_R + 0.010, H + 0.0008)], 64, look=steel)
    _shell(A, PT + "/Ledge", [(LEDGE_R, PORT_R, H - LID_T - LEDGE_T), (LEDGE_R, PORT_R, H - LID_T)], 64, look=steel)
    _shell(A, PT + "/PortWall", [(PORT_R - 0.0005, PORT_R, H - LID_T - LEDGE_T), (PORT_R - 0.0005, PORT_R, H)], 64, look=dark)
    A.prism(PT + "/Coolant", (0.0, 0.0, 0.045), TANK_R - T - 0.001, 0.08, fluid, 48)
    A.prism(PT + "/Inside", (0.0, 0.0, 0.10), TANK_R - T - 0.0015, 0.004, dark, 48)
    for k, z in enumerate((0.03, 0.11)):                    # bands, a level gauge and a pipe stub (visual)
        _shell(A, PT + f"/Band{k}", [(TANK_R - 0.001, TANK_R + 0.002, z), (TANK_R - 0.001, TANK_R + 0.002, z + 0.010)], 64, look=steel)
    A.box(PT + "/Gauge", (-(TANK_R + 0.004), 0.06, 0.07), (0.008, 0.020, 0.09), A.mat("GaugeGlass", (.75, .85, .80), .1), .002)
    A.prism(PT + "/Pipe", (0.0, -(TANK_R + 0.03), 0.05), 0.014, 0.10, steel, 20)
    # the battens: static
    b = spec["battens"]; bx, by = b["center_xy"]; PB = ROOT + "/Battens"
    pine = A.mat("BattenPine", (.78, .62, .40), .7)
    for k, sx in enumerate((-1, 1)):
        x = bx + sx * BATTEN_GAP / 2
        lo, hi = (x - BATTEN[0] / 2, by - BATTEN[1] / 2, BT), (x + BATTEN[0] / 2, by + BATTEN[1] / 2, BT + BATTEN[2])
        _hull(A, PB + f"/Col{k}", _box(lo, hi), pm=A.pmat("batten", .55, .5)); _hull(A, PB + f"/Batten{k}", _box(lo, hi), pine)
    # the lid: a rigid body, its frame at its underside's middle, its slot along its x
    l = spec["lid"]; PL = PARTS["lid"]
    lp = S._rigid(A, PL, tuple(float(v) for v in l["pos"]), float(l["yaw_deg"]), LID_MASS)
    UsdPhysics.MassAPI(lp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, LID_T / 2))
    Ixx = LID_MASS * (3 * LID_R ** 2 + LID_T ** 2) / 12; Izz = LID_MASS * LID_R ** 2 / 2
    UsdPhysics.MassAPI(lp).CreateDiagonalInertiaAttr(Gf.Vec3f(Ixx, Ixx, Izz))
    iron = A.mat("LidCastIron", (.20, .20, .21), .6, .6); rib = A.mat("LidRib", (.28, .28, .29), .5, .7)
    pm_l = A.pmat("cast_iron", LID_MU, LID_MU - 0.05)
    for name, pts in lid_pieces():
        _hull(A, PL + "/Col" + name, pts, pm=pm_l, offset=0.0003)
        _hull(A, PL + "/" + name, pts, iron)
    for k in range(8):                                      # a cast chequer pattern on top (visual, 0.6 mm proud)
        a = math.pi * k / 8
        for s in (-1, 1):
            r0, r1 = 0.030, 0.072
            x0, y0 = s * r0 * math.cos(a), s * r0 * math.sin(a)
            x1, y1 = s * r1 * math.cos(a), s * r1 * math.sin(a)
            L = math.hypot(x1 - x0, y1 - y0)
            A.box(PL + f"/Rib{k}{'P' if s > 0 else 'N'}", ((x0 + x1) / 2, (y0 + y1) / 2, LID_T + 0.0003), (L, 0.003, 0.0006), rib, .0002)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PL)).CreateAngularDampingAttr(0.8)
    return {"tank": PT, "battens": PB, "lid": PL}


def _quat_z(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))


def post_build(H, spec):
    """Declared mechanism: the dried coolant, a fixed joint world -> lid at its pose (breakForce = the hidden hold,
    breakTorque = the hold x 40 mm)."""
    stage = H["stage"]; l = spec["lid"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, HOLD_J)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["lid"])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in l["pos"]])); k.CreateLocalRot0Attr().Set(_quat_z(l["yaw_deg"]))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(l["hold_N"])); k.CreateBreakTorqueAttr(float(l["hold_N"]) * 0.040)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"dried_coolant": HOLD_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Tank" in p: return "tank"
    if "/Battens" in p: return "battens"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])




def lid_geom(spec, st):
    """The lid: its underside's middle, its slot's axis (world), its tilt (deg), its underside above the tank's top (m),
    in the port or not, on the battens or not (its middle within 20 mm of their middle, its underside within 2 mm of
    their tops, tilted at most 3 deg), its lowest point."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    rim = [c + R @ np.array([LID_R * math.cos(a), LID_R * math.sin(a), 0.0]) for a in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
    low = float(min(p[2] for p in rim))
    t = spec["tank"]; b = spec["battens"]
    in_port = bool(math.hypot(c[0] - t["center_xy"][0], c[1] - t["center_xy"][1]) < PORT_R and c[2] < t["top_z"])
    br = math.hypot(c[0] - b["center_xy"][0], c[1] - b["center_xy"][1])
    on = bool(br * 1000 <= ON_TOL["r_mm"] and abs(c[2] - b["top_z"]) * 1000 <= ON_TOL["z_mm"] and tilt <= ON_TOL["tilt_deg"])
    return {"c": c, "axis": R[:, 0], "tilt": tilt, "above_top": float(low - t["top_z"]), "in_port": in_port, "on_battens": on,
            "battens_r": br, "low": low, "up": float(c[2] - spec["lid"]["pos"][2])}


def extra_state(env):
    """30 Hz: lid_free (latched: it rose 3 mm), lid_out (latched: its lowest point rose above the tank's top), lid_in_port,
    lid_on_battens, lid_battens_r_mm, lid_tilt_deg, lid_low_z. Events: lid_free, lid_out, lid_on_battens."""
    st = getattr(env, "_kl", None)
    if st is None:
        st = env._kl = {"free": False, "out": False, "on": False}
    g = lid_geom(env.spec, env.part_state("lid"))
    if not st["free"] and g["up"] > 0.003:
        st["free"] = True
        env.event("lid_free", label="the dried coolant lets the lid go")
    if not st["out"] and g["above_top"] > 0.0:
        st["out"] = True
        env.event("lid_out", label="the lid is out of the port")
    if not st["on"] and g["on_battens"]:
        st["on"] = True
        env.event("lid_on_battens", label="the lid lies on the battens")
    return {"lid_free": bool(st["free"]), "lid_out": bool(st["out"]), "lid_in_port": g["in_port"], "lid_on_battens": g["on_battens"],
            "lid_battens_r_mm": round(1000 * g["battens_r"], 2), "lid_tilt_deg": round(g["tilt"], 2), "lid_low_z": round(g["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the dried coolant is a fixed joint world -> lid, breakForce = the hidden hold, breakTorque = the hold x 40 "
                    "mm; nothing changes it at run time. The tank and the battens are static. No pose writes to parts."}


def hud(env):
    try:
        g = lid_geom(env.spec, env.part_state("lid"))
        where = "in the port" if g["in_port"] else ("on the battens" if g["on_battens"] else "out")
        return f"Measured: lid {where} · {1000 * g['above_top']:+.0f} mm above the tank's top · tilt {g['tilt']:.1f}°"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("lid"); g = lid_geom(sp, st)
    objs = {"lid": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                    "slot_axis_xyz": np.round(g["axis"], 4).tolist(), "radius_m": LID_R, "thick_m": LID_T, "mass_kg": LID_MASS,
                    "slot_m": [SLOT_L, SLOT_W], "tilt_deg": round(g["tilt"], 2), "underside_above_tank_top_m": round(float(g["c"][2] - sp["tank"]["top_z"]), 5),
                    "in_port": g["in_port"], "on_battens": g["on_battens"], "lowest_z": round(g["low"], 5),
                    "note": "pos = its underside's middle; the slot (40 x 10 mm) runs through its middle along slot_axis_xyz; held "
                            "down by dried coolant until pulled harder than it holds (not reported)"}}
    t = sp["tank"]; b = sp["battens"]
    fx = {"tank": {"center_xy": t["center_xy"], "top_z": t["top_z"], "port_r_m": PORT_R, "ledge_z": t["seat_z"], "outer_r_m": TANK_R},
          "battens": {"center_xy": b["center_xy"], "top_z": b["top_z"], "gap_m": BATTEN_GAP, "size_m": list(BATTEN),
                      "note": "two battens along y, their middles 120 mm apart in x"},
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
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "tank_top": ((0.56, 0.04, BT + 0.60), (0.53, 0.10, BT + 0.14), 26.0),
        "battens": ((0.58, -0.50, BT + 0.30), (0.42, -0.25, BT + 0.02), 30.0),
    }
