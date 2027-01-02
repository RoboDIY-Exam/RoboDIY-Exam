"""A hand-driven bench opener. Rotating work, sprung roller followers and a releasable lid."""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "open-the-food-tin"
TITLE = "Open the food tin"
GOAL = "Open the tin on the bench opener and lay the loose lid flat in the scrap tray."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "Declared belt drive, pivot, spring followers, tinplate cut and bridge restraint, spring keeper and opposing edge guide, two-axis tray flexure"
INTRO_LINE = "Two arms · three prints · hidden runout, seam, drag, piercing load and keeper"
BT = .80
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
Q0_LEFT = list(Q0)
BIMANUAL = FAST_CONTACTS = IK_SMOOTH = True
MAIN_CAM = ((1.56, -.55, 1.84), (.36, -.03, .955), 26.)
PIP_OFF = (.18, -.18, .21)
PIP_FOCAL = 40.
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
M = ROOT + "/Mechanism"
PARTS = {n: M + "/" + n.capitalize() for n in ("wheel", "tin", "head", "rocker", "cutter", "shoe", "lid", "keeper", "guide", "pan")}
SEALABLE = {k: k == "lid" for k in PARTS}
DECLARED_JOINTS = [M + "/" + name for name in (
    "Anchor", "Brake", "Spindle", "TimingBelt", "Pivot", "Equalizer", "cutterSlide",
    "shoeSlide", "Bridge", "LeafSpring", "GuideFlexure", "PanFlexure",
)]
TRAY = (.19, .18, .026)
TRAY_WALL, TRAY_FLOOR = .004, .004
DIGIT_SEGMENTS = ("abcdef", "bc", "abdeg", "abcdg", "bcfg", "acdfg", "acdefg", "abc", "abcdefg", "abcdfg")
PAN_Z = .850
WARNING_FRACTION = .55
WARNING_HOLD_S = .40
HUB_LIMIT_N = 8.
CUT_JOIN_DEG = .02  # About 0.02 mm at the witness ring.
DIAL_COUNTS = 999
# Local metrology points on the pan: near left, near right, far centre.
PAN_PINS = ((-.070, -.065), (.070, -.065), (0., .065))
Z = .950                  # seat and kerf bottom
HZ, ARM, UP = 1., .145, -10.
WY = .069                 # lever centreline, from chuck axis
BEAD = .0026              # height of the stamped witness bead above the lid face
WZ = .920                 # handwheel top
SLIDES = {"cutter": (-.006, -.050, 6000.), "shoe": (.006, -.04376, 7000.)}


def make_spec(seed, variant=None):
    rng = np.random.default_rng(89000 + int(seed))
    def draw(a, b):
        return round(float(rng.uniform(a, b)), 6)
    def place(x, y):
        return [draw(x - .014, x + .014), draw(y - .014, y + .014)]
    x, y = place(.46, .055)
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT,
        "robot_base": [0., -.32, .812], "clear_top_z": 1.075,
        "arms": {"right": {"base": [0., -.32, .812], "station_key": "station"},
                 "left": {"base": [0., .32, .812], "station_key": "station_left"}},
        "axis": [x, y], "wheel_xy": place(.405, -.365), "index_deg": draw(-20, 20),
        "tray": {"center_xy": place(.46, -.148), "yaw_deg": draw(-5., 5.), "size": list(TRAY), "floor_z": PAN_Z},
        "tilt": draw(1.36, 1.76), "phase": draw(-180., 180.),
        "seam_deg": draw(45., 315.), "rise": draw(.0015, .0025), "ramp": draw(9., 14.),
        "pierce_N": draw(18., 22.), "brake": draw(.38, .58),
        # Keep the spring clear of the roller gap and the two guard supports.
        "keeper_deg": float(rng.choice([35, 145, 215, 250, 290, 325])),
        # The guide and toe are set together on the guard at assembly.
        "keeper_overlap": round(float(rng.choice([.0011, .00295, .00585])) + draw(-.0001, .0001), 6),
        "guide_play": draw(.00075, .00092),
        "pan_support": [draw(-.022, .022), draw(-.018, .018)],
        "pan_clock": draw(-90., 90.),
        "pan_soft_rate": draw(.00055, .00080),
        # Lot-to-lot edge temper and flexure elastic range. The base is
        # adjustable on a ball foot independently of the flexure cartridge.
        "edge_yield_N": draw(14., 26.), "pan_yield_deg": draw(.735, 1.365),
        "bed_angle_deg": draw(1.8, 3.6), "bed_axis_deg": draw(-180., 180.),
        "station": {"center_xy": [-.05, -.92], "top_z": 1.10, "opening": [.25, .15], "depth": .27},
        "station_left": {"center_xy": [-.05, .92], "top_z": 1.10, "opening": [.25, .15], "depth": .27},
        "hidden": ["tilt", "phase", "seam_deg", "rise", "ramp", "pierce_N", "brake", "keeper_deg", "keeper_overlap", "guide_play", "pan_support", "pan_clock", "pan_soft_rate", "edge_yield_N", "pan_yield_deg", "bed_angle_deg", "bed_axis_deg"],
    }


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


def add_backdrop(A, spec):
    """Visual-only prep kitchen with blue splashback, white cabinets and a shelf."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("Vinyl", (.62, .66, .64), .55), .001, 3.0)
    X0 = -1.10
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("LabWallBlue", (.62, .72, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, -1.65, 1.6), (6.0, 0.12, 3.2), A.mat("LabWallWhite", (.88, .89, .88), .85), .002, 3.0)
    cab = A.mat("LabCabinetWhite", (.90, .91, .90), .45); handle = A.mat("LabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-1.0, -0.4, 0.2, 0.8)):
        A.box(P + f"/WallCab{i}", (X0 + 0.18, yy, 2.05), (0.34, 0.58, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (X0 + 0.355, yy + 0.22, 1.80), (0.012, 0.012, 0.12), handle, .002)
    shelf = A.mat("ShelfSteel", (.70, .72, .74), .35, .8)
    A.box(P + "/Counter", (-.89, 0, .42), (.40, 3., .84), cab, .01)
    A.box(P + "/Top", (-.89, 0, .86), (.43, 3., .04), shelf, .004)
    for i in range(9):
        yy = .18 * i - .72
        A.prism(P + f"/Canister{i}", (-.86, yy, .98), .065, .20, A.mat("Ivory", (.92, .77, .51), .4), 32)
        A.prism(P + f"/Cap{i}", (-.86, yy, 1.085), .068, .014, shelf, 32)
    return info


def add_bench(A, spec):
    """Steel fitter's bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a 40 mm steel-
    plated top on welded square legs, a lower shelf, the arms on riser plates."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.43, .49, .52), .46, .45)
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


def bed_quat(spec):
    a = math.radians(spec["bed_axis_deg"])
    return rot((0, 0, 1), spec["tray"]["yaw_deg"]) * rot((math.cos(a), math.sin(a), 0), spec["bed_angle_deg"])


def add_tray(A, spec):
    # ---- the parts tray (static)
    t = spec["tray"]; tx, ty = t["center_xy"]; TX, TY, TZ = TRAY; w = TRAY_WALL
    blue = A.mat("TrayBlue", (.08, .30, .62), .55)
    pm_t = A.pmat("tray_pp", .5, .45)
    PT = ROOT + "/Tray"
    A.xform(PT, (tx, ty, .834), t["yaw_deg"])
    parts = [("Floor", (0, 0, TRAY_FLOOR / 2), (TX, TY, TRAY_FLOOR)),
             ("WallN", (0, -TY / 2 + w / 2, TZ / 2), (TX, w, TZ)), ("WallP", (0, TY / 2 - w / 2, TZ / 2), (TX, w, TZ)),
             ("WallL", (-TX / 2 + w / 2, 0, TZ / 2), (w, TY - 2 * w, TZ)), ("WallR", (TX / 2 - w / 2, 0, TZ / 2), (w, TY - 2 * w, TZ))]
    for nm_, c, sz in parts:
        A.box(PT + "/" + nm_, c, sz, blue, .0015)
        A.collider_box(PT + "/Col" + nm_, c, sz, pm_t)

    # Removable weighing pan on a counterpoised universal flexure. Both the
    # empty carrier's centre of mass and its joint centre lie on the support.
    # The stationary shell conceals the slide and the counterpoise.
    u, v = spec["pan_support"]
    bed = bed_quat(spec)
    pan = body(A, "pan", (tx, ty, PAN_Z), .115, (.00031, .00034, .00062),
               (u, v, -.001), bed)
    block(A, pan+"/Plate", (0., 0., -.001), (.180, .170, .002),
          A.mat("PanSteel", (.50, .57, .62), .36, .66), pm_t, .0006)
    pivot = bed.Transform(Gf.Vec3f(u, v, -.001))
    # The two brass blades have unequal widths. Their axes rotate with the
    # slide cartridge, so the low side does not point straight at the load.
    cross = rot((0, 0, 1), spec["pan_clock"])
    j = joint(A, "PanFlexure", None, pan, (tx+pivot[0], ty+pivot[1], PAN_Z+pivot[2]),
              (u, v, -.001), bed*cross)
    j.CreateLocalRot1Attr(cross)
    limits(j, "transX transY transZ rotZ")
    limits(j, "rotX rotY", -6., 6.)
    spring(j, "rotX", spec["pan_soft_rate"], .00038)
    spring(j, "rotY", .0012, .00038)

    # Three displacement pickups feed signed displays on the front panel.
    face = A.mat("GaugeGlass", (.012, .022, .026), .65)
    lit = A.mat("GaugeDigits", (.77, 1., .86), .45, emissive=(.30, .65, .42))
    for i, ((px, py), color) in enumerate(zip(PAN_PINS, ((.92,.21,.08), (.10,.45,.96), (.24,.80,.32)))):
        mat = A.mat(f"PanGauge{i}", color, .48)
        A.prism(pan+f"/Mark{i}", (px, py, .00010), .0037, .00018, mat, 28)
        dial = ROOT+f"/Panel/Dial{i}"
        A.xform(dial, (.016, (i-1)*.044, -.076))
        A.box(dial+"/Bezel", (0., 0., 0.), (.002, .042, .025), mat, .0006)
        A.box(dial+"/Face", (.0013, 0., 0.), (.001, .039, .020), face, .0004)
        minus = A.box(dial+"/Minus", (.0022, -.016, 0.), (.0006, .0042, .0014), lit, .0001)
        UsdGeom.Imageable(minus).MakeInvisible()
        A.box(dial+"/Point", (.0022, -.004, -.006), (.0006, .0014, .0014), lit, .0001)
        segments = (("a", 0, 1, True), ("b", 1, .5, False), ("c", 1, -.5, False),
                    ("d", 0, -1, True), ("e", -1, -.5, False), ("f", -1, .5, False),
                    ("g", 0, 0, True))
        for n, centre in enumerate((-.010, .002, .012)):
            for name, y, z, horizontal in segments:
                size = (.0006, .0052, .00125) if horizontal else (.0006, .00125, .0052)
                seg = A.box(dial+f"/Digit{n}_{name}", (.0022, centre+.0031*y, .0063*z),
                            size, lit, .0001)
                if name not in DIGIT_SEGMENTS[0]:
                    UsdGeom.Imageable(seg).MakeInvisible()
    # A separate edge witness beside the upper (cutter) bar.
    for name, y, color in (("EdgeAmber", -.050, (1., .36, .012)), ("EdgeRed", -.035, (.9, .01, .01))):
        lamp = A.prism(ROOT+"/Panel/"+name, (.016, y, .047), .004, .003,
                       A.mat(name, color, .35, emissive=color), 24, axis="X")
        UsdGeom.Imageable(lamp).MakeInvisible()
    for name, color, y in (("PanAmber", (1.,.36,.012), -.030), ("PanRed", (.9,.01,.01), -.015)):
        lamp = A.prism(ROOT+"/Panel/"+name, (.016,y,-.060), .003, .003,
                       A.mat(name, color, .35, emissive=color), 24, axis="X")
        UsdGeom.Imageable(lamp).MakeInvisible()


def rot(axis, deg):
    q = Gf.Rotation(Gf.Vec3d(*axis), float(deg)).GetQuat()
    return Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary()))


def body(A, name, pos, mass, inertia, center=(0, 0, 0), orientation=None):
    path = PARTS[name]
    prim = S.rigid(A, path, pos, 0., mass)
    if orientation is not None:
        UsdGeom.Xformable(prim).AddOrientOp().Set(orientation)
    ma = UsdPhysics.MassAPI(prim)
    ma.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    ma.CreateCenterOfMassAttr(Gf.Vec3f(*center))
    return path


def joint(A, name, parent, child, p0=(0, 0, 0), p1=(0, 0, 0), q0=None, axis=None):
    cls = UsdPhysics.RevoluteJoint if axis else UsdPhysics.Joint
    j = cls.Define(A.stage, M + "/" + name)
    if parent:
        j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([child])
    j.CreateLocalPos0Attr(Gf.Vec3f(*p0))
    j.CreateLocalPos1Attr(Gf.Vec3f(*p1))
    j.CreateLocalRot0Attr(q0 if q0 is not None else Gf.Quatf(1., 0., 0., 0.))
    j.CreateLocalRot1Attr(Gf.Quatf(1., 0., 0., 0.))
    j.CreateCollisionEnabledAttr(False)
    if axis:
        j.CreateAxisAttr(axis)
    else:
        j.CreateExcludeFromArticulationAttr(True)
    return j


def limits(j, axes, lo=1., hi=-1.):
    for axis in axes.split():
        la = UsdPhysics.LimitAPI.Apply(j.GetPrim(), axis)
        la.CreateLowAttr(lo)
        la.CreateHighAttr(hi)


def spring(j, axis, stiffness, damping, target=0.):
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), axis)
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(stiffness)
    d.CreateDampingAttr(damping)
    d.CreateTargetPositionAttr(target)
    return d


def block(A, path, pos, size, mat, pm, bevel=.001):
    A.box(path, pos, size, mat, bevel)
    A.collider_box(path + "Col", pos, size, pm, .0004)


def drive(A, sp, teal, steel, dark, red, pm):
    """One turn at the handwheel gives one at the chuck via the enclosed timing belt."""
    x, y = sp["wheel_xy"]
    a, b = sp["axis"]
    P = ROOT + "/Opener"
    block(A, P + "/Plinth", (a, (y+b)/2, .817), (.266, b-y+.22, .034), teal, pm, .007)

    W = body(A, "wheel", (x, y, WZ), .40, (.0004, .0004, .00072), (0, 0, -.018))
    A.prism(W + "/Disc", (0, 0, -.019), .051, .012, red, 64)
    _prism_hull(A, W + "/Base", .051, 40, -.025, -.013, pm)
    # Eight equally spaced pockets. The two flanks at each pocket are parallel.
    for k in range(8):
        B = W + f"/Land{k}"
        A.xform(B, (0, 0, 0), sp["index_deg"] + 45*k)
        pts = []
        for u in (.022, .044):
            for z in (-.013, 0.):
                pts.extend([(u, .0056, z), ((u+.0056)/math.sqrt(2), (u-.0056)/math.sqrt(2), z)])
        A.make_collider(A.hull(B + "/Block", pts, red), pm, .0004)
    A.prism(P + "/Column", (x, y, .863), .052, .061, teal, 48)
    _prism_hull(A, P + "/ColumnCol", .052, 32, .833, .893, pm)
    A.xform(P + "/Guard", (x, y, WZ))
    G = P + "/Guard"
    S.ring_colliders(A, G + "/Outer", (0, 0), .038, .056, .002, .022, pm, n=36, visual_mat=teal)
    A.prism(G + "/Cap", (0, 0, .012), .026, .020, steel, 48)
    _prism_hull(A, G + "/Boss", .026, 40, .002, .022, pm)
    _tube(A, G + "/Trim", .042, .0382, .022, .0222, steel)
    A.prism(G + "/Nut", (0, 0, .024), .010, .004, dark, 6)
    # A fixed-base articulation gives the bearing a true torque cap.
    base = M + "/Bearing"
    bp = A.xform(base, (x, y, WZ)).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(bp)
    mb = UsdPhysics.MassAPI.Apply(bp)
    mb.CreateMassAttr(.5)
    mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fix = UsdPhysics.FixedJoint.Define(A.stage, M + "/Anchor")
    fix.CreateBody1Rel().SetTargets([base])
    fix.CreateLocalPos0Attr(Gf.Vec3f(x, y, WZ))
    UsdPhysics.ArticulationRootAPI.Apply(fix.GetPrim())
    j = joint(A, "Brake", base, W, axis="Z")
    spring(j, "angular", 0., 100.).CreateMaxForceAttr(sp["brake"])
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(360.)
    joint(A, "Spindle", None, PARTS["tin"], (a, b, Z), axis="Z")
    belt = joint(A, "TimingBelt", W, PARTS["tin"])
    limits(belt, "rotX rotY rotZ")


def can(A, sp, teal, steel, dark, red, pm):
    x, y = sp["axis"]
    T = body(A, "tin", (x, y, Z), 1.1, (.004, .004, .0045), (0, 0, -.063))
    A.prism(T + "/Chuck", (0, 0, -.104), .085, .020, dark, 64)
    _prism_hull(A, T + "/ChuckCol", .085, 40, -.114, -.094, pm)
    C = T + "/Cant"
    cant = rot((math.cos(math.radians(sp["phase"])), math.sin(math.radians(sp["phase"])), 0), sp["tilt"])
    A.xform(C).AddOrientOp().Set(cant)
    tin = A.mat("Tin", (.73, .78, .79), .34, .68)
    ivory = A.mat("Cream", (.99, .79, .45), .53)
    _tube(A, C + "/Wall", .076, .071, -.096, -.003, tin, 96)
    _tube(A, C + "/Band", .0763, .076, -.085, -.018, red, 96)
    for i, z in enumerate((-.079, -.026)):
        _tube(A, C + f"/Pinstripe{i}", .0765, .0763, z, z+.003, ivory, 96)
    for i in range(6):
        B = C + f"/Badge{i}"
        A.xform(B, (0, 0, 0), 60*i)
        A.prism(B + "/Fruit", (.0762, 0, -.052), .018, .001, ivory, 32, axis="X")
        A.prism(B + "/Leaf", (.077, -.004, -.038), .005, .0012, teal, 16, axis="X")
    low = A.pmat("roller", .025, .02, combine="min")
    S.ring_colliders(A, C + "/Sides", (0, 0), .071, .077, -.096, -.006, pm, n=28)
    S.ring_colliders(A, C + "/Seat", (0, 0), .054, .069, -.007, 0., pm, n=36, visual_mat=tin)
    # Sloping sectors match at their common edges. The remaining rise is under the guard.
    for k in range(90):
        pts = []
        for angle in (4*k, 4*k+4):
            t = math.radians(angle)
            offset = abs((angle - (90-sp["seam_deg"]) + 180) % 360 - 180)
            h = .003 + sp["rise"] * max(0., min(1., (sp["ramp"]+3-offset)/sp["ramp"]))
            for r in (.0686, .079):
                for z in (-.006, h):
                    pts.append((r*math.cos(t), r*math.sin(t), z))
        A.make_collider(A.hull(C + f"/Seam{k}", pts, steel), low, .00035)
    A.prism(C + "/Bottom", (0, 0, -.092), .072, .004, tin, 48)
    _prism_hull(A, C + "/Floor", .072, 32, -.094, -.09, pm)
    L = body(A, "lid", (x, y, Z), .038, (.00005, .00005, .00009), (0, 0, .001), cant)
    A.prism(L + "/Centre", (0, 0, .001), .016, .002, steel, 48)
    _prism_hull(A, L + "/Seal", .016, 32, 0., .002, pm, .00025)
    _tube(A, L + "/Paper", .060, .016, 0., .002, ivory, 96)
    S.ring_colliders(A, L + "/Label", (0, 0), .0158, .060, 0., .002, pm, n=28)
    for i, r in enumerate((.019, .042, .046, .052)):
        _tube(A, L + f"/Bead{i}", r, r-.001, .002, .00215, tin, 96)
    # The raised witness bead presents its edge to the guide above the rotating
    # seat. The paper and the bare centre remain at their original height.
    S.ring_colliders(A, L + "/WitnessBead", (0, 0), .055, .060, .002, .002+BEAD,
                     pm, n=28, visual_mat=tin)
    _tube(A, L + "/Witness", .060, .055, .002+BEAD, .0021+BEAD, A.mat("Bright", (.97, .97, .9), .5), 144)
    A.box(L + "/Start", (0, .051, .0022), (.005, .008, .0002), red, .00005)
    kerf = A.mesh(L + "/Cut", [], [], A.mat("Kerf", (.003, .002, .001), .95), double=True)
    kerf.RemoveProperty("primvars:st")
    j = joint(A, "Bridge", T, L, q0=cant)
    j.CreateCollisionEnabledAttr(True)
    limits(j, "transX transY rotZ")
    limits(j, "transZ", -.0003, .007)
    limits(j, "rotX rotY", -4., 4.)
    spring(j, "transZ", 3200., 15.)
    for axis in ("rotX", "rotY"):
        spring(j, axis, .22, .008)


def opener(A, sp, teal, steel, dark, red, pm):
    x, y = sp["axis"]
    y += WY
    P = ROOT + "/Guard"
    A.xform(P, (x, y, HZ))
    window = A.mat("GlassGuard", (.44, .69, .72), .23, opacity=.28)
    block(A, P + "/Post", (-ARM, 0, -.081), (.032, .045, .236), teal, pm, .004)
    block(A, P + "/Foot", (-ARM, 0, -.191), (.066, .080, .016), dark, pm)
    A.prism(P + "/Pin", (-ARM, 0, 0), .014, .054, steel, 32, axis="Y")
    for i in (-1, 1):
        block(A, P + f"/Skirt{i+1}", (-.091, i*.023, .009), (.119, .008, .060), teal, pm)
    block(A, P + "/Roof", (-.09, 0, .047), (.125, .042, .018), teal, pm)
    for i in (-1, 1):
        block(A, P + f"/Rail{i+1}", (0, i*.016, .047), (.065, .019, .018), teal, pm)
        block(A, P + f"/Side{i+1}", (.031*i, 0, .046), (.008, .014, .020), steel, pm)
        block(A, P + f"/Lip{i+1}", (0, i*.020, .010), (.064, .006, .06), window, pm)
    block(A, P + "/Web", (0, 0, .047), (.018, .014, .018), steel, pm)
    # Relieve the lower edge of this fixed end plate for the pressed witness bead.
    block(A, P + "/End", (.036, 0, .015), (.006, .046, .074), teal, pm)
    pivot = (x-ARM, y, HZ)
    q = rot((0, 1, 0), UP)
    H = body(A, "head", pivot, .34, (.00025, .00135, .00135), (.095, 0, 0), q)
    block(A, H + "/Arm", (.070, .011, -.006), (.138, .007, .012), steel, pm)
    block(A, H + "/Yoke", (ARM, 0, -.007), (.016, .028, .012), dark, pm)
    # A floating cross-pin balances the pressure on both sides of the stems.
    # A lone press tips it until an end bears on a fixed cheek.
    center = Gf.Vec3f(*pivot) + q.Transform(Gf.Vec3f(ARM, 0., 0.))
    B = body(A, "rocker", tuple(center), .064, (6.e-6, 2.e-5, 2.e-5), orientation=q)
    pivot_pin = joint(A, "Equalizer", H, B, (ARM, 0., 0.), axis="Y")
    pivot_pin.CreateLowerLimitAttr(-29.)
    pivot_pin.CreateUpperLimitAttr(29.)
    spring(pivot_pin, "angular", .0009, .00015)
    block(A, B + "/Link", (0., 0., 0.), (.032, .007, .006), steel, pm)
    for i in (-1, 1):
        block(A, P + f"/Cheek{i+1}", (i*.022, 0., -.017), (.010, .009, .005), dark, pm)
        pad = A.prism(B + f"/Handle{i+1}", (i*.018, 0, 0), .006, .016, red, 32, axis="X")
        A.make_collider(pad, pm, .00035)
    # The heel of the lever turns inside the post bearing.
    UsdPhysics.FilteredPairsAPI.Apply(A.stage.GetPrimAtPath(H)).CreateFilteredPairsRel().SetTargets([P+"/PostCol"])
    j = joint(A, "Pivot", None, H, pivot, axis="Y")
    j.CreateLowerLimitAttr(UP)
    j.CreateUpperLimitAttr(4.)
    spring(j, "angular", .035, .003, UP-22.)
    white = A.mat("WhiteStem", (.93, .93, .92), .43)
    mint = A.mat("ShoeStem", (.2, .92, .7), .35)
    for name, (dy, dz, k) in SLIDES.items():
        rest = (ARM, dy, dz)
        p = Gf.Vec3f(*pivot) + q.Transform(Gf.Vec3f(*rest))
        B = body(A, name, tuple(p), .042, (2.5e-5, 2.5e-5, 4e-6), (0, 0, .026), q)
        radius = .009 if name == "cutter" else .006
        wheel = A.prism(B + "/Roller", (0, 0, radius), radius, .003 if name == "cutter" else .005,
                        steel if name == "cutter" else dark, 48, axis="Y")
        A.make_collider(wheel, A.pmat("roller", .025, .02, combine="min"), .0003)
        A.prism(B + "/Axle", (0, 0, radius), .003, .008, dark, 20, axis="Y")
        A.prism(B + "/Stem", (0, 0, (.020-dz+radius)/2), .0032, .020-dz-radius,
                white if name == "cutter" else mint, 16)
        j = joint(A, name+"Slide", H, B, rest)
        limits(j, "transX transY rotX rotY rotZ")
        limits(j, "transZ", 0., .012)
        spring(j, "transZ", k, 27.)
    # The seam passes under a stationary splash guard, open only at the roller pair.
    P = ROOT + "/Guard/Rim"
    S.ring_colliders(A, P + "/Cover", (0, -WY), .070, .086, -.041, -.039, pm,
                     n=48, skip=lambda a: abs(a-90.) < 16., visual_mat=teal)
    for i in (-1, 1):
        block(A, P + f"/Bracket{i+1}", (i*.084, -WY, -.061), (.006, .015, .040), teal, pm)
        block(A, P + f"/Stay{i+1}", (i*.090, -WY, -.123), (.007, .015, .086), steel, pm)
        block(A, P + f"/Link{i+1}", (i*.087, -WY, -.081), (.012, .015, .006), teal, pm)
    # Readout panel repeats the two stem scales and the tension scale on the chuck.
    F = ROOT + "/Panel"
    A.xform(F, (x+.119, y-.026, .937))
    block(A, F + "/Housing", (0, 0, -.026), (.028, .136, .15), dark, pm, .005)
    block(A, F + "/Foot", (0, 0, -.094), (.044, .143, .018), teal, pm)
    amber = A.mat("Amber", (1., .36, .012), .35, emissive=(1., .24, .02))
    blue = A.mat("CollarGauge", (.10, .64, .98), .35, emissive=(.04, .40, .75))
    for i in range(11):
        seg = A.box(F + f"/HubBar{i}", (.016, -.010+.0038*i, .045),
                    (.002, .0029, .005), blue, .0003)
        if i:
            UsdGeom.Imageable(seg).MakeInvisible()
    alarm = A.mat("CollarDamage", (.9, .01, .01), .35, emissive=(1., .01, .01))
    for name, y, mat in (("HubAmber", .043, amber), ("HubRed", .058, alarm)):
        lamp = A.prism(F + "/" + name, (.016, y, .045), .004, .003, mat, 24, axis="X")
        UsdGeom.Imageable(lamp).MakeInvisible()
    lamp = A.prism(PARTS["shoe"] + "/Amber", (0, 0, .055), .0034, .016, amber, 16)
    UsdGeom.Imageable(lamp).MakeInvisible()
    for k, mat in enumerate((white, mint, red)):
        z = .029 - k*.032
        for n in range(9):
            A.box(F + f"/Tick{k}_{n}", (.0145, -.056+n*.014, z-.008), (.001, .001, .007 if n%2==0 else .004), steel, .0001)
        for i in range(41):
            bar = A.box(F + f"/Bar{k}_{i}", (.015, -.056+.0028*i, z), (.002, .0023, .009), mat, .0003)
            if i:
                UsdGeom.Imageable(bar).MakeInvisible()
        lamp = A.prism(F + f"/Alert{k}", (.016, .059, z-.008), .004, .003, amber, 24, axis="X")
        UsdGeom.Imageable(lamp).MakeInvisible()


def add_keeper(A, sp, steel, pm):
    """Folded leaf on the splash guard. Model its root flexure as a sprung hinge.
    Keep the tracked frame concentric and world-aligned at rest, regardless of clocking."""
    x, y = sp["axis"]
    phi = sp["keeper_deg"]
    a = math.radians(phi)
    u, v = math.cos(a), math.sin(a)
    pivot = (.084*u, .084*v, 0.)
    B = body(A, "keeper", (x, y, .963+BEAD), .006, (1.2e-6, 1.2e-6, 2.e-6),
             pivot)
    P = B + "/Leaf"
    A.xform(P, (0, 0, 0), phi)
    brass = A.mat("SpringBronze", (.87, .46, .11), .31, .68)
    block(A, P+"/Back", (.074, 0, 0), (.021, .009, .001), brass, pm, .0002)
    block(A, P+"/Fold", (.064, 0, -.0033), (.001, .009, .0066), brass, pm, .0002)
    inner = .060 - sp["keeper_overlap"]
    block(A, P+"/Toe", ((inner+.0645)/2, 0, -.0069),
          (.0645-inner, .009, .0008), steel, pm, .0002)
    A.prism(ROOT+"/Guard/Rivet", (x+pivot[0], y+pivot[1], .962+BEAD/2), .003, .003+BEAD, steel, 24)
    q = rot((0, 0, 1), phi)
    j = joint(A, "LeafSpring", None, B, (x+pivot[0], y+pivot[1], .963+BEAD), pivot, q, "Y")
    j.CreateLocalRot1Attr(q)
    j.CreateLowerLimitAttr(0.)
    j.CreateUpperLimitAttr(18.)
    spring(j, "angular", .0045, .000025, -.12)


def add_guide(A, sp, steel, pm):
    """Opposite the toe, the lid edge bears on a sprung radial feeler.
    The toe and guide move together when the slotted guard is adjusted."""
    x, y = sp["axis"]
    phi = sp["keeper_deg"] + 180.
    a = math.radians(phi)
    face = .060 + sp["keeper_overlap"] + sp["guide_play"]
    centre = (face*math.cos(a), face*math.sin(a), 0.)
    B = body(A, "guide", (x, y, .965), .032, (1.1e-5, 1.1e-5, 1.5e-5), centre)
    P = B + "/Finger"
    A.xform(P, (0, 0, 0), phi)
    bronze = A.mat("SpringBronze", (.87, .46, .11), .31, .68)
    polished = A.pmat("roller", .025, .02, combine="min")
    block(A, P+"/Blade", (face+.0004, 0, -.00615), (.0008, .010, .0123), bronze, polished, .00015)
    mount = ROOT+"/Guard/GuideHousing"
    A.xform(mount, (x, y, .965), phi)
    for i in (-1, 1):
        block(A, mount+f"/Cheek{i+1}", (.081, i*.0095, -.001), (.014, .003, .010), steel, pm)
    block(A, mount+"/Cap", (.081, 0, .0055), (.014, .022, .003), bronze, pm)
    block(A, P+"/Spine", ((.082+face)/2, 0, .0006), (.082-face, .014, .0012), steel, pm, .0002)
    # The polished blade clears the high side of the canted seat. The formed
    # edge of the lid overlaps it vertically during a low sideways slide.
    q = rot((0, 0, 1), phi)
    j = joint(A, "GuideFlexure", None, B, (x, y, .965), q0=q)
    j.CreateLocalRot1Attr(q)
    limits(j, "transY transZ rotX rotY rotZ")
    limits(j, "transX", 0., .005)
    spring(j, "transX", 1450., 4., -.00003)
    amber = A.mat("Amber", (1., .36, .012), .35, emissive=(1., .24, .02))
    red = A.mat("SetIndicator", (.85, .008, .008), .35, emissive=(1., .01, .01))
    for name, offset, mat in (("GuideAmber", -.012, amber), ("GuideRed", .012, red)):
        light = A.prism(ROOT+"/Panel/"+name, (.016, offset, -.053), .0045, .003, mat, 24, axis="X")
        UsdGeom.Imageable(light).MakeInvisible()


def keeper_pitch(q):
    # Magnitude of tilt from the neutral plane.
    w, x, y, z = map(float, q)
    return math.degrees(math.atan2(2*math.hypot(x, y)*math.hypot(w, z), 1-2*(x*x+y*y)))


def add_task(A, spec):
    mats = (A.mat("Enamel", (.022, .25, .235), .32, .32),
            A.mat("Inox", (.75, .78, .80), .29, .75),
            A.mat("Graphite", (.034, .048, .060), .42, .2),
            A.mat("Tomato", (.79, .085, .028), .38, .1), A.pmat("steel", .42, .36))
    A.xform(M)
    can(A, spec, *mats)
    drive(A, spec, *mats)
    opener(A, spec, *mats)
    add_keeper(A, spec, mats[1], mats[-1])
    add_guide(A, spec, mats[1], mats[-1])
    add_tray(A, spec)
    return {"opener": M}


def post_build(H, spec):
    from robodiy_sim import bimanual as BIM
    return BIM.add_second_arm(H, spec, None)


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Guard/" in p or "/Opener/" in p or "/Panel/" in p: return "guard"
    if "/Tray" in p: return "tray"
    if "/Bench/" in p: return "bench"
    return None


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers), on BOTH arms",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 113,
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
    return {"overview": MAIN_CAM,
            "rim": ((.47, -.035, 1.345), (.46, .055, .95), 38.),
            "drive": ((.395, -.375, 1.23), (.405, -.365, .92), 42.),
            "head": ((.465, .125, 1.30), (.46, .124, 1.020), 44.),
            "scales": ((.835, .098, .927), (.593, .098, .927), 28.),
            "tray": ((.58, -.23, 1.24), (.46, -.148, .84), 30.)}


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def yaw(q):
    w, x, y, z = map(float, q)
    return math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def wrap(a):
    return (a + 180.) % 360. - 180.


def new_cut():
    return {"arcs": [], "turn": 0., "pierces": 0, "freed": False, "relief": False,
            "last_step": -100, "force": 0., "display": None, "bars": [0, 0, 0]}


def union(arcs, start, end):
    """Insert an unwrapped sweep, splitting at the witness mark, and merge touching ends."""
    a, b = sorted((start, end))
    a, b = a % 360., a % 360. + b-a
    pieces = arcs + [(a, min(b, 360.))]
    if b > 360.:
        pieces.append((0., b-360.))
    merged = []
    for l, r in sorted(pieces):
        if merged and merged[-1][1] >= l - CUT_JOIN_DEG:
            merged[-1] = (merged[-1][0], max(merged[-1][1], r))
        else:
            merged.append((l, r))
    if merged[0][0] + 360. - merged[-1][1] <= CUT_JOIN_DEG:
        merged[0] = (0., merged[0][1])
        merged[-1] = (merged[-1][0], 360.)
    return merged


def inside(arcs, a):
    return any((a-l+.06) % 360. <= r-l+.12 for l, r in arcs)


def loads(env, st):
    """Read each stem relative to the tilted carriage, along its own spring."""
    p, q = env.parts["head"].get_world_pose()
    w, x, y, z = map(float, q)
    s, c = 2*(x*z+w*y), 1-2*(x*x+y*y)
    def force(key):
        r, _ = env.parts[key].get_world_pose()
        _, dz, k = SLIDES[key]
        d = s*float(r[0]-p[0]) + c*float(r[2]-p[2])-dz
        if key == "cutter" and st["relief"]:
            d -= .002
        return max(0., k*d)
    return force("cutter"), force("shoe"), math.degrees(math.atan2(s, c))


def relief(env, st, opened):
    # Snap through the sheet. The spring perch takes up 2 mm when the wheel enters a kerf.
    if opened != st["relief"]:
        st["relief"] = opened
        drive = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(M + "/cutterSlide"), "transZ")
        drive.GetTargetPositionAttr().Set(.002 if opened else 0.)


def on_contact_wants(a, b):
    return {a, b} == {"cutter", "tin"} or (b == "wheel" and a.startswith("tool:"))


def wheel_jaws(env, st, name, points):
    """The recorder gives two jaws one tool name. Split their contact impulses at
    the hand midplane before taking each jaw's net push over the record tick."""
    from robodiy_sim.env import TOOL_KIND, quat_to_mat
    if TOOL_KIND.get(name[5:].removeprefix("L.")) != "fingers":
        return
    left = name.startswith("tool:L.")
    robot = env.robot if left == (env.arm == "left") else env.other("robot")
    p, q = robot.end_effector.get_world_pose()
    axis = quat_to_mat(q)[:, 1]
    pair = st.setdefault("jaws", {}).setdefault(name, np.zeros((2, 3)))
    for pos, impulse in points:
        pair[int(np.dot(np.subtract(pos, p), axis) > 0)] += impulse


def on_contact(env, a, b, points, friction=()):
    st = getattr(env, "_cut", None)
    if b == "wheel":
        if st:
            wheel_jaws(env, st, a, points)
        return
    if not st or st["freed"] or not any(abs(f[2]) > 1.e-6 for p, f in points):
        return
    step = env.world.current_time_step_index
    if st["last_step"] == step:
        return
    angle = yaw(env.parts["tin"].get_world_pose()[1])
    prev = st["turn"]
    now = prev + wrap(angle-prev)
    f, _, _ = loads(env, st)
    arcs = st["arcs"]
    if step == st["last_step"]+1 and st["relief"] and st["force"] >= 7. and inside(arcs, prev):
        # Interpolate the loss of working load, leaving a real gap even on a fast pass.
        frac = 1. if f >= 7. else (st["force"]-7.) / (st["force"]-f)
        tip = prev+(now-prev)*frac
        # The rolling nip has finite width (0.12 degrees). Small elastic recoil while
        # adjusting the handle must not make the blade climb out of its own cut.
        arcs = union(arcs, min(prev, tip)-.06, max(prev, tip)+.06)
    if not inside(arcs, now) and f >= env.spec["pierce_N"] and not st["relief"]:
        if not arcs:
            st["start"] = wrap(now)
        arcs = union(arcs, now-1.5, now+1.5)
        st["pierces"] += 1
        env.event("puncture", angle=round(now, 4), load_N=round(f, 2))
    st.update(turn=now, arcs=arcs, last_step=step, force=f)
    relief(env, st, inside(arcs, now))
    if len(arcs) == 1 and arcs[0][0] == 0. and arcs[0][1] >= 360.-1.e-6:
        st["freed"] = True
        j = UsdPhysics.Joint.Get(env.stage, M + "/Bridge")
        j.GetJointEnabledAttr().Set(False)
        env.event("lid_free", label="The last bridge has been cut")


def visible(env, path, show):
    UsdGeom.Imageable(env.stage.GetPrimAtPath(path)).GetVisibilityAttr().Set("inherited" if show else "invisible")


def readout(env, st, values):
    for i, f in enumerate(values):
        old, new = st["bars"][i], min(40, round(f*(4 if i == 2 else 1)))
        if new == old:
            continue
        for j in range(min(old, new)+1, max(old, new)+1):
            visible(env, ROOT + f"/Panel/Bar{i}_{j}", new > old)
        st["bars"][i] = new
    for i, limit in ((1, 19.), (2, 4.)):
        high = values[i] >= limit
        if high != st.get(i, False):
            visible(env, ROOT + f"/Panel/Alert{i}", high)
            if i == 1:
                visible(env, PARTS["shoe"] + "/Amber", high)
            st[i] = high
    if not st["arcs"] or st["arcs"] == st["display"]:
        return
    # A visual mesh in lid coordinates. Only its dark printed witness surface changes.
    pts, indices = [], []
    for a, b in st["arcs"]:
        n = max(1, math.ceil((b-a)/3))
        for j in range(n+1):
            t = math.radians(90-a-(b-a)*j/n)
            if j:
                k = len(pts)
                indices.extend((k-2, k, k+1, k-1))
            pts.extend((r*math.cos(t), r*math.sin(t), .00235+BEAD) for r in (.055, .060))
    m = UsdGeom.Mesh.Get(env.stage, PARTS["lid"] + "/Cut")
    m.GetPointsAttr().Set(pts)
    m.GetFaceVertexCountsAttr().Set([4]*(len(indices)//4))
    m.GetFaceVertexIndicesAttr().Set(indices)
    st["display"] = st["arcs"]


def bridge_load(env, st):
    """As metal disappears, move the effective support to the surviving arc's centroid.
    Both anchors are in material coordinates. Their zero-extension frames stay coincident."""
    if st["freed"]:
        return 0.
    arcs = st["arcs"]
    if "anchor" not in st:
        j = UsdPhysics.Joint.Get(env.stage, M + "/Bridge")
        st.update(joint=j, cant=j.GetLocalRot0Attr().Get(), anchor=Gf.Vec3f(0.), update_at=270.)
    cut = sum(b-a for a,b in arcs)
    if cut >= st["update_at"] and cut < 360.-1.e-6:
        # Subtract the cut arcs' first moments from the full circle's zero moment.
        length = math.radians(360.-cut)
        points = [(math.radians(a), math.radians(b)) for a,b in arcs]
        sx = sum(math.cos(b)-math.cos(a) for a,b in points)
        sy = sum(math.sin(a)-math.sin(b) for a,b in points)
        r = Gf.Vec3f(.058*sx/length, .058*sy/length, 0.)
        st["joint"].GetLocalPos0Attr().Set(st["cant"].Transform(r))
        st["joint"].GetLocalPos1Attr().Set(r)
        st.update(anchor=r, update_at=cut+1.)
    p, q = env.parts["tin"].get_world_pose()
    u, v = env.parts["lid"].get_world_pose()
    frame = Gf.Quatf(*map(float, q))*st["cant"]
    axis = frame.Transform(Gf.Vec3f(0., 0., 1.))
    dr = Gf.Quatf(*map(float, v)).Transform(st["anchor"])-frame.Transform(st["anchor"])
    return max(0., 3200.*Gf.Dot(Gf.Vec3f(*map(float, u-p))+dr, axis))


def warning(env, st, lamp, high):
    # A short off-delay preserves a glance at a load that has just relaxed.
    now = env.world.current_time
    if high:
        st[lamp+"_until"] = now + WARNING_HOLD_S
    on = now <= st.get(lamp+"_until", -1.)
    if on != st.get(lamp, False):
        visible(env, ROOT+"/Panel/"+lamp, on)
        st[lamp] = on
    return on


def edge_witness(env, st):
    pair = env.contact_tick.get("cutter|tin")
    push = env._contact_row(pair)["N"] if pair else 0.
    limit = env.spec["edge_yield_N"]
    warning(env, st, "EdgeAmber", push >= WARNING_FRACTION*limit)
    history = st.setdefault("edge_history", [])
    distance = abs(st["turn"]-st.get("edge_prev", st["turn"]))
    st["edge_prev"] = st["turn"]
    history.append((push, distance))
    del history[:-3]
    if len(history) == 3 and sum(d for _, d in history) >= .2:
        if sorted(f for f, _ in history)[1] > limit and not st.get("edge_curled"):
            st["edge_curled"] = True
            visible(env, ROOT+"/Panel/EdgeRed", True)
            env.event("edge_curled", label="The rolling nip folded the edge inward")


def hub_reading(env, st, jaws):
    push = 0.
    for pair, tick in env.contact_tick.items():
        hand, part = pair.split("|")
        if part == "wheel" and hand.startswith(("robot:", "tool:")):
            push += max(env._contact_row(tick)["N"], jaws.get(hand, 0.))
    push = round(push, 3)
    old, new = st.get("hub_segments", 0), min(10, round(push))
    for i in range(min(old, new)+1, max(old, new)+1):
        visible(env, ROOT + f"/Panel/HubBar{i}", new > old)
    st["hub_segments"] = new
    warning(env, st, "HubAmber", push >= WARNING_FRACTION*HUB_LIMIT_N)
    recent = st.setdefault("hub_history", [])
    recent.append(push)
    del recent[:-3]
    if len(recent) == 3 and not st.get("hub_cracked"):
        median = sorted(recent)[1]
        if median > HUB_LIMIT_N:
            st["hub_cracked"] = True
            visible(env, ROOT+"/Panel/HubRed", True)
            env.event("wheel_collar_cracked", median_N=median, limit_N=HUB_LIMIT_N)
    return push


def pan_readings(env, st):
    pos, q = env.parts["pan"].get_world_pose()
    w, x, y, z = map(float, q)
    # Third row of the world-from-pan rotation, for vertical probe travel.
    ax, ay = 2*(x*z-w*y), 2*(y*z+w*x)
    dials = [round(1000*(float(pos[2])-PAN_Z+ax*u+ay*v), 2) + 0. for u, v in PAN_PINS]
    if "bed_inverse" not in st:
        st["bed_inverse"] = bed_quat(env.spec).GetInverse()
    local = st["bed_inverse"] * Gf.Quatf(*map(float, q))
    lw = local.GetReal()
    lx, ly, lz = local.GetImaginary()
    bend = round(keeper_pitch((lw, lx, ly, lz)), 4)
    current = [max(-DIAL_COUNTS, min(DIAL_COUNTS, round(100*d))) for d in dials]
    for i, (new, old) in enumerate(zip(current, st.get("pan_digits", (0, 0, 0)))):
        if new == old:
            continue
        path = ROOT+f"/Panel/Dial{i}"
        if (new < 0) != (old < 0):
            visible(env, path+"/Minus", new < 0)
        for n, (a, b) in enumerate(zip(f"{abs(old):03d}", f"{abs(new):03d}")):
            if a != b:
                before, after = DIGIT_SEGMENTS[int(a)], DIGIT_SEGMENTS[int(b)]
                for segment in set(before) ^ set(after):
                    visible(env, path+f"/Digit{n}_{segment}", segment in after)
    st["pan_digits"] = current
    limit = env.spec["pan_yield_deg"]
    warning(env, st, "PanAmber", bend >= WARNING_FRACTION*limit)
    recent = st.setdefault("pan_history", [])
    recent.append((bend, 2*(ly*lz+lw*lx), 2*(lw*ly-lx*lz)))
    del recent[:-3]
    if len(recent) == 3:
        median, roll, pitch = sorted(recent)[1]
        residual = max(0., median-limit) if median > round(limit, 4) else 0.
        if residual > st.get("pan_set_deg", 0.):
            if not st.get("pan_set_deg"):
                visible(env, ROOT+"/Panel/PanRed", True)
                env.event("pan_flexure_set", bend_deg=median)
            st["pan_set_deg"] = residual
            clock = math.radians(env.spec["pan_clock"])
            cs, sn = math.cos(clock), math.sin(clock)
            roll, pitch = cs*roll+sn*pitch, -sn*roll+cs*pitch
            norm = math.hypot(roll, pitch)
            prim = env.stage.GetPrimAtPath(M+"/PanFlexure")
            for axis, direction in (("rotX", roll), ("rotY", pitch)):
                UsdPhysics.DriveAPI(prim, axis).GetTargetPositionAttr().Set(residual*direction/norm)
    return bend, dials


def extra_state(env):
    st = getattr(env, "_cut", None)
    if st is None:
        st = env._cut = new_cut()
    a = yaw(env.parts["tin"].get_world_pose()[1])
    if env.world.current_time_step_index != st["last_step"]:
        st["turn"] += wrap(a-st["turn"])
        relief(env, st, inside(st["arcs"], a))
    f, shoe, pitch = loads(env, st)
    tension = bridge_load(env, st)
    readout(env, st, (f, shoe, tension))
    bend = keeper_pitch(env.parts["keeper"].get_world_pose()[1])
    if (bend >= 1.) != st.get("warning", False):
        st["warning"] = bend >= 1.
        visible(env, ROOT + "/Panel/Alert0", st["warning"])
    g, _ = env.parts["guide"].get_world_pose()
    x, y = env.spec["axis"]
    travel = round(1000.*math.hypot(float(g[0])-x, float(g[1])-y), 2)
    if (travel >= .15) != st.get("guide_warning", False):
        st["guide_warning"] = travel >= .15
        visible(env, ROOT + "/Panel/GuideAmber", st["guide_warning"])
    history = st.setdefault("guide_history", [])
    history.append(travel)
    del history[:-3]
    # Beyond elastic travel the unloaded position acquires a permanent offset.
    if len(history) == 3:
        residual = max(0., sorted(history)[1] - .90)
        if residual > st.get("guide_set_mm", 0.):
            if not st.get("guide_set_mm"):
                visible(env, ROOT + "/Panel/GuideRed", True)
            st["guide_set_mm"] = residual
            drive = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(M + "/GuideFlexure"), "transX")
            drive.GetTargetPositionAttr().Set(residual*.001-.00003)
    jaw_N = {name: round(30*sum(math.hypot(*v) for v in pair), 3)
             for name, pair in st.pop("jaws", {}).items()}
    hub = hub_reading(env, st, jaw_N)
    edge_witness(env, st)
    pan_deg, pan_mm = pan_readings(env, st)
    st["row"] = {"other_vacuum": bool(env.other("vacuum")), "hub_N": hub, "hub_amber": st.get("HubAmber", False), "hub_red": st.get("hub_cracked", False),
                 "edge_amber": st.get("EdgeAmber", False), "pan_amber": st.get("PanAmber", False), "pan_deg": pan_deg, "pan_dials_mm": pan_mm, "guide_mm": travel, "jaw_N": jaw_N, "keeper_deg": round(bend, 4), "cutter_N": round(f, 4), "shoe_N": round(shoe, 4), "bridge_N": round(tension, 4),
                 "head_deg": round(pitch, 4), "turn_deg": round(st["turn"], 5), "first_deg": st.get("start"),
                 "cut_deg": round(sum(b-a for a, b in st["arcs"]), 7), "pierces": st["pierces"], "free": st["freed"]}
    return st["row"]


def privileged_observation(env):
    sp = env.spec
    st = env._cut
    # The concealed slide has a panel indicator. Its assembly setting is ungraduated.
    objs = {n: {k: np.round(v, 6).tolist() for k, v in env.part_state(n).items() if k in ("pos", "quat_wxyz")} for n in PARTS if n not in ("guide", "pan")}
    # Suppress signed zero in sub-resolution hinge motion at the resting stop.
    objs["keeper"]["quat_wxyz"] = [v + 0. for v in objs["keeper"]["quat_wxyz"]]
    x, y = sp["axis"]
    fx = {"chuck_xy": [x, y], "seat_z": Z, "tray": sp["tray"], "lid_radius": .060, "lid_thickness": .002,
          "wheel_xy": sp["wheel_xy"], "wheel_top_z": WZ, "slots_deg": (sp["index_deg"]+yaw(objs["wheel"]["quat_wxyz"])) % 45.,
          "wheel": "8 slots on 32 mm radius, width 11.2 mm, 13 mm deep, guard radii 26 to 38 mm, top 22 mm above wheel",
          "lever_xy": [x, y+WY], "lever": "balancing cross-pin radius 6 mm at 145 mm from pivot, two 18 by 13 mm windows at x +/-18 mm, roof z 1.056",
          "scales": {k: st["row"][k] for k in ("cutter_N", "shoe_N", "bridge_N", "head_deg", "guide_mm", "hub_amber", "hub_red", "edge_amber", "pan_amber")},
          "dark_arcs_deg": [[round(a, 5), round(b, 5)] for a,b in st["arcs"]]}
    fx["pan_gauge_xy"] = list(PAN_PINS)
    fx["scales"]["hub_N"] = st["hub_segments"]
    fx["scales"]["pan_dials_mm"] = [max(-9.99, min(9.99, d)) for d in st["row"]["pan_dials_mm"]]
    return {"objects": objs, "fixtures": fx}
