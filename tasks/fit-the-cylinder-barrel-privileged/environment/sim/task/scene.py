"""A two-stroke service stand. All working dimensions in metres unless marked."""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)


TASK_ID = "fit-the-cylinder-barrel"
TITLE = "Fit the cylinder barrel"
GOAL = "Refit the cylinder barrel over the ringed piston and prove a full return stroke."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "Spring sectors, rotary grooves and guided stroke · print and change service"
INTRO_LINE = "Two arms · locating pins under the rings · three prints"
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True

MAIN_CAM = ((1.37, -.48, 1.42), (.39, -.055, .96), 28.)
PIP_OFF = (.135, -.050, .032)
PIP_FOCAL = 39.
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
IK_SMOOTH = FAST_CONTACTS = True
ART = ROOT + "/Stand/Slide"
Z = .895
GROOVES = {"top": .045, "bottom": .037}
PARTS = {"probe": ART + "/Indicator", "barrel": ROOT + "/Cylinder", "piston": ART + "/Piston"}
for g in GROOVES:
    PARTS[g] = ART + "/" + g
    for i in range(3):
        PARTS[g+str(i)] = ART + "/" + g+str(i)
SEALABLE = dict.fromkeys(PARTS, False)
DECLARED_JOINTS = [ART + "/"]

def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y



def make_spec(seed, variant=None):
    rng = np.random.default_rng(81001 + int(seed))
    j = lambda s: round(float(rng.uniform(-s, s)), 5)
    pins = [(-13., 0.), (0., 13.), (13., -13.)][int(rng.integers(3))]
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT,
        "robot_base": [0., -.32, BT + .012], "clear_top_z": Z + .13,
        "center_xy": [.477+j(.012), j(.012)], "rack_xy": [.405+j(.015), -.31+j(.018)],
        "grooves": {g: {"z": Z+h, "pin": pins[i], "gap": -28+j(1.5),
                         "spring": 950+j(90)} for i,(g,h) in enumerate(GROOVES.items())},
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "takeup_m": round(float(rng.uniform(.0131,.01525)),6),
        "hidden": ["grooves.*.pin", "grooves.*.spring", "takeup_m"],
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


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def _fixed_base_articulation(A, path, base_pos):
    st = A.stage
    root = UsdGeom.Xform.Define(st, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(True)
    pa.CreateSolverPositionIterationCountAttr(48); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, path + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([path + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return path + "/Base"



def post_build(H, spec):
    from robodiy_sim import bimanual as BIM
    return dict(BIM.add_second_arm(H, spec, None))


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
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



def box(A, path, p, size, mat, pm, off=.0002):
    A.box(path, p, size, mat, min(.0006, min(size)/6))
    A.collider_box(path+"Col", p, size, pm, off)


def joint(A, name, parent, child, offset, yaw, axis, limits, k, damping, force, target=0., rotary=False):
    cls = UsdPhysics.RevoluteJoint if rotary else UsdPhysics.PrismaticJoint
    j = cls.Define(A.stage, ART + "/" + name)
    j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([child])
    j.CreateAxisAttr(axis)
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float,offset)))
    j.CreateLocalRot0Attr(_q(yaw))
    j.CreateLocalPos1Attr(Gf.Vec3f(0,0,0))
    j.CreateLocalRot1Attr(_q(0))
    j.CreateCollisionEnabledAttr(False)
    if limits:
        j.CreateLowerLimitAttr(limits[0])
        j.CreateUpperLimitAttr(limits[1])
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular" if rotary else "linear")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(float(k))
    d.CreateDampingAttr(damping)
    d.CreateMaxForceAttr(force)
    d.CreateTargetPositionAttr(target)
    d.CreateTargetVelocityAttr(0.)


def add_ring(A, sp, g, pin_mat, oil, ink):
    """The sectors overlap at scarf joints. Only the steel at the split is relieved."""
    c = sp["center_xy"]
    data = sp["grooves"][g]
    z, pin, yaw = data["z"], data["pin"], data["gap"]
    pk = PARTS["piston"] + "/Key_" + g
    A.xform(pk, (0,0,GROOVES[g]), pin)
    box(A, pk+"/Brass", (.01795,0,0), (.0022,.003,.00135), pin_mat, oil, .00008)
    carrier = PARTS[g]
    h = S.rigid(A, carrier, (*c,z), yaw, .025)
    UsdPhysics.MassAPI(h).CreateDiagonalInertiaAttr(Gf.Vec3f(.00002,.00002,.000045))
    joint(A, g+"Bearing", PARTS["piston"], carrier, (0,0,GROOVES[g]), yaw,
          "Z", None, 0., 2., .024, rotary=True)
    iron = A.mat("Ring", (.105,.12,.14), .32,.55)
    for i in range(3):
        f = PARTS[g+str(i)]
        angle = yaw + 120*i
        dx,dy = _rot(angle,.0017,0)
        h = S.rigid(A, f, (c[0]+dx,c[1]+dy,z), angle, .012)
        mass = UsdPhysics.MassAPI(h)
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(5e-6,5e-6,8e-6))
        mass.CreateCenterOfMassAttr(Gf.Vec3f(.016,0,0))
        overlap = [PARTS[g+str(j)] for j in range(i)]
        if overlap:
            UsdPhysics.FilteredPairsAPI.Apply(h).CreateFilteredPairsRel().SetTargets(overlap)
        dx,dy = _rot(i*120,.0017,0)
        joint(A, g+"Spring"+str(i), carrier, f, (dx,dy,0), i*120,
              "X", (-.00186,0.), data["spring"], 4., 5., .00012)
        # A 3.5 mm split with a wider pocket on the inside of each end.
        runs = [(-62,62,.018,12)] if i else [
            (-62,-8,.018,6), (-8,-4.8,.01964,1), (4.8,8,.01964,1), (8,62,.018,6)]
        for n,(a,b,ri,count) in enumerate(runs):
            r = f+"/Run"+str(n)
            _arc(A,r,ri,.02095,-.00075,.00075,a,b,iron,2*count)
            _arc(A,r+"Line",.02094,.02098,-.00016,.00016,a,b,ink,2*count)
            _arc(A,r+"Gauge",.01990,.02007,.000748,.00076,a,b,ink,2*count)
            da = (b-a)/count
            for m in range(count):
                pts = []
                for theta in (a+m*da,a+(m+1)*da):
                    for radius,hgt in [(ri/math.cos(math.radians(da/2)),.00074),(.02030,.00075)]:
                        pts.extend([(*_rot(theta,radius,0),v) for v in [-hgt,hgt]])
                hull = A.hull(r+"C"+str(m), pts, None)
                A.make_collider(hull,oil,.00008)
                UsdGeom.Imageable(hull).MakeInvisible()

        # A barrel-faced ring rolls over the lead and both port edges. Use round-ended
        # chords for the outer face so the facets never present a knife edge to the bore.
        spans = [(-62,62,12)] if i else [(-62,-6.65,6),(6.65,62,6)]
        for n,(lo,hi,count) in enumerate(spans):
            step = (hi-lo)/count
            half = math.radians(step/2)
            for j in range(count):
                theta = lo+(j+.5)*step
                xy = _rot(theta,.0203*math.cos(half),0)
                face = UsdGeom.Capsule.Define(A.stage, f+f"/Face{n}_{j}")
                face.CreateAxisAttr("Y")
                face.CreateRadiusAttr(.00065)
                face.CreateHeightAttr(.0406*math.sin(half))
                pose = UsdGeom.XformCommonAPI(face)
                pose.SetTranslate(Gf.Vec3d(*xy,0.))
                pose.SetRotate(Gf.Vec3f(0.,0.,theta))
                A.make_collider(face.GetPrim(),oil,.00008)
                face.MakeInvisible()


def stand(A,sp):
    x,y = sp["center_xy"]
    p = ROOT + "/Stand/Benchplate"
    A.xform(p,(x,y,Z))
    teal = A.mat("Teal",(.035,.23,.26),.42,.35)
    steel = A.mat("Guide",(.38,.44,.48),.28,.75)
    alum = A.mat("PistonAl",(.65,.68,.69),.32,.65)
    ink = A.mat("Witness",(.94,.23,.025),.4,.05)
    pin = A.mat("Brass",(.96,.63,.085),.24,.5)
    oil = A.pmat("oil",.035,.025,"min")
    dry = A.pmat("cast",.42,.36)
    box(A,p+"/Foot",(0,-.026,-.086),(.156,.236,.018),teal,dry)
    box(A,p+"/Back",(0,.045,-.044),(.084,.064,.066),teal,dry)
    for s,n in [(-1,"R"),(1,"L")]:
        box(A,p+"/Rail"+n,(s*.032,-.036,-.044),(.022,.108,.066),teal,dry)
        box(A,p+"/Pedestal"+n,(0,s*.059,.003),(.076,.034,.030),steel,dry)
        for u in (-1,1):
            A.prism(p+f"/Bolt{n}{u+1}",(u*.065,s*.068,-.073),.006,.008,steel,6)
        for lab,zc,h,r in [("Stud",.049,.062,.004),("Point",.083,.006,.0016)]:
            stud=A.prism(p+"/"+lab+n,(0,s*.059,zc),.004,h,steel,24,r_top=r)
            A.make_collider(stud,oil,.00012)
    # Lever runs in the slot between the rails. Its outer end is accessible from below.
    box(A,p+"/Scale",(.022,-.13,-.045),(.009,.018,.069),teal,dry)
    for i,h in enumerate((0., sp["takeup_m"])):
        A.box(p+f"/Mark{i}",(.022,-.13,-.04+h),(.0094,.0185,.001),pin,.0001)
    base = _fixed_base_articulation(A,ART,(x,y,Z))
    # Spring comparator above the steel arm. Its brass button touches only
    # after port clearance. The upper stripe marks take-up, not a hard stop.
    key = PARTS["probe"]
    seat = -.036 + sp["takeup_m"]
    stem = S.rigid(A,key,(x,y-.105,Z+seat),0.,.020)
    UsdPhysics.MassAPI(stem).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-6,1e-6,1e-6))
    joint(A,"Feeler",base,key,(0,-.105,seat),0,"Z",(0.,.0014),10000.,12.,25.)
    box(A,key+"/Button",(0,0,.002),(.012,.010,.004),pin,dry,.00006)
    A.prism(key+"/Stem",(0,0,.010),.002,.012,steel,16)
    box(A,p+"/Bridge",(.011,-.105,-.008),(.036,.014,.008),teal,dry)
    box(A,p+"/Pillar",(.024,-.116,-.010),(.010,.022,.008),teal,dry)
    ph = PARTS["piston"]
    body = S.rigid(A, ph, (x,y,Z), 0., .32)
    UsdPhysics.MassAPI(body).CreateDiagonalInertiaAttr(Gf.Vec3f(.001,.001,.001))
    joint(A,"Stroke",base,ph,(0,0,0),0,"Z",(0.,.016),0.,18.,6.)
    A.make_collider(A.prism(ph+"/Rod",(0,0,-.015),.009,.052,steel,24),dry)
    box(A,ph+"/Lever",(0,-.061,-.04),(.018,.132,.008),steel,dry)
    box(A,ph+"/Grip",(0,-.137,-.04),(.029,.033,.011),ink,dry)
    for i,(lo,hi) in enumerate([(.009,.0355),(.0385,.0435),(.0465,.051)]):
        A.make_collider(A.prism(ph+"/Land"+str(i),(0,0,(lo+hi)/2),.02092,hi-lo,alum,48),oil,.0001)
        _tube(A,ph+"/Gauge"+str(i),.02095,.02088,hi-.0006,hi-.0002,ink)
    A.make_collider(A.prism(ph+"/Core",(0,0,.041),.017,.014,steel,36),oil,.00008)
    A.prism(ph+"/Crown",(0,0,.0511),.017,.0002,steel,48)
    A.box(ph+"/Index",(.014,0,.05125),(.009,.001,.0002),ink,.00005)
    for g in GROOVES:
        add_ring(A,sp,g,pin,oil,ink)


def cylinder(A, sp):
    p = PARTS["barrel"]
    x,y = sp["rack_xy"]
    steel = A.mat("Liner",(.30,.34,.38),.35,.75)
    alu = A.mat("Fins",(.56,.59,.64),.34,.67)
    coat = A.mat("Enamel",(.09,.155,.23),.4,.4)
    dry = A.pmat("ears",.65,.55)
    slide = A.pmat("oiled_bore",.04,.03,"min")
    tray = ROOT+"/Cradle"
    A.xform(tray,(x,y,BT))
    box(A,tray+"/Block",(0,0,.021),(.146,.164,.042),coat,dry)
    box(A,tray+"/Seat",(0,0,.044),(.075,.075,.004),steel,dry)
    h = S.rigid(A,p,(x,y,BT+.0461),0.,.40)
    mass = UsdPhysics.MassAPI(h)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(0,0,.035))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(.00067,.00052,.00078))
    # Centre the side ports between the spring axes. The continuous lands
    # support the middle of each sector while both edges of the port pass.
    for i in range(32):
        a = i*11.25
        spans = [(0,.0468),(.049,.073)] if i in (5,6,26,27) else [(0,.073)]
        for j,(lo,hi) in enumerate(spans):
            pts = []
            # Break both port edges. A square shelf
            # can hang up the iron on the gravity return even with its split on the pin.
            inward = ([(.02194,0),(.02134,.0026)] if not lo else
                      [(.02169,lo),(.02134,lo+.00055)])
            inward += ([(.02134,hi-.00055),(.02169,hi)] if hi<.07 else [(.02134,hi)])
            for t in [a-5.625,a+5.625]:
                for r,z in inward+[(.026,hi),(.026,lo)]:
                    pts.append((*_rot(t,r/math.cos(math.pi/32),0),z))
            h = A.hull(p+f"/Bore/S{i}_{j}",pts,steel)
            A.make_collider(h,slide,.00009)
    for s,n in [(-1,"R"),(1,"L")]:
        box(A,p+"/Ear"+n,(s*.038,0,.0245),(.028,.028,.013),coat,dry)
        box(A,p+"/Web"+n,(0,s*.038,.0245),(.038,.028,.013),coat,dry)
        for side in (-1,1):
            box(A,p+f"/Foot{n}{side+1}",(side*.0125,s*.059,.0245),(.013,.020,.013),coat,dry)
        box(A,p+"/End"+n,(0,s*.068,.0245),(.020,.006,.013),coat,dry)
    for i,z in enumerate([.036,.042,.054,.060,.066,.072]):
        # The last fin is thin as cast. Preserve its upper working surface.
        lo,hi = (.07255,.0734) if i==5 else (z-.0014,z+.0014)
        _tube(A,p+f"/Fin{i}",.05325,.025,lo,hi,alu,48)
        S.ring_colliders(A,p+f"/Edge{i}",(0,0),.025,.05325,lo,hi,dry,n=24)
    _tube(A,p+"/Lip",.0262,.0258,.0002,.0012,A.mat("Lip",(.06,.58,.68),.3))


def add_task(A,spec):
    stand(A,spec)
    cylinder(A,spec)
    return PARTS


def name_of(p):
    if "/Bench/" in p: return "bench"
    if "/Benchplate/" in p: return "stand"
    if "/Cradle/" in p: return "cradle"
    return None


def yaw(q):
    w,x,y,z = q
    return math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))


def rings(env):
    out = {}
    for g in GROOVES:
        state = env.part_state(g)
        c = np.array(state["pos"])
        a = yaw(state["quat_wxyz"])
        slides = []
        for i in range(3):
            d = np.array(env.part_state(g+str(i))["pos"])-c
            slides.append(round(1000*float(d[:2] @ _rot(a+120*i,1,0)),4))
        out[g] = dict(pos=c.round(6).tolist(),gap_deg=round(a,4),extension_mm=slides)
    return out


def on_contact_wants(n0, n1):
    return n0 in ("piston", "barrel") and n1.startswith(("tool:", "robot:"))


def on_contact(env, n0, n1, points, friction=()):
    # Both jaws share one platform name. Keep opposing face normals separate
    # before summing over the eight physics steps in a recorder interval.
    if n0 == "barrel":
        if not hasattr(env, "_fin_points"):
            env._fin_points = []
        env._fin_points.extend(points)
    else:
        y = env.spec["center_xy"][1]
        for p,imp in points:
            # The lever and grip are the only piston surfaces below the
            # datum beyond the rod. A friction lift can have horizontal normals.
            if p[2] < Z and p[1] < y-.009 and any(imp):
                env._lever_touch = True
            if p[1] < y-.120:
                # The hollow grip is an axis-aligned box. On its vertical
                # faces normal impulses act along x or y, always in compression.
                env._grip_imp = getattr(env,"_grip_imp",0.) + abs(imp[0]) + abs(imp[1])


def fin_load(env):
    pts = getattr(env,"_fin_points",[])
    if not pts:
        return 0.
    env._fin_points = []
    b = env.part_state("barrel")
    w,x,y,z = b["quat_wxyz"]
    axis = np.array([2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)])
    # Either face of the top fin. Sum the two axial pushes, even if opposed.
    c = np.array(b["pos"])
    return 30*sum(abs(imp @ axis) for p,imp in pts if (p-c) @ axis > .070)


def extra_state(env):
    # net is the sum of eight signed 240 Hz samples on the first named body.
    def push(a,b):
        key = "|".join(sorted([a,b]))
        return np.array(env.contact_tick.get(key, {}).get("net",(0.,0.,0.)))*(1 if a<b else -1)/8

    measured = rings(env)
    for g,r in measured.items():
        axis = _rot(env.spec["grooves"][g]["pin"],1,0)
        pin = edge = 0.
        for i in range(3):
            arc = g+str(i)
            pin += max(0., float(push(arc,"piston")[:2] @ axis))
            edge += max(0., -float(push(arc,"barrel")[2]))
        r["pin_N"] = round(pin,4)
        r["edge_N"] = round(edge,4)
    down = {}
    for arm in ("left","right"):
        down[arm] = 0.
        for k in env.contact_tick:
            names = k.split("|")
            if "barrel" not in names: continue
            n = names[1-names.index("barrel")]
            if n.startswith(("tool:","robot:")) and (":L." in n)==(arm=="left"):
                down[arm] += max(0.,-float(push("barrel",n)[2]))
        down[arm] = round(down[arm],4)
    lever = getattr(env, "_lever_touch", False)
    env._lever_touch = False
    grip = 30*getattr(env,"_grip_imp",0.)
    env._grip_imp = 0.
    return {"grip_N":round(grip,4), "fin_N":round(fin_load(env),4),
            "rings":measured, "hold_down_N":down, "lever_touch":lever}


def privileged_observation(env):
    sp = env.spec
    obj = rings(env)
    for g in GROOVES:
        obj[g].update(thickness_m=.0015, free_split_m=.0035, reference_radius_m=.02095,
                      note="Three extensions in mm from reference radius, at gap, +120 and +240 degrees.")
    for k in ("barrel","piston"):
        s = env.part_state(k)
        obj[k] = {v:np.round(s[v],6).tolist() for v in ("pos","quat_wxyz")}
    obj["piston"].update(diameter_m=.04184, crown_height_m=.051, stroke_m=.016,
                         handle_offset_m=[0,-.137,-.04],handle_size_m=[.029,.033,.011])
    obj["barrel"].update(bore_radius_m=.02134, mouth_radius_m=.02194, skirt_radius_m=.026,
                         fin_radius_m=.05325, height_m=.0734, lead_m=.0026, port_z_m=[.0468,.049],
                         ears_m=[[-.038,0,.0245],[.038,0,.0245]],ear_size_m=[.028,.028,.013],
                         feet_y_m=[-.059,.059], mass_kg=.40, note="Origin at skirt mouth. Local z points up.")
    return {"objects":obj, "fixtures":{"center_xy":sp["center_xy"],"datum":Z,"seat_z":Z+.018,
            "stud_y_offsets_m":[-.059,.059],"stud_top_z":Z+.086,"stud_radius_m":.004,
            "worktop_z":BT,"cradle_xy":sp["rack_xy"],"cradle_top_z":BT+.046,
            "arms":sp["arms"],"note":"Datum is skirt mouth height when seated and piston origin at lower stop."}}


def CAMERAS(spec):
    return {"overview":MAIN_CAM, "splits":((.65,0,.939),(.477,0,.936),56.),
            "gauge":((.52,-.185,.96),(.477,0,.935),48.),
            "cradle":((.61,-.44,1.12),(.405,-.31,.88),32.),
            "lever":((.61,-.28,.96),(.477,-.124,.86),36.),
            "crown":((.48,.001,1.27),(.477,0,.93),46.)}
