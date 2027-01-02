"""Transit chair on an axle stand. All working surfaces belong to dynamic links.
Drives model a damped toggle, progressive torque cartridge and sloping clamp washer.
The gauge panel is a passive display. It cannot apply a force to the wheel.
"""
import math
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "adjust-the-wheelchair-brake"
TITLE = "Adjust a wheelchair brake"
GOAL = "Set the parking brake on the raised wheel and prove that it holds and releases."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
FOOTER = "Declared axle, bonded two-stage spring, indicator, damped toggle, clamp thread and sliding carriage"
INTRO_LINE = "Hospital equipment workshop · two prints · solid tread"
ROOT = S.ROOT
BENCH_Z = .86
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((1.06, -.59, 1.82), (.39, -.015, .96), 34.)
PIP_OFF = (.05, -.115, .255)
PIP_FOCAL = 39.
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = IK_SMOOTH = True
PHYS_DT = 1 / 240
HUB, RAIL, GAUGE, SCREW = [ROOT + "/Mech/" + k for k in ("Hub", "Rail", "Gauge", "Screw")]
DECLARED_JOINTS = [HUB, RAIL, GAUGE, SCREW]
PARTS = {"wheel": HUB + "/Rim", "handle": HUB + "/Bar", "carrier": RAIL + "/Slide",
         "lever": RAIL + "/Toggle", "shoe": RAIL + "/Pad", "indicator": GAUGE + "/Follower",
         "clamp": SCREW + "/Head"}
SEALABLE = dict.fromkeys(PARTS, False)
Z = .946
HANDLE_Z = 1.006
BOLT_Z = .984
TOP = 1.048
RADIUS = .150
BLEED = math.exp(-1 / (30 * .45))   # pressure retained over one recorder interval
K_SHOE = 9000.
START = -60.
PANEL = ROOT + "/Stand/Dial"
DIAL_X, DIAL_Y = .72, .04  # world coordinates, clear of the bed at every axle position


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    u = lambda a, b: float(rng.uniform(a, b))
    x, y = .441 + u(-.014, .014), .074 + u(-.013, .013)
    return dict(task=TASK_ID, seed=int(seed), units="m", worktop_z=BENCH_Z,
                robot_base=[0., 0., BENCH_Z + .012], clear_top_z=TOP,
                station=dict(center_xy=[.12, -.60], top_z=1.16, opening=[.25, .15], depth=.27),
                axle=[x, y], clamp_xy=[x - .059, y - .219], lever_xy=[x + .054, y - .219],
                eccentricity=u(.00030, .00050), phase=u(-180., 180.),
                gap0=u(.0045, .0075), slope=u(.0017, .0026) * float(rng.choice([-1, 1])),
                slot_angle=u(34., 56.), takeup=u(9., 26.), spring_rate=u(.86, 1.08),
                drag=u(.140, .169), crest=u(46., 53.), torque_rate=u(.036, .048),
                pickup_deg=[u(1.5, 11.5), u(1.5, 11.5)], helper_rate=[u(.22, .38), u(.22, .38)],
                relax_rate=[u(.20, .36), u(.20, .36)], relax_s=[u(.55, 1.40), u(.55, 1.40)],
                hidden=["eccentricity", "phase", "slope", "takeup", "spring_rate", "drag", "crest",
                        "torque_rate", "pickup_deg", "helper_rate", "relax_rate", "relax_s"])


def workspace(spec):
    return {"x": [-.35, .95], "y": [-.80, .85], "z": [BENCH_Z, BENCH_Z + .70]}


def _fixed_base_articulation(A, path, base_pos):
    st = A.stage
    root = UsdGeom.Xform.Define(st, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(48); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, path + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([path + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return path + "/Base"


def add_backdrop(A, spec):
    """Visual-only hospital equipment shop: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles,
    and emergency supplies. No task collision."""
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
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("ShopFloor", (.42, .45, .47), .4), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    # Setup bench with a washable resin worktop.
    beech = A.mat("Resin", (.46, .53, .55), .55)
    frame = A.mat("BenchFrame", (.22, .24, .27), .45, .5)
    x0, x1, y0, y1 = -0.30, 0.90, -0.48, 0.48
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), beech, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2), (0.05, 0.05, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Shelf", ((x0 + x1) / 2, 0, 0.18), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.02), frame, .002)
    A.box(ROOT + "/Bench/Drawer", (x1 - 0.30, y0 + 0.03, BENCH_Z - 0.10), (0.45, 0.02, 0.12), frame, .003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.70, .72, .74), stripe=(.10, .35, .80), cabinet=True)
    colours(A)
    stand(A, spec)
    wheel(A, spec)
    carriage(A, spec)
    clamp(A, spec)
    panel(A, spec)
    return info


def colours(A):
    global blue, dark, silver, rubber, teal, orange, white, red, yellow, green, steel, tread
    blue = A.mat("Enamel", (.027, .115, .25), .36, .27)
    dark = A.mat("Anodized", (.042, .064, .084), .34, .5)
    silver = A.mat("Satin", (.64, .72, .78), .31, .77)
    rubber = A.mat("Graphite", (.065, .072, .081), .76)
    teal = A.mat("Aqua", (.02, .52, .55), .33, .25)
    orange = A.mat("Lever", (.99, .24, .025), .36)
    white = A.mat("Index", (.94, .965, .97), .4)
    red = A.mat("Stop", (.92, .036, .022), .32)
    yellow = A.mat("Warning", (1., .74, .015), .36)
    green = A.mat("Range", (.05, .65, .16), .45)
    steel = A.pmat("metal", .32, .28)
    tread = A.pmat("polyurethane", .55, .55)


def box(A, p, c, sz, mat, pm=None):
    A.box(p, c, sz, mat, min(.0009, min(sz) / 5))
    if pm:
        A.collider_box(p + "Col", c, sz, pm, .00035)


def disc(A, p, c, r, h, mat, pm=None, n=32):
    if pm:
        A.make_collider(A.hull(p, [[c[0]+r*math.cos(i*math.tau/n), c[1]+r*math.sin(i*math.tau/n),
                                    c[2]+s*h/2] for i in range(n) for s in (-1, 1)], mat), pm, .00035)
    else:
        A.prism(p, c, r, h, mat, n)


def link(A, key, pos, yaw, mass, inertia):
    p = PARTS[key]
    prim = S._rigid(A, p, pos, yaw, mass)
    m = UsdPhysics.MassAPI(prim)
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(inertia, inertia, inertia))
    m.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
    return p


def joint(A, path, parent, child, offset, limits, k, damping, cap, yaw=0., linear=False):
    cls = UsdPhysics.PrismaticJoint if linear else UsdPhysics.RevoluteJoint
    j = cls.Define(A.stage, path)
    j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([child])
    j.CreateAxisAttr("Y" if linear else "Z")
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, offset)))
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(yaw)).GetQuat()
    j.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateCollisionEnabledAttr(False)
    j.CreateLowerLimitAttr(float(limits[0]))
    j.CreateUpperLimitAttr(float(limits[1]))
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear" if linear else "angular")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(float(k))
    d.CreateDampingAttr(float(damping))
    d.CreateMaxForceAttr(float(cap))
    d.CreateTargetVelocityAttr(0.)
    d.CreateTargetPositionAttr(0.)
    if not linear:
        PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(540.)
    return d


def stand(A, sp):
    x, y = sp["axle"]
    p = ROOT + "/Stand"
    A.xform(p, (x, y, 0))
    box(A, p+"/Bed", (0, -.044, .873), (.378, .47, .026), blue, steel)
    box(A, p+"/Inlay", (0, -.044, .887), (.357, .452, .002), dark, steel)
    for i in range(4):
        a, b = (-1)**i * .18, -.044 + (-1)**(i//2) * .222
        disc(A, p+f"/Bolt{i}", (a, b, .887), .005, .005, silver, steel, 6)
    disc(A, p+"/Boss", (0, 0, .904), .038, .032, silver, steel)
    for i in (-1, 1):
        box(A, p+f"/Guide{i}", (.082*i, -.215, .896), (.022, .116, .016), silver, steel)
    # Tubular side frame below the raised wheel, retained by the service bed.
    for i in (-1, 1):
        xx = i*.137
        h = p+f"/Tube{i}"
        A.prism(h, (xx,-.029,.904), .010, .394, silver, 24, axis="Y")
        A.collider_box(h+"Col", (xx,-.029,.904), (.017,.394,.017), steel)
        for j in (-1, 1):
            box(A, h+f"Clip{j}", (xx,-.029+.154*j,.901), (.030,.022,.025), blue, steel)
    box(A, p+"/Stay", (0, -.169, .898), (.028, .048, .012), silver, steel)


def wheel(A, sp):
    x, y = sp["axle"]
    base = _fixed_base_articulation(A, HUB, (x, y, Z))
    p = link(A, "wheel", (x, y, Z), START, .85, .011)
    joint(A, HUB+"/Axle", base, p, (0, 0, 0), (-72000, 72000), 0, 20, .029, START)
    # Individual flats keep convex cooking from simplifying the rolling surface.
    a, e = math.radians(sp["phase"]), sp["eccentricity"]
    A.xform(p+"/Tyre", (e*math.cos(a), e*math.sin(a), 0))
    for i in range(320):
        pts = [[r*math.cos(t), r*math.sin(t), z] for t in (i*math.tau/320,(i+1)*math.tau/320)
               for r in (.127, RADIUS) for z in (-.017,.017)]
        A.make_collider(A.hull(p+f"/Tyre/S{i}", pts, rubber), tread, .00025)
    S.ring_colliders(A, p+"/Felloe", (0,0), .115, .129, -.013, .013, steel, 48, visual_mat=silver)
    for i in range(12):
        h = p+f"/Spoke{i}"
        A.xform(h, (0,0,0), 30*i)
        box(A, h+"/Web", (.086,0,0), (.062,.011,.016), blue, steel)
        box(A, h+"/Flute", (.086,0,.0081), (.045,.002,.0003), silver)
        box(A, h+"/Mark", (.122,0,.0134), (.009,.002,.0008), dark)
    box(A, p+"/Stripe", (.104,0,.018), (.082,.005,.0015), white)
    disc(A, p+"/Hub", (0,0,.008), .061, .044, dark, steel, 48)
    # Narrow annular opening between the axle cap and outer shroud.
    guard(A, p, .030, .072)
    h = link(A, "handle", (x,y,HANDLE_Z), START, .10, .00009)
    joint(A, HUB+"/Spring", p, h, (0,0,HANDLE_Z-Z), (-24,24), sp["torque_rate"], .0009, 4.5, 0)
    bar(A, h, teal)
    for i in range(-5, 6):
        g = p+f"/Scale{i}"
        A.xform(g, (0,0,.0924), i*5)
        box(A, g+"/Line", (.049,0,0), (.006,.001,.0006), white)
    # Sprung follower touches a different height of the tread at the shoe azimuth.
    pos = (x, y-.154, Z-.012)
    b = _fixed_base_articulation(A, GAUGE, pos)
    f = link(A, "indicator", pos, 0, .022, .000003)
    ball = UsdGeom.Sphere.Define(A.stage, f+"/Roller")
    ball.CreateRadiusAttr(.004)
    A.make_collider(ball.GetPrim(), A.pmat("roller", .002, .002, "min"), .00025, convex=False)
    d = joint(A, GAUGE+"/Plunger", b, f, (0,0,0), (-.003,.003), 350, 2., 1., linear=True)
    d.GetTargetPositionAttr().Set(.0016)


def guard(A, p, z0, z1):
    S.ring_colliders(A, p+"/Guard", (0,0), .046, .053, z0, z1, steel, 40, visual_mat=blue)
    S.ring_colliders(A, p+"/Return", (0,0), .043, .053, z1, z1+.020, steel, 40, visual_mat=blue)
    disc(A, p+"/Lip", (0,0,z1+.010), .026, .020, dark, steel)
    disc(A, p+"/Centre", (0,0,(.046+z1)/2), .022, z1-.046, silver, steel)


def bar(A, p, mat):
    box(A, p+"/Yoke", (0,0,-.021), (.077,.010,.010), mat, steel)
    for i in (-1, 1):
        box(A, p+f"/Grip{i}", (i*.034,0,-.003), (.010,.010,.029), mat, steel)
    box(A, p+"/Pointer", (.034,0,.0118), (.010,.0018,.0006), white)


def carriage(A, sp):
    x, y = sp["axle"]
    pos = (x, y-.219, Z)
    base = _fixed_base_articulation(A, RAIL, pos)
    p = link(A, "carrier", pos, 0, .49, .002)
    joint(A, RAIL+"/Ways", base, p, (0,0,0), (-.005,.010), 0., 1.e4, 3., linear=True)
    box(A, p+"/Plate", (0,0,-.031), (.208,.094,.019), teal, steel)
    box(A, p+"/Link", (.026,.014,-.012), (.080,.044,.018), blue, steel)
    disc(A, p+"/Housing", (.054,0,.012), .053, .044, dark, steel)
    A.xform(p+"/Gate", (.054,0,0))
    guard(A, p+"/Gate", .034, .072)
    for i, ang in enumerate([-30, sp["crest"]-30, 30]):
        g = p+f"/Gate/Stop{i}"
        A.xform(g, (0,0,.0925), ang)
        box(A, g+"/Line", (.049,0,0), (.006,.0016,.0008), [teal, white, green][i])
    lever = link(A, "lever", (*sp["lever_xy"],HANDLE_Z), -30, .107, .00011)
    joint(A, RAIL+"/Knee", p, lever, (.054,0,HANDLE_Z-Z), (0,60), .05, .001, .085, -30)
    bar(A, lever, orange)
    # Prismatic spring reacts on the carriage itself.
    dy = .069 - sp["gap0"] - .005
    shoe = link(A, "shoe", (x,pos[1]+dy,Z), 0, .072, .000013)
    box(A, shoe+"/Block", (0,0,.003), (.024,.010,.018), orange, tread)
    box(A, shoe+"/Shank", (0,-.016,.003), (.012,.024,.012), silver, steel)
    joint(A, RAIL+"/Spring", p, shoe, (0,dy,0), (-.007,.006), K_SHOE, 35., 160, linear=True)
    # The loose plate travels under a fixed stud. Its pocket wall doubles as a slide shoulder.
    A.xform(p+"/Well", (-.059,0,0))
    S.ring_colliders(A, p+"/Well/Rim", (0,0), .032, .039, -.020, TOP-Z, steel, 40, visual_mat=blue)
    disc(A, p+"/Well/Floor", (0,0,-.010), .0318, .022, dark, steel)


def clamp(A, sp):
    pos = (*sp["clamp_xy"], BOLT_Z)
    base = _fixed_base_articulation(A, SCREW, pos)
    p = link(A, "clamp", pos, sp["slot_angle"], .115, .000031)
    joint(A, SCREW+"/Thread", base, p, (0,0,0), (-200,0), 0., 100., sp["drag"], sp["slot_angle"])
    disc(A, p+"/Seat", (0,0,-.023), .020, .024, dark, steel)
    disc(A, p+"/Stud", (0,0,.005), .0055, .038, silver, steel)
    for i in (-1,1):
        box(A, p+f"/Lobe{i}", (0,i*.010,-.0055), (.034,.015,.011), silver, steel)
        box(A, p+f"/Paint{i}", (0,i*.0032,.0001), (.031,.001,.0002), orange)


# Shared scale layout for fixed ticks, warning marks and moving pointers.
SCALES = ("Tread", "Gap", "Shoe", "Clamp", "Surge", "Lip", "Damper", "Bond")


def scale_y(name):
    if name == "Torque":
        return .005
    return -.012 - .0155*SCALES.index(name)


def panel(A, sp):
    # Stand-mounted dial and nine horizontal scales. Moving ink has no collider.
    # The stand already translates all its children by the axle position.
    x, y = sp["axle"]
    A.xform(PANEL, (DIAL_X-x, DIAL_Y-y, .991))
    box(A, PANEL+"/Foot", (0,0,-.117), (.112,.256,.028), dark, steel)
    box(A, PANEL+"/Console", (0,0,-.0515), (.128,.272,.103), blue, steel)
    box(A, PANEL+"/Face", (0,0,.001), (.122,.264,.002), dark, steel)
    disc(A, PANEL+"/Bezel", (0,.067,.003), .057, .002, silver, n=64)
    disc(A, PANEL+"/FaceDial", (0,.067,.004), .054, .002, dark, n=64)
    for i in range(72):
        p = PANEL+f"/Tick{i}"
        A.xform(p, (0,.067,.0052), 5*i)
        box(A, p+"/Dash", (.048,0,0), (.009 if i%6==0 else .004,.001,.0004), yellow if i==0 else white)
    for k, r, mat in [("Stripe", .043, white), ("High", .052, red), ("Low", .052, teal)]:
        A.xform(PANEL+"/"+k, (0,.067,.006 if k=="Stripe" else -.01), .001)
        box(A, PANEL+"/"+k+"/Needle", (r/2,0,0) if k=="Stripe" else (r,0,.001),
            (r if k=="Stripe" else .010,.002 if k=="Stripe" else .004,.0008), mat)
    for name, mat, n in zip(SCALES, (teal, white, orange, orange, teal, yellow, orange, teal),
                            (10, 10, 10, 15, 12, 10, 15, 15)):
        y = scale_y(name)
        box(A, PANEL+"/"+name+"Track", (0,y,.0023), (.100,.001,.0005), silver)
        for j in range(n+1):
            box(A, PANEL+f"/{name}Tick{j}", (-.050+j*.100/n,y,.0025),
                (.001, .011 if j%5==0 else .006, .0006), white)
        if name=="Clamp":
            box(A, PANEL+"/Band", (-.050+.100*72.5/150,y-.005,.0029), (.100*25/150,.005,.0005), green)
        A.xform(PANEL+"/"+name, (-.050,y,.004))
        box(A, PANEL+"/"+name+"/Flag", (0,0,0), (.0022,.012,.001), mat)
    for name, caution, limit, full in (("Shoe",32,50,50), ("Surge",5,10,12),
                                       ("Lip",9,17,20), ("Damper",6,12,15), ("Bond",7,14,30)):
        for label, load, mat in (("Caution",caution,yellow), ("Limit",limit,red)):
            box(A, PANEL+"/"+name+label, (.1*load/full-.05,scale_y(name)+.007,.003),
                (.002,.005,.001), mat)
    # A remote torque pointer remains readable with the hand over the hub.
    for j in range(16):
        box(A, PANEL+f"/Arc{j}", (-.050+j*.100/15,.005,.0026), (.001,.005,.0006), white)
    box(A, PANEL+"/TorqueBand", (.010,.005,.003), (.2/15,.006,.0005), green)
    for value, mat, name in [(1.1,yellow,"Caution"),(1.45,red,"Limit")]:
        box(A, PANEL+"/Torque"+name, (value/15-.05,.005,.0032), (.002,.008,.0006), mat)
    A.xform(PANEL+"/Torque", (-.050,.005,.004))
    box(A, PANEL+"/Torque/Flag", (0,0,0), (.0022,.009,.001), orange)
    pink = A.mat("PeakInk", (.99, .03, .48), .45)
    for name in ("Torque",) + SCALES:
        A.xform(PANEL+"/"+name+"Peak", (-.050,scale_y(name)-.005,.005))
        box(A, PANEL+"/"+name+"Peak/Tab", (0,0,0), (.0038,.003,.0008), pink)
    for name in ("Surge","Torque","Damper","Bond"):
        A.xform(PANEL+"/"+name+"Trip", (.056,0,-.01))
        box(A, PANEL+"/"+name+"Trip/Light", (0,0,0), (.006,.009,.001), red)
    A.xform(PANEL+"/Warning", (.056,scale_y("Lip"),-.01))
    box(A, PANEL+"/Warning/Light", (0,0,0), (.006,.009,.001), yellow)


def name_of(p):
    if "/Stand/" in p: return "stand"
    if "/Bench/" in p: return "bench"
    return None


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def wrap(a):
    return (a+180) % 360 - 180


def on_contact_wants(n0, n1):
    return "clamp" in (n0,n1) and any(k.startswith(("robot:", "tool:")) for k in (n0,n1))


def on_contact(env, n0, n1, points, friction=()):
    # Resolve each vector impulse into the local sideways component at its lip.
    if not on_contact_wants(n0, n1):
        return
    st = env.part_state("clamp")
    a = math.radians(_yaw(st["quat_wxyz"]))
    c, s = math.cos(a), math.sin(a)
    loads = env.__dict__.setdefault("_lips", [0.]*4)
    for (x,y,z), (u,v,w) in points:
        dx, dy = x-st["pos"][0], y-st["pos"][1]
        X, Y = dx*c+dy*s, dy*c-dx*s
        if abs(X) > .0056 and abs(Y) < .004 and z >= BOLT_Z-.011:
            loads[2*int(X>0)+int(Y>0)] += (c*v-s*u)*30


def drive(env, path, axis="linear"):
    return UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(path), axis)


def washer(env, state, thrust, slide):
    # Capture the loose position as the washer bites. Its ramp is reversible.
    d = drive(env, RAIL+"/Ways")
    if thrust > 4:
        if state["seat"] is None:
            state["seat"] = slide
            d.GetStiffnessAttr().Set(2.e6)
            d.GetDampingAttr().Set(650.)
        fraction = min(1., (thrust-4)/50)
        d.GetMaxForceAttr().Set(3. + thrust*1.1)
        d.GetTargetPositionAttr().Set(state["seat"] + env.spec["slope"]*fraction)
    elif state["seat"] is not None:
        state["seat"] = None
        d.GetStiffnessAttr().Set(0.)
        d.GetDampingAttr().Set(1.e4)
        d.GetMaxForceAttr().Set(3.)


def cartridge(env, twist):
    # The opposed captive cams compress rubber-to-metal helpers. Each standard
    # linear solid has a relaxed spring in parallel with a Maxwell branch.
    # A rounded pickup blends the cam ramp into its dwell. On the dwell the
    # track supports the bond force radially and transmits no torque.
    sp = env.spec
    memory = env._brake.setdefault("relaxed_travel", [0., 0.])
    rate = sp["torque_rate"]
    transient = 0.
    tension = []
    for side, sign in enumerate((1, -1)):
        u = max(0., sign*twist - sp["pickup_deg"][side])
        slope = min(1., u/.5)
        travel = u - .25 if u >= .5 else u*slope/2
        memory[side] += -math.expm1(-1/(30*sp["relax_s"][side])) * (travel-memory[side])
        elastic = sp["helper_rate"][side]*travel
        viscous = sp["relax_rate"][side]*(travel-memory[side])
        tension.append(max(0., -(elastic+viscous)/.012))
        if slope:
            rate += slope*elastic/abs(twist)
            transient += sign*slope*viscous
    # A shifted target represents the signed transient without negative drive
    # stiffness. The angular drive and torque pointer have the same force law.
    target = -transient/rate
    d = drive(env, HUB+"/Spring", "angular")
    if rate != env._brake.get("rate"):
        d.GetStiffnessAttr().Set(rate)
        env._brake["rate"] = rate
    if target != env._brake.get("spring_target"):
        d.GetTargetPositionAttr().Set(target)
        env._brake["spring_target"] = target
    return twist*rate + transient, [round(f, 3) for f in tension]


def dashpot(state, lift):
    # Cam-driven oil piston with a compliant seal (12 N/mm), a bleed and a
    # return check valve. Losing lift relieves pressure, including at snap-over.
    delta = lift - state.get("lift", lift)
    state["lift"] = lift
    state["damper"] = BLEED * max(0., state.get("damper", 0.) + 12000*delta)
    return state["damper"]


def toggle(env, angle, travel):
    # The shoe spring opposes the rising cam. The sign reverses at dead centre.
    crest = env.spec["crest"]
    before = angle < crest
    u = min(1., max(0., angle/crest))
    t = (angle-crest)/(60-crest)
    throw = .005*math.sin(u*math.pi/2) if before else .005-.00025*t*t
    damper = dashpot(env._brake, throw)
    force = max(0., (throw-travel)*K_SHOE)
    d = drive(env, RAIL+"/Spring")
    d.GetTargetPositionAttr().Set(throw)
    slope = .005*90/crest*math.cos(u*math.pi/2) if before else .0005*t*180/math.pi/(60-crest)
    knee = drive(env, RAIL+"/Knee", "angular")
    knee.GetTargetPositionAttr().Set(-15. if before else 75.)
    knee.GetMaxForceAttr().Set(.082 + (force+damper)*slope)
    return force, throw, damper


def register(st, yaw, reading, off):
    # Suppress polygon ripple by fitting the fundamental of the measured runout.
    if st.get("marks") is not None:
        return
    if not off:
        st["samples"] = {}
        st["lo"] = st["hi"] = None
        return
    if st["lo"] is None:
        st["lo"] = st["hi"] = yaw
    st["lo"], st["hi"] = min(yaw, st["lo"]), max(yaw, st["hi"])
    st["samples"][int(yaw%360)] = (math.radians(yaw), reading)
    if st["hi"]-st["lo"] >= 359.9:  # one tenth of a degree of pointer resolution
        data = np.array(list(st["samples"].values()))
        a = data[:,0]
        coeff = np.linalg.lstsq(np.stack([np.cos(a), np.sin(a), np.ones_like(a)], axis=1),
                                data[:,1], rcond=None)[0]
        high = math.degrees(math.atan2(coeff[1], coeff[0]))
        st["marks"] = [round(high,2), round(wrap(high+180),2)]
        st["runout"] = round(2*math.hypot(*coeff[:2]), 4)


def last_request_time(env):
    # Both p050 runners own one RobotAPI. Its completed-call clock separates
    # adjacent moves even at the same pose. The initial settle precedes the API.
    import __main__
    api = getattr(__main__, "api", None)
    if api is not None and api._env is env:
        return api._calls[-1]["t"] if api._calls else 0.


def display(env, r):
    last = env.__dict__.setdefault("_panel", {})
    def update(k, value, rot=False):
        if last.get(k) == value:
            return
        last[k] = value
        p = env.stage.GetPrimAtPath(PANEL+"/"+k)
        if rot:
            p.GetAttribute("xformOp:rotateXYZ").Set(Gf.Vec3f(0,0,value))
        else:
            p.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*value))
    update("Stripe", round(wrap(r["wheel_deg"]),1), True)
    if r["marks"] and "High" not in last:
        for key, a in zip(("High","Low"), r["marks"]):
            update(key, a, True)
            env.stage.GetPrimAtPath(PANEL+"/"+key).GetAttribute("xformOp:translate").Set(Gf.Vec3d(0,.067,.006))
    boundary = last_request_time(env)
    state = env._brake
    if state.get("peak_boundary") != boundary:
        state["peak_boundary"] = boundary
        state["peaks"] = {}
    peaks = state.setdefault("peaks", {})
    for name, v in zip(("Torque",) + SCALES, (abs(r["torque_Nm"])/1.5, .5+r["tread_mm"], r["gap_mm"]/10, r["shoe_N"]/50,
                                r["clamp_N"]/150, r["surge_N"]/12, r["lip_N"]/20, r["damper_N"]/15,
                                r["bond_N"]/30)):
        x = round(.1*max(0., min(1.,v))-.05,5)
        y = scale_y(name)
        update(name, (x, y, .004))
        peaks[name] = max(x, peaks.get(name, x))
        update(name+"Peak", (peaks[name], y-.005, .005))
    # Each face has its own tensile limit and rolling window. Either face can
    # light the common bond lamp, even after the load itself returns to zero.
    trips = (("Surge", "surge", r["surge_N"], 10., scale_y("Surge")),
             ("Damper", "damper", r["damper_N"], 12., scale_y("Damper")),
             ("Torque", "pin", abs(r["torque_Nm"]), 1.45, .005),
             ("Bond", "forward", r["bond_faces_N"][0], 14., scale_y("Bond")),
             ("Bond", "reverse", r["bond_faces_N"][1], 14., scale_y("Bond")))
    windows = env._brake.setdefault("trip_windows", {})
    for lamp, link, load, limit, y in trips:
        recent = windows.setdefault(link, [])
        recent.append(load)
        if len(recent) == 3:
            if sorted(recent)[1] > limit:
                update(lamp+"Trip", (.056,y,.004))
            recent.pop(0)
    if r["lip_N"] >= 9:
        update("Warning", (.056,scale_y("Lip"),.004))


def extra_state(env):
    sp = env.spec
    st = env.__dict__.setdefault("_brake", dict(seat=None, prev=START, angle=START, samples={},
                                               lo=START, hi=START, marks=None, runout=None))
    parts = {k: env.part_state(k) for k in PARTS}
    def yaw(k):
        return _yaw(parts[k]["quat_wxyz"])
    def y(k):
        return parts[k]["pos"][1] - sp["axle"][1]
    a = yaw("wheel")
    st["angle"] += wrap(a-st["prev"])
    st["prev"] = a
    deflection = wrap(yaw("handle")-a)
    lever = yaw("lever")+30
    slide = y("carrier")+.219
    move = y("shoe")-y("carrier")-(.064-sp["gap0"])
    force, throw, damper = toggle(env, lever, move)
    turned = wrap(sp["slot_angle"]-yaw("clamp"))
    if turned < -90: turned += 360
    # Belleville stack, 1 mm lead and variable take-up before spring compression.
    compression = max(0., turned-sp["takeup"])/360
    thrust = compression * 360 * sp["spring_rate"]
    drive(env, SCREW+"/Thread", "angular").GetMaxForceAttr().Set(sp["drag"] + .00045*thrust)
    washer(env, st, thrust, slide)
    # Oil from the load washer feeds the far side of a differential diaphragm
    # through a restrictor. A parallel check valve opens on unloading.
    surge = BLEED * max(0., thrust - st.get("back_pressure", 0.))
    st["back_pressure"] = thrust - surge
    rim = -1000*(y("indicator")+.154)
    # Face clearance uses the support of the real 320-gon along -Y. A follower
    # ringing on a passing edge must not create a spurious clearance violation.
    vertex = wrap((a+90)*320)/320
    radius = RADIUS*math.cos(math.radians(vertex))-sp["eccentricity"]*math.sin(math.radians(a+sp["phase"]))
    gap = -1000*(y("shoe")+.005+radius)
    register(st, st["angle"], rim, lever <= 1.05)
    lips = [round(abs(f), 3) for f in env.__dict__.pop("_lips", [0.]*4)]
    torque, faces = cartridge(env, deflection)
    r = dict(wheel_deg=round(st["angle"],4), torque_Nm=round(torque,5), bond_N=max(faces),
             lever_deg=round(lever,3), over=lever>sp["crest"], slide_mm=round(slide*1000,4),
             throw_mm=round(throw*1000,4), shoe_N=round(force,3), damper_N=round(damper,3), gap_mm=round(gap,4),
             clamp_N=round(thrust,3), surge_N=round(surge,3), compression_mm=round(compression,5), lip_N=max(lips),
             turned_deg=round(turned,3), tread_mm=round(rim,4), marks=st["marks"], runout_mm=st["runout"])
    st["reading"] = r
    # The dials show the worst face. Keep individual surfaces for the grader.
    record = dict(r, lip_loads_N=lips, bond_faces_N=faces)
    display(env, record)
    return record


def privileged_observation(env):
    sp = env.spec
    obs = {k: {s: np.round(v,6).tolist() for s,v in env.part_state(k).items()
               if s in ("pos","quat_wxyz")} for k in PARTS}
    return {"objects": obs, "fixtures": {
        "axle_xy": sp["axle"], "clamp_xy": sp["clamp_xy"], "bar_center_z": HANDLE_Z,
        "bar_ends_mm": "10 x 10 at local x +/-34, top 11.5 above centre. Annular entrance radii 26 and 43, rim 32 above centre.",
        "well_radius": .032, "well_top": TOP, "slot_top": BOLT_Z,
        "slot_mm": "5 wide along local X, 11 deep. Stud diameter 11, projects 24.",
        "scales": getattr(env, "_brake", {}).get("reading", {}),
        "robot_base_xyz": sp["robot_base"], "bench_top_z": BENCH_Z}}


def CAMERAS(spec):
    return {"overview": (*MAIN_CAM[:2], 23.), "stand": ((.441,.048,1.59),(.441,.074,.95),25.),
            "controls": ((.44,-.160,1.41),(.44,-.14,.98),27.),
            "dial": ((DIAL_X,DIAL_Y-.013,1.49),(DIAL_X,DIAL_Y,.99),24.),
            "shoe": ((.62,-.072,1.10),(.44,-.080,.946),39.),
            "clamp": ((.382,-.154,1.29),(.382,-.145,.984),35.),
            "hub": ((.441,.068,1.34),(.441,.074,1.01),32.),
            "lever": ((.495,-.155,1.34),(.495,-.142,1.01),32.)}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 18, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 2 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("FillLeft", (0.8, 1.5, 1.6), (0.8, 0.6), 260., 6200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


