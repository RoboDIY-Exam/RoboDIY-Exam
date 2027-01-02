"""Horizontal proof frame. SI in the simulation, millimetres on the shop drawings below."""
import math
from statistics import median

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)


TASK_ID = "mount-the-tensile-coupon"
TITLE = "Mount a tensile test coupon"
GOAL = "Mount the coupon in the test frame, fit the extensometer and qualify the grip in a proof cycle."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
FOOTER = "Declared screw, springs, jaw cams and indicator linkages. Printing and exchange are station services."
INTRO_LINE = "Two arms, two prints. The first draw reveals the lead of the wedges."
ROOT = S.ROOT
M = ROOT + "/Mech"
RIG = M + "/Frame"
CP = M + "/Coupon"
GA = M + "/Gauge"
BT = .80
Z = .900
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True

MAIN_CAM = ((1.39, -.45, 1.83), (.39, -.035, .93), 26.)
PIP_OFF = (.06, -.14, .205)
PIP_FOCAL = 37.
FAST_CONTACTS = IK_SMOOTH = True
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
DECLARED_JOINTS = [RIG + "/", CP + "/", GA + "/"]
ENDS = ((-1, "fixed"), (1, "travel"))
SIDES = ((-1, "near"), (1, "far"))
WHEELS = {"feed": (-119, 46, 14), "trim": (-251, 46, 14), "release": (147, 20.1, 14)}
GAUGE_SPAN_MM = 40.2
LAG_WARNING_MM = .040
LAG_LAMP = ROOT + "/Furniture/Instruments/LagLamp"
PARTS = {n: RIG + "/" + n for n in [*WHEELS, "head", "tray"]}
for _, end in ENDS:
    PARTS[end] = CP + "/" + end
    PARTS["beam_"+end] = GA + "/beam_" + end
    PARTS["yoke_"+end] = RIG + "/yoke_" + end
    for _, side in SIDES:
        for k, root in (("shoe", RIG), ("clip", GA)):
            n = "_".join([k, end, side])
            PARTS[n] = root + "/" + n
SEALABLE = dict.fromkeys(PARTS, False)


def make_spec(seed, variant=None):
    rng = np.random.default_rng(83000 + int(seed))
    j = lambda a: round(float(rng.uniform(-a, a)), 6)
    spec = {
        "frame": [.414+j(.013), j(.011), Z],
        "blank": [.401+j(.022), -.397+j(.016), Z],
        "cradle": [.425+j(.018), .299+j(.020), Z],
        "lead_mm": float(rng.choice([-1,1])) * float(rng.uniform(.5, 2.0)),
        "play_mm": float(rng.uniform(.6, 2.5)),
        "mu": [float(rng.uniform(.63, .92)) for _ in ENDS],
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, -0.32, BT + 0.012],
        "clear_top_z": Z + .07,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},

        "backup_mm": float(rng.choice([-1,1])) * float(rng.uniform(1.30, 1.78)),
        # Three pivot bores with fine adjustment within each.
        "leverage": float(rng.choice([3.25, 10.05, 5.70]) + rng.uniform(0., .20)),
        "hidden": ["lead_mm", "mu", "backup_mm", "leverage"]
    }
    # Reversing the output clevis reverses only the incremental pad response.
    spec["leverage"] *= int(rng.choice([-1, 1]))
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
    plated top on welded square legs, a lower shelf, the arms on riser plates."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.40, .46, .49), .54, .24)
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
def name_of(p):
    if "/Furniture/" in p: return "frame"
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
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 2 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]



def CAMERAS(spec):
    return {"overview": MAIN_CAM,
            "frame": ((.414,-.003,1.38),(.414,0,Z),31.),
            "meters": ((.625,.012,1.179),(.625,.013,Z),23.),
            "waist": ((.414,-.001,1.068),(.414,0,Z),38.),
            "tabs": ((.414,-.001,1.15),(.414,0,Z),26.),
            "profile": ((.45,-.34,1.02),(.414,0,Z),36.),
            "stock": ((.40,-.399,1.24),(.40,-.397,Z),26.),
            "gauge": ((.45,.22,1.12),(.425,.30,Z),36.),
            "controls": ((.414,-.18,1.34),(.414,-.18,Z),31.)}


def metres(v):
    return tuple(float(x)*.001 for x in v)


def at(p, delta):
    return tuple(np.add(p, metres(delta)))


def art(A, root, origin=None):
    prim = UsdGeom.Xform.Define(A.stage, root).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(prim)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(prim)
    pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(64)
    pa.CreateSolverVelocityIterationCountAttr(8)
    if origin is not None:
        base = body(A, root + "/Base", origin, .5)
        fj = UsdPhysics.FixedJoint.Define(A.stage, root + "/FixToWorld")
        fj.CreateBody1Rel().SetTargets([base])
        fj.CreateLocalPos0Attr(Gf.Vec3f(*map(float, origin)))
        return base


def body(A, path, pos, mass, inertia=.0001):
    prim = S.rigid(A, path, pos, 0., mass)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(inertia))
    return path


def axis(A, base, path, xyz, direction, limits, spring, damp, target=0., cap=1e4, ang=0.):
    """Prismatic links as in the press shoes, or an angular spindle. SI gains, degrees for rotary coordinates."""
    spin = direction in ("turn", "pitch")
    cls = UsdPhysics.RevoluteJoint if spin else UsdPhysics.PrismaticJoint
    j = cls.Define(A.stage, path+"_joint")
    j.CreateBody0Rel().SetTargets([base])
    j.CreateBody1Rel().SetTargets([path])
    j.CreateAxisAttr({"turn": "Z", "pitch": "Y"}.get(direction, direction))
    j.CreateCollisionEnabledAttr(False)
    j.CreateLocalPos0Attr(Gf.Vec3f(*metres(xyz)))
    q = Gf.Quatf(math.cos(ang/2), 0., 0., math.sin(ang/2))
    j.CreateLocalRot0Attr(q)
    j.CreateLocalRot1Attr(q)
    j.CreateLowerLimitAttr(float(limits[0]))
    j.CreateUpperLimitAttr(float(limits[1]))
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular" if spin else "linear")
    d.CreateTypeAttr("force")
    scale = math.pi/180 if spin else 1.
    d.CreateStiffnessAttr(float(spring*scale))
    d.CreateDampingAttr(float(damp*scale))
    d.CreateTargetPositionAttr(float(target))
    d.CreateMaxForceAttr(float(cap))


def add_task(A, spec):
    steel = A.mat("Satin", (.49,.56,.61), .29,.68)
    dark = A.mat("Anodised", (.035,.063,.091), .42,.42)
    blue = A.mat("Enamel", (.033,.19,.31), .37,.32)
    gold = A.mat("Bronze", (.83,.44,.12), .33,.65)
    red = A.mat("Vermilion", (.94,.08,.022), .42)
    white = A.mat("Ivory", (.95,.96,.87), .55)
    aqua = A.mat("Jade", (.02,.68,.48), .42)
    pm = A.pmat("iron", .4,.35)
    def box(path, name, c, size, look, mat=pm):
        p = path+"/"+name
        A.box(p, metres(c), metres(size), look, .00055)
        if mat:
            A.collider_box(p+"Col", metres(c), metres(size), mat, .00022)
    def block(name, where):
        path = ROOT+"/Furniture/"+name
        A.xform(path, where)
        return path

    origin = spec["frame"]
    table = block("Bed",origin)
    box(table,"Bed",(0,-58,-87),(277,542,26),dark)
    for s in (-1,1):
        box(table,"Rail"+str(s),(0,43*s,-53),(248,14,42),steel)
        for j in (-1,1):
            A.prism(table+f"/bolt{s}_{j}",metres((115*j,43*s,-31)),.005,.003,dark,6)
    base = art(A,RIG,origin)
    head = body(A,PARTS["head"],origin,.74,.002)
    axis(A,base,head,(0,0,0),"X",(-.002,.017),5000,95)
    # The tray supports the tab ends until the linked cam withdraws it.
    tray = body(A,PARTS["tray"],origin,.24,.001)
    axis(A,base,tray,(0,0,0),"Z",(-.022,0.),110000,240,.0001)
    box(tray,"Web",(0,0,-17),(192,18,6),blue)
    for s,end in ENDS:
        box(tray,"Seat"+end,(78*s,0,-9),(32,16,10),aqua)
        support = base if s<0 else head
        x = 78*s
        # The return flanges leave six millimetres below the tab shoulders.
        for j, side in SIDES:
            box(support,"Guard"+end+side,(47*s,16*j,-14),(24,13,8),steel)
            box(support,"Rib"+end+side,(56*s,16*j,-21),(18,13,10),blue)
            # Two millimetres above the ways. The declared head slide carries the saddle.
            box(support,"Saddle"+end+side,(x,25*j,-26),(55,28,8),blue)
        # Each wedge cassette draws in on a sprung backing slide. One has lost motion.
        lead = s*spec["lead_mm"]
        back = body(A,RIG+"/back_"+end,at(origin,(x,0,0)),.21,.00035)
        stroke = lead*.001 if lead>0 else .00015
        axis(A,support,back,(x,0,0),"X",(-stroke,0.) if s>0 else (0.,stroke),
             8800 if lead>0 else 82000,100)
        yoke = body(A,PARTS["yoke_"+end],at(origin,(x,0,0)),.22,.00034)
        axis(A,back,yoke,(0,0,0),"turn",(-4.,4.),180, .48)
        for j,side in SIDES:
            key = end+"_"+side
            start = (16.+.5*spec["play_mm"])*j
            box(yoke,"Guide"+side,(0,j*32,-3),(41,12,37),blue)
            box(yoke,"Rail"+side,(0,j*32,16),(40,9,1.5),steel,None)
            w = body(A,RIG+"/slide_"+key,at(origin,(x,start,0)),.115)
            axis(A,yoke,w,(0,start,0),"Y",(-.009,.009),42000,125)
            f = body(A,PARTS["shoe_"+key],at(origin,(x,start,0)),.080)
            # Inward axial draw of each wedge also closes its face on the tab.
            a = math.atan2(-j*math.sin(math.radians(8)), -s*math.cos(math.radians(8)))
            axis(A,w,f,(0,0,0),"X",(-.0003,.00065),15000,45,.0005,ang=a)
            box(f,"Stem",(0,j*10,0),(20,5,9),steel,None)
            box(f,"Shoe",(0,j*4,0),(30,8,16),gold,A.pmat("grit",.85,.77))
            box(f,"Band",(0,j*3,8.1),(4,6,.2),aqua,None)
            for i in range(-4,5):
                box(f,"tick"+str(i),(i,j*1.3,8.24),(.14,2.5 if i%2==0 else 1,.1),dark,None)

    for name,(y,r,w) in WHEELS.items():
        hub = body(A,PARTS[name],at(origin,(0,y,0)),.32,.0009)
        axis(A,base,hub,(0,y,0),"turn",{"feed":(-4,108),"trim":(-80,80),"release":(-5,64)}[name],0,3,.0,.052)
        colour = {"feed":gold,"release":red,"trim":aqua}[name]
        A.prism(table+"/"+name,metres((0,y,-46)),(r+13)*.001,.056,blue,56)
        for path,rad,z0,z1 in ((table+"/"+name,r+13,-74,-18),(hub+"/Rim",r+10,-16.5,-3.5)):
            points = [metres((rad*math.cos(t), (y if z0==-74 else 0)+rad*math.sin(t),z))
                      for t in np.arange(32)*math.pi/16 for z in (z0,z1)]
            h = A.hull(path+"Col",points,None)
            A.make_collider(h,pm,.0003)
            UsdGeom.Imageable(h).MakeInvisible()
        A.prism(hub+"/Rim",(0,0,-.010),(r+10)*.001,.013,dark,56)
        A.prism(hub+"/Boss",(0,0,-.017),.011,.006,steel,32)
        box(hub,"Bar",(0,0,-5),(2*r+14,18,6),colour)
        for j in (-1,1):
            box(hub,"Pin"+str(j),(r*j,0,8),(12,w,20),colour)
            A.prism(hub+"/Spot"+str(j),metres((r*j,0,18.1)),.003,.0002,white if j>0 else dark,16)
        for i in range(-8,12):
            a = math.radians(i*10)
            A.prism(table+"/"+name+"Tick"+str(i),metres(((r+12)*math.cos(a),y+(r+12)*math.sin(a),-17.8)),
                    .0016 if i%3==0 else .0008,.0005,white,12)

    blank = spec["blank"]
    rack = block("BlankRack",blank)
    box(rack,"Plinth",(0,0,-55),(218,62,90),blue)
    box(rack,"Bed",(0,0,-7),(200,16,6),steel)
    for j in (-1,1):
        box(rack,"Guard"+str(j),(0,24*j,-1),(218,10,18),dark)
        box(rack,"Stop"+str(j),(104*j,0,-1),(10,38,18),dark)
        box(rack,"Bridge"+str(j),(0,13.5*j,-1),(68,11,18),dark)
    art(A,CP)
    flex = body(A,CP+"/Flexure",blank,.016,1.e-5)
    for i,(s,end) in enumerate(ENDS):
        part = body(A,PARTS[end],blank,.052,.00016)
        UsdPhysics.MassAPI(A.stage.GetPrimAtPath(part)).CreateCenterOfMassAttr(Gf.Vec3f(.056*s,0.,0.))
        # Ground edges with a 0.65 mm chamfer. A hook closed on this slope can walk off.
        profile = [(6.35,4),(7,3.35),(7,-3.35),(6.35,-4),(-6.35,-4),(-7,-3.35),(-7,3.35),(-6.35,4)]
        waist = A.hull(part+"/Waist",[metres((x,y,z)) for x in (0,36*s) for y,z in profile],dark)
        A.make_collider(waist,A.pmat("laminate",.78,.70),.00018)
        # Preserve the flat bearing land when convex cooking simplifies the tiny bevel.
        A.collider_box(part+"/Land",metres((18*s,0,0)),metres((36,14,6.7)),A.pmat("laminate",.78,.70),.00018)
        box(part,"Tab",(66.5*s,0,0),(61,24,8),A.mat("Linen",(.80,.68,.42),.56),
            A.pmat("glass"+end,spec["mu"][i],spec["mu"][i]*.88,"min"))
        for j in (-1,1):
            A.prism(part+"/Dot"+str(j),metres((78*s,j*10,4.1)),.0011,.0002,red,24)
        # Brittle witness strips on the bending element, isolated from axial travel.
        for j in (-1,1):
            box(part,"Witness"+str(j),(8*s,j*5.8,4.06),(16,1.1,.12),gold,None)
        box(part,"Line",(20*s,0,4.08),(.6,14,.16),white,None)
    axis(A,PARTS["fixed"],flex,(0,0,0),"X",(-.003,.004),50000,45)
    carrier = body(A,CP+"/Leaf",blank,.004,1.e-5)
    axis(A,flex,carrier,(0,0,0),"pitch",(-4.,4.),2.,.025)
    axis(A,carrier,PARTS["travel"],(0,0,0),"turn",(-12,12),1.8,.029)
    add_gauge(A, spec, box, block, steel, dark, blue, gold, red, white, aqua)
    indicators(A, origin, base, block, box, steel, dark, blue, red, white, aqua)
    return {"frame":RIG,"coupon":CP,"gauge":GA}


def add_gauge(A, spec, box, block, steel, dark, blue, gold, red, white, aqua):
    pos = spec["cradle"]
    rack = block("GaugeStand",pos)
    box(rack,"Post",(0,0,-53.5),(78,54,93),blue)
    art(A,GA)
    for s,end in ENDS:
        x = s*GAUGE_SPAN_MM/2
        p = body(A,PARTS["beam_"+end],at(pos,(x,0,0)),.026,2.e-5)
        box(p,"Bridge",(0,0,7),(11,16,6),steel)
        box(p,"Beam",(-10*s,0,14),(20,6,12),blue)
        box(p,"Index",(0,0,20.12),(.65,6,.24),white,None)
        if s<0:
            box(p,"Tongue",(20,0,14),(12,4,5),steel,None)
        for j,side in SIDES:
            path = body(A,PARTS["clip_"+end+"_"+side],at(pos,(x,j*6,0)),.012,8.e-6)
            axis(A,p,path,(0,j*6,0),"Y",(-.009,0) if j<0 else (0,.009),570,6,-j*.006)
            box(path,"Blade",(0,j*2,0),(2,4,8),gold,A.pmat("knife",1.05,.98,"max"))
            box(path,"Hook",(0,j*.8,-5.8),(7,6.4,2.4),steel)
            box(path,"Shank",(0,j*3,6),(7,2,23),steel)
            box(path,"Ear",(0,j*4.5,17),(9,3,13),red,A.pmat("rubber",.90,.84))
            box(path,"Lip",(0,j*4,24.5),(11,4,2),gold)
    axis(A,PARTS["beam_fixed"],PARTS["beam_travel"],(GAUGE_SPAN_MM,0,0),"X",(-.004,.005),45,2)


def gauge_extension(fixed, travel):
    """Slide travel in mm, measured along the fixed beam's local x axis."""
    q = np.asarray(fixed["quat_wxyz"])
    w, x, y, z = q / np.linalg.norm(q)
    axis_x = np.array([1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)])
    separation = np.subtract(travel["pos"], fixed["pos"])
    return 1000 * (axis_x @ separation) - GAUGE_SPAN_MM


def yaw(state):
    w,x,y,z = state["quat_wxyz"]
    return math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))


def flexure_angles(fixed, travel):
    """Resolve the pitch spring followed by the yaw spring, in the coupon frame."""
    a,b,c,d = fixed["quat_wxyz"]
    w,x,y,z = travel["quat_wxyz"]
    # conjugate(fixed) * travel = Ry(pitch) * Rz(yaw). Each half-angle
    # can be recovered from its quaternion component and the scalar part.
    scalar = a*w + b*x + c*y + d*z
    pitch_component = a*y + b*z - c*w - d*x
    yaw_component = a*z - b*y + c*x - d*w
    pitch = math.remainder(2*math.atan2(pitch_component, scalar), math.tau)
    twist = math.remainder(2*math.atan2(yaw_component, scalar), math.tau)
    return pitch, twist


def drive(env, path, target, spin=False):
    d = UsdPhysics.DriveAPI.Get(env.stage.GetPrimAtPath(path+"_joint"), "angular" if spin else "linear")
    d.GetTargetPositionAttr().Set(float(target))


def cams(env, release, feed, trim, force):
    # Link the two release cams. Their dwell at either end leaves the followers free of the stops.
    closed = min(1.,max(0.,(release-7)/33))
    drop = min(1.,max(0.,(release-40)/12))
    drive(env,PARTS["tray"],.0001-.019*drop)
    drive(env,PARTS["head"],.00013*feed)
    # A differential ramp behind the wedge pair takes up its slack on the first draw.
    sp = env.spec
    # Above its preload the outboard pad takes incremental load. The
    # differential acts through a rocker with an adjustable pivot.
    load = max(0., min(45., force))
    lead = sp["lead_mm"] - .040*trim
    rocking = min(load,10.)*lead + max(0.,load-10.)*(sp["leverage"]*lead + sp["backup_mm"])
    draw = .029 * rocking
    for s,end in ENDS:
        drive(env,PARTS["yoke_"+end],s*draw,True)
        for j,side in SIDES:
            drive(env,RIG+"/slide_"+end+"_"+side,-j*(.00575+.0005*sp["play_mm"])*closed)


def read(env):
    o = env.spec["frame"]
    state = {n:env.part_state(n) for n in PARTS}
    angles = {k:yaw(state[k]) for k in WHEELS}
    p = {n:1000*(np.array(v["pos"])-o) for n,v in state.items()}
    head = p["head"][0]
    force = 5*(.13*angles["feed"]-head)
    pitch, twist = flexure_angles(state["fixed"], state["travel"])
    bend = 1.8*twist
    dots, lines, gape, shoes = [], [], [], []
    for s,end in ENDS:
        u = math.radians(yaw(state[end]))
        dot = p[end][0]+s*78*math.cos(u)
        dots.append(dot-np.mean([p["shoe_"+end+"_"+side][0] for j,side in SIDES]))
        lines.append(p["beam_"+end][0] - p[end][0]-s*20*math.cos(u))
        for j,side in SIDES:
            gape.append(j*(p["clip_"+end+"_"+side][1]-p["beam_"+end][1]))
            shoes.append(j*p["shoe_"+end+"_"+side][1])
    return dict(force=force,bend=bend,leaf=2.*pitch,head=head,dots=dots,lines=lines,
                gap=gape,shoes=shoes,tray=p["tray"][2],extension=p["travel"][0]-p["fixed"][0],
                pointer=gauge_extension(state["beam_fixed"],state["beam_travel"]),**angles)


def extra_state(env):
    r = read(env)
    # Damped barrel cam driven through a flexure. Its actual output
    # operates the grip slides and tray. Filter the two encoders alike.
    past = [row["rig"] for row in env.trace[-2:]]
    lever = median([a["release"] for a in past] + [r["release"]]) if len(past)==2 else 0.
    cam = past[-1]["cam"] if past else 0.
    r["cam"] = lever + (cam-lever)*math.exp(-1./6)
    r["windup"] = lever-r["cam"]
    cams(env,r["cam"],r["feed"],r["trim"],r["force"])
    drive(env,RIG+"/twist",.008*min(7,max(-7,r["windup"])))
    # A light follower coupled to the direct index by a hairspring and
    # damped to the case. Filter contact chatter before integrating its motion.
    x = median([a["pointer"] for a in past] + [r["pointer"]]) if len(past)==2 else 0.
    last = past[-1]["follower"] if past else 0.
    r["follower"] = x + (last-x)*math.exp(-1./(30*.45))
    r["lag"] = x-r["follower"]
    # A fixed telltale remains legible when both moving indices reach a scale stop.
    warning = abs(round(r["lag"], 6)) >= LAG_WARNING_MM
    if not past or warning != (abs(past[-1]["lag"]) >= LAG_WARNING_MM):
        lamp = UsdGeom.Imageable(env.stage.GetPrimAtPath(LAG_LAMP))
        lamp.GetVisibilityAttr().Set(UsdGeom.Tokens.inherited if warning else UsdGeom.Tokens.invisible)
    drive(env,RIG+"/follower",.001*min(56,max(-56,40*r["follower"])))
    for i,v in enumerate((2*r["force"]-50,2400*r["bend"],2400*r["leaf"],40*r["pointer"])):
        drive(env,RIG+"/needle"+str(i),.001*min(56,max(-56,v)))
    for i, value in ((1, r["bend"]), (2, r["leaf"])):
        drive(env,RIG+"/warning"+str(i),.003 if abs(value)>=.009 else 0.)
    return {"rig": {k: np.round(v,6).tolist() for k,v in r.items()}}


def privileged_observation(env):
    objs = {}
    for k in PARTS:
        s = env.part_state(k)
        objs[k] = {"pos":np.round(s["pos"],6).tolist(),"quat_wxyz":np.round(s["quat_wxyz"],7).tolist()}
    fx = {k:env.spec[k] for k in ("frame","blank","cradle")}
    fx.update(worktop_z=BT, wheel_pins_mm=WHEELS, tab_mm=[61,24,8], waist_mm=[72,14,8],
              marks_from_split_mm=[20,78], beam_pitch_mm=GAUGE_SPAN_MM, clip_ear_slot_mm=5,
              notes="Coupon origins at waist split. Beam origins at knife centres. Wheel pin data: y from frame, radius, width.")
    return {"objects":objs,"fixtures":fx}


def pip_focus(env):
    return env.focus if env.focus is not None else env.spec["frame"]


def indicators(A, origin, base, block, box, steel, dark, blue, red, white, aqua):
    """Remote indicators, including opposed edge comparators and cam twist."""
    panel = block("Instruments",at(origin,(211,0,0)))
    amber = A.mat("Amber",(1.,.39,.015),.4)
    # Auxiliary wind-up scale above the load row. Its index reads the
    # difference between the lever and cam, in degrees.
    box(panel,"Extension",(0,81,-55),(136,26,90),blue)
    box(panel,"Surround",(0,81,-6),(134,26,8),dark)
    A.collider_box(panel+"/Glass",(0,.081,.001),(.134,.026,.006),A.pmat("lens",.27,.23))
    box(panel,"Windup",(0,81,-1),(125,22,2),white,None)
    for j in (-1,1):
        box(panel,"Caution"+str(j),(30*j,81,.12),(20,20,.22),amber,None)
        box(panel,"Over"+str(j),(49*j,81,.12),(18,20,.22),dark,None)
    for k in range(-5,6):
        box(panel,"Degree"+str(k),(8*k,81,.32),(.55,19 if k==0 else 10,.18),dark,None)
    index = body(A,RIG+"/twist",at(origin,(211,81,0)),.015)
    axis(A,base,index,(211,81,0),"X",(-.058,.058),5000,16)
    box(index,"Index",(0,0,1.2),(1.5,19,1.3),red,None)
    box(panel,"Pedestal",(0,0,-55),(136,136,90),blue)
    box(panel,"Bezel",(0,0,-6),(134,134,8),dark)
    box(panel,"LagLampBase",(0,-63,1),(52,5,.6),dark,None)
    box(panel,"LagLamp",(0,-63,1.5),(50,4,.6),amber,None)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(LAG_LAMP)).MakeInvisible()
    A.collider_box(panel+"/Cover",(0,0,.001),(.134,.134,.006),A.pmat("lens",.27,.23))
    for i,y in enumerate((48,16,-16,-48)):
        face = panel+"/Scale"+str(i)
        A.xform(face,metres((0,y,0)))
        box(face,"Dial",(0,0,-1),(125,26,2),white,None)
        if i in (1,2):
            for sign in (-1,1):
                box(face,"Warning"+str(sign),(sign*39.8,0,.1),(36.4,21,.2),amber,None)
            bands = [(0,36)]
        elif i==0:
            bands = [(-30,8),(30,8)]
        else:
            bands = [(0,24),(26,20)]
        for j,(x,w) in enumerate(bands):
            box(face,"Target"+str(j),(x,0,.12),(w,21,.22),aqua,None)
        # 1 N, 1 mN m and 0.1 mm ticks. Full-length lines at the reference values.
        ticks = (range(-25,26),range(-23,24),range(-23,24),range(-14,15))[i]
        for k in ticks:
            major = ((k+25)%10==0 if i==0 else k%5==0)
            x = (2,2.4,2.4,4)[i]*k
            box(face,"Tick"+str(k),(x,0 if major else 5,.32),(.52 if major else .31,19 if major else 9,.18),dark,None)
        needle = body(A,RIG+"/needle"+str(i),at(origin,(211,y,0)),.015)
        axis(A,base,needle,(211,y,0),"X",(-.058,.058),5000,16)
        box(needle,"Index",(0,0,1.2),(1.25,23,1.3),red,None)
        box(needle,"Tail",(0,-10,1.2),(4,3,1.3),red,None)
        if i==3:
            follower = body(A,RIG+"/follower",at(origin,(211,y,0)),.015)
            axis(A,base,follower,(211,y,0),"X",(-.058,.058),5000,16)
            box(follower,"Follower",(0,8,2.3),(1.1,9,.6),blue,None)
            for sign in (-1,1):
                box(follower,"Stop"+str(sign),(sign*2.8,11,2.3),(.45,3,.6),dark,None)
                box(follower,"Warning"+str(sign),(sign*1.6,11,2.3),(.5,3,.6),amber,None)
        if i in (1,2):
            flag = body(A,RIG+"/warning"+str(i),at(origin,(211,y,0)),.006)
            axis(A,needle,flag,(0,0,0),"Z",(0.,.003),3000,9)
            box(flag,"Warning",(0,0,-.38),(2.5,23,.6),amber,None)
