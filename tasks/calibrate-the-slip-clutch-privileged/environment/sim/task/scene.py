"""A labelling-machine take-up clutch on a calibrated spring test stand."""
import math
import numpy as np
from pxr import Gf, PhysicsSchemaTools, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "calibrate-the-slip-clutch"
TITLE = "Calibrate a slip clutch"
GOAL = "Set the take-up clutch to slip at 0.78–0.86 N·m and prove the locked setting twice."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
MECH = ROOT + "/Tester"
PARTS = {n: MECH + "/" + n.title() for n in ("shaft", "drum", "sleeve", "ring", "tab", "peg", "pointer", "needle")}
# Adjust carries the brake insert and its liners. ResetSlide carries the indexed cam
# and elastic fork. TabSlide carries the detents and keeper.
DECLARED_JOINTS = [MECH + "/Joints"]
SEALABLE = dict.fromkeys(PARTS, False)
FAST_CONTACTS = IK_SMOOTH = FRICTION_ANCHORS = True
BT, Z = .80, .895
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((1.20, -.74, 1.62), (.32, -.04, .95), 23.)
PIP_OFF, PIP_FOCAL = (.09, -.12, .18), 48.
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
# A fine screw loads the axial spring through a yoke. The travel datum is the as-received position.
LEAD, PACK_K, PACK_R, PITCH = .0032, 63000., .021, 6.
KEEPER_TRAVEL_MM = .45
LINER_WARNING_FRACTION = .55
FORK_ARM_FRACTION = .52
PAWL_RETURN_N = 1.5
EAR_LIMIT_N = 15.
THRUST_LIMIT_N = 16.
LIP_LIMIT_N = 13.
LIP_WARNING_N = 7.
TAB_SIDE_LIMIT_N = 11.
TAB_SIDE_WARNING_N = 6.
FORCE_ALLOWANCE_N = .01
TRAVEL_ALLOWANCE_MM = .005
LIP_LAMP = ROOT + "/Dial/LipLamp"
TAB_LAMP = ROOT + "/Dial/TabLamp"
POCKET_LAMP = ROOT + "/Dial/PocketLamp"
FORK_PICKUP = ROOT + "/Dial/ForkPickup"
FORK_WHITE = ROOT + "/Dial/ForkWhite"
LIP_PATHS = {PARTS["drum"] + f"/Dog{i}/LeadIn": i for i in range(8)}

# Four walls border the two blind face pockets, in order around their mouths.
POCKET_PATHS = {PARTS["ring"] + f"/Face/Seg{k:02d}": f"wall{j}"
                for j, k in enumerate((58, 1, 28, 31))}


def make_spec(seed, variant=None):
    rng = np.random.default_rng(55200 + int(seed))
    x, y = np.round(rng.uniform([.435, -.035], [.465, .005]), 5).tolist()
    mu = float(rng.uniform(.25, .34))
    initial = float(rng.uniform(.46, .60) if rng.integers(2) == 0 else rng.uniform(1., 1.14))
    return {"seed": int(seed), "task": TASK_ID, "worktop_z": BT, "robot_base": [0., 0., BT+.012],
            "clear_top_z": Z+.075, "axis_xy": [x,y], "ring_xy": [x,y+.125], "tab_xy": [x+.032,y+.125],
            "gauge_xy": [x-.108,y+.052], "peg_xy": [x-.072,y-.018],
            "dog_phase_deg": float(rng.uniform(-22.5,22.5)), "mu": mu, "preload_m": initial/(mu*PACK_R*PACK_K),
            "cam_phase_rad": float(rng.uniform(0., math.tau)),
            "upper_detent_m": float(rng.uniform(.0060, .0125)),
            "insert_rating_N": float(rng.uniform(6.3, 11.7)),
            "fork_rating_mm": float(rng.uniform(.42, .78)),
            "deep_track_first": bool(rng.integers(2)),
            "hidden": ["mu", "preload_m", "cam_phase_rad", "upper_detent_m",
                       "insert_rating_N", "fork_rating_mm", "deep_track_first"],
            "station": {"center_xy": [-.02,-.60], "top_z": BT+.32, "opening":[.25,.15], "depth":.27}}

def brake_torque(spec):
    # The spring insert supplies the brake preload and carries the pocket liners.
    return .174 * spec["insert_rating_N"] / 9.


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


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 2 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]



def body(A, name, pos, mass, inertia):
    p = S.rigid(A, PARTS[name], pos, 0., mass)
    m = UsdPhysics.MassAPI(p)
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    m.CreateCenterOfMassAttr(Gf.Vec3f(0,0,0))

def joint(A, name, parent, child, offset, linear=False, limits=None,
          stiffness=0., damping=0., cap=10., target=0.):
    cls = UsdPhysics.PrismaticJoint if linear else UsdPhysics.RevoluteJoint
    j = cls.Define(A.stage, DECLARED_JOINTS[0]+"/"+name)
    j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([PARTS[child]])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float,offset)))
    j.CreateAxisAttr("Z")
    j.CreateCollisionEnabledAttr(False)
    if limits:
        j.CreateLowerLimitAttr(limits[0])
        j.CreateUpperLimitAttr(limits[1])
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear" if linear else "angular")
    d.CreateTypeAttr("force")
    d.CreateTargetVelocityAttr(0.)
    d.CreateTargetPositionAttr(target)
    d.CreateStiffnessAttr(stiffness)
    d.CreateDampingAttr(damping)
    d.CreateMaxForceAttr(cap)

def disk(A,path,xyz,r,h,mat,pm=None):
    p=A.prism(path,xyz,r,h,mat,64)
    if pm:
        A.make_collider(p,pm,.00025)

def block(A,path,xyz,size,mat,pm=None):
    A.box(path,xyz,size,mat,.00035)
    if pm:
        A.collider_box(path+"Col",xyz,size,pm,.00025)

def add_task(A, spec):
    x,y=spec["axis_xy"]
    root=UsdGeom.Xform.Define(A.stage, MECH)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa=PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim())
    pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(64)
    pa.CreateSolverVelocityIterationCountAttr(8)
    base=MECH+"/Base"
    S.rigid(A, base,(x,y,Z),0.,1.5)
    fix=UsdPhysics.FixedJoint.Define(A.stage,DECLARED_JOINTS[0]+"/Clamp")
    fix.CreateBody1Rel().SetTargets([base])
    fix.CreateLocalPos0Attr(Gf.Vec3f(x,y,Z))
    dark=A.mat("BlueCast",(.045,.16,.21),.42,.42)
    brass=A.mat("Brass",(.64,.36,.08),.33,.65)
    zinc=A.mat("DieCast",(.48,.5,.51),.28,.72)
    white=A.mat("Enamel",(.95,.95,.87),.42)
    pm=A.pmat("steel",.35,.30)
    oil=A.pmat("oily",.22,.20,combine="min")
    block(A,base+"/Bed",(-.034,.050,-.062),(.244,.245,.066),dark,pm)
    for dx in [-.140,.070]:
        for dy in [-.056,.154]:
            A.prism(base+f"/Bolt{int((dx+.2)*100)}_{int((dy+.1)*100)}",(dx,dy,-.026),.005,.006,zinc,6)
    casing=ROOT+"/Guard"
    A.xform(casing,(x,y,Z))
    S.ring_colliders(A,casing+"/Wall",(0,0),.029,.037,-.029,.021,pm,32,visual_mat=dark)
    # Bridges cover the drum except for opposed 65-degree service arcs.
    S.ring_colliders(A,casing+"/Bridges",(0,0),.009,.032,.015,.021,pm,72,
                     skip=lambda a: abs(a%180-90)<32.4,visual_mat=dark)
    disk(A,casing+"/InnerShield",(0,0,.017),.021,.008,dark,pm)
    body(A,"shaft",(x,y,Z),.30,(.00020,.00020,.00028))
    body(A,"drum",(x,y,Z),.23,(.00012,.00012,.00018))
    joint(A,"Bar",base,"shaft",(0,0,0),stiffness=5*math.pi/180,damping=.0017)
    joint(A,"Pack",PARTS["shaft"],"drum",(0,0,0),damping=100.,cap=spec["mu"]*PACK_K*PACK_R*spec["preload_m"])
    sh,dr=PARTS["shaft"],PARTS["drum"]
    disk(A,sh+"/Head",(0,0,.022),.007,.003,zinc)
    disk(A,dr+"/Web",(0,0,-.0145),.028,.005,zinc,oil)
    disk(A,dr+"/Hub",(0,0,-.003),.0208,.019,zinc,oil)
    # Use an analytic cylinder: reducing a many-sided convex mesh to a coarse hull
    # gives an oily collar artificial flats which act as drive faces.
    disk(A,dr+"/Land",(0,0,.008),.0238,.004,zinc)
    land=UsdGeom.Cylinder.Define(A.stage,dr+"/LandCol")
    land.CreateRadiusAttr(.0238)
    land.CreateHeightAttr(.004)
    UsdGeom.XformCommonAPI(land).SetTranslate(Gf.Vec3d(0,0,.008))
    A.make_collider(land.GetPrim(),oil,.0002)
    UsdGeom.Imageable(land).MakeInvisible()
    # A narrow witness collar is visible beyond the fixed centre shield.

    # Two independently keyed line carriers share a small inspection window above the guard.
    S.ring_colliders(A,dr+"/IndexCollar",(0,0),.0074,.011,.0215,.0236,oil,24,visual_mat=brass)
    block(A,dr+"/IndexLine",(0,.0092,.02374),(.00115,.0033,.00022),white)
    crystal=A.prism(casing+"/SightCrystal",(0,0,.026),.012,.002,dark,32)
    A.make_collider(crystal,pm,.00025)
    UsdGeom.Imageable(crystal).MakeInvisible()
    block(A,sh+"/ShaftLine",(0,.0034,.02355),(.0011,.0062,.0002),white)

    for i in range(8):
        p=dr+f"/Dog{i}"
        A.xform(p,(0,0,0),spec["dog_phase_deg"]+i*45)
        block(A,p+"/Back",(0,.0241,-.0055),(.0066,.0082,.013),zinc,oil)
        # Narrow, unbacked top with a wedge in plan and a bevel along its upper edge.
        pts=[(t,r,h) for h,bevel in [(.001,0.),(.0055,.0008)]
             for t,r in [(-.006,.022),(.005,.022),(.005,.0234-bevel),(-.006,.02564-bevel)]]
        p0=A.hull(p+"/LeadIn",pts,brass)
        A.make_collider(p0,oil,.00025)
    add_adjuster(A,spec,base,dark,brass,zinc,pm)
    add_gauge(A,spec,base,white,dark,brass,pm)
    return {"clutch":MECH,"service_guard":casing}

def add_adjuster(A,s,base,dark,brass,zinc,pm):
    x,y=s["axis_xy"]
    rx,ry=s["ring_xy"]
    body(A,"sleeve",(rx,ry,Z),.16,(.00005,.00005,.00008))
    joint(A,"ThreadTravel",base,"sleeve",(rx-x,ry-y,0),True,(-.002,.002),90000.,180.,300.)
    body(A,"ring",(rx,ry,Z),.16,(.00005,.00005,.00008))
    joint(A,"Adjust",PARTS["sleeve"],"ring",(0,0,0),limits=(-164.,164.),damping=35.,cap=brake_torque(s))
    r=PARTS["ring"]
    disk(A,r+"/Floor",(0,0,-.004),.023,.004,brass,pm)
    disk(A,r+"/Crown",(0,0,.003),.016,.010,brass,pm)
    # Four millimetre wide blind pockets at opposing points on the pitch circle.
    S.ring_colliders(A,r+"/Face",(0,0),.0158,.023,-.002,.008,pm,60,
                     skip=lambda a: min(a%180,180-a%180)<6.01,visual_mat=brass,phase=3.)
    S.ring_colliders(A,r+"/Rim",(0,0),.021,.023,-.002,.008,pm,48,visual_mat=brass)
    for i in range(60):
        p=r+f"/Notch{i}"
        A.xform(p,(0,0,0),i*PITCH)
        block(A,p+"/Land",(.0224,0,.0083),(.0012,.00085,.0006),zinc)
    guard=ROOT+"/Adjuster"
    A.xform(guard,(rx,ry,Z))
    S.ring_colliders(A,guard+"/Skirt",(0,0),.0238,.029,-.029,.013,pm,40,skip=lambda a: min(a,360-a)<10,visual_mat=dark)
    # A fixed cover leaves a circular inspection slot over the holes. No accessible ring edge.
    disk(A,guard+"/Centre",(0,0,.0116),.016,.005,dark,pm)
    tx,ty=s["tab_xy"]
    body(A,"tab",(tx,ty,Z),.032,(.000006,)*3)
    joint(A,"TabSlide",base,"tab",(tx-x,ty-y,0),True,(0.,s["upper_detent_m"]+.0016),1600.,6.,12.,0.)
    tab=PARTS["tab"]
    block(A,tab+"/Stem",(0,0,.006),(.0042,.005,.024),zinc,pm)
    block(A,tab+"/LiftEar",(.004,0,.018),(.012,.008,.003),brass,pm)
    block(A,tab+"/Tongue",(-.005,0,.012),(.011,.0006,.005),zinc,pm)
    block(A,guard+"/Guide",(.032,0,-.021),(.012,.014,.022),dark,pm)

def add_gauge(A,s,base,white,dark,brass,pm):
    x,y=s["axis_xy"]
    gx,gy=s["gauge_xy"]
    p=ROOT+"/Dial"
    A.xform(p,(gx,gy,Z))
    disk(A,p+"/Bezel",(0,0,-.008),.039,.042,dark,pm)
    disk(A,p+"/Face",(0,0,.0132),.036,.0006,white)
    ink=A.mat("Ink",(.018,.026,.029),.50)
    green=A.mat("CalibrationBand",(.05,.52,.27),.45)
    red=A.mat("PeakRed",(.84,.10,.04),.40)
    # The two strain switches have separate lenses outside the marked scale.
    amber = A.mat("LipWarningAmber", (1.,.38,.015), emissive=(2.,.6,.01))
    blue = A.mat("TabWarningBlue", (.02,.18,1.), emissive=(.02,.18,2.))
    for lens, lamp, x_pos, color in [("LipLens", LIP_LAMP, -.010, amber),
                                    ("TabLens", TAB_LAMP, .005, blue)]:
        disk(A, p+"/"+lens, (x_pos,-.007,.014), .005, .001, dark)
        disk(A, lamp, (x_pos,-.007,.0147), .0045, .0005, color)
        UsdGeom.Imageable(A.stage.GetPrimAtPath(lamp)).MakeInvisible()
    violet = A.mat("LinerViolet", (.60,.02,.90), emissive=(1.,.01,2.))
    yellow = A.mat("FollowerYellow", (.90,.65,.01), emissive=(1.,.8,.01))
    bright = A.mat("ForkWhite", (.98,.98,.98), emissive=(1.7,1.7,1.7))
    for label, dx in [("LinerLens", -.012), ("ForkWindow", .008)]:
        disk(A, p+"/"+label, (dx,-.022,.014), .0054, .001, dark)
    for path, dx, mat in [(POCKET_LAMP,-.012,violet), (FORK_PICKUP,.008,yellow), (FORK_WHITE,.008,bright)]:
        disk(A, path, (dx,-.022,.0148), .0047, .0005, mat)
        UsdGeom.Imageable(A.stage.GetPrimAtPath(path)).MakeInvisible()
    for i in range(66):
        angle=8*math.degrees(i*.02/5)
        q=p+f"/Tick{i}"
        A.xform(q,(0,0,0),angle)
        block(A,q+"/Mark",(.0315,0,.0138),(.005 if i%5==0 else .0025,.0006,.0003),
              green if 39<=i<=43 else ink)
    # Major readings are printed on the dial face in the same frame as the ticks.
    digits={"0":"abcdef","1":"bc","2":"abged","4":"fgbc","8":"abcdefg"}
    segments={"a":(0,1,1,0),"b":(.55,.5,0,1),"c":(.55,-.5,0,1),
              "d":(0,-1,1,0),"e":(-.55,-.5,0,1),"f":(-.55,.5,0,1),"g":(0,0,1,0)}
    for label in ["0","0.4","0.8","1.2"]:
        angle=8*float(label)/5
        cx,cy=.0235*math.cos(angle),.0235*math.sin(angle)
        for column,char in enumerate(label):
            ox=cx+(column-(len(label)-1)/2)*.0024
            if char==".":
                block(A,p+f"/Dot{label[-1]}",(ox,cy-.0012,.0139),(.00045,.00045,.00015),ink)
                continue
            for seg in digits[char]:
                dx,dy,horizontal,vertical=segments[seg]
                block(A,p+f"/Number{label[-1]}_{column}_{seg}",(ox+dx*.0013,cy+dy*.0013,.0139),
                      (.00145 if horizontal else .00026,.00135 if vertical else .00026,.00015),ink)
    for name,r,h,mat in [("pointer",.032,.0149,ink),("needle",.028,.0162,red)]:
        body(A,name,(gx,gy,Z+h),.005,(.000004,)*3)
        # The light live pointer has a damped movement. The drag follower retains its peak.
        joint(A,name.title(),base,name,(gx-x,gy-y,h),stiffness=.000022 if name=="pointer" else .018,
              damping=.0000025 if name=="pointer" else .0004,cap=.10)
        block(A,PARTS[name]+"/Blade",(r/2,0,0),(r,.00165,.00065),mat)
    # An instrument crystal keeps hands off both pointers.
    glass=A.mat("Crystal",(.89,.96,1.),.12,.01,opacity=.12)
    crystal=A.prism(p+"/Glass",(0,0,.019),.0365,.002,glass,48)
    A.make_collider(crystal,pm,.00025)
    UsdGeom.Imageable(crystal).MakeInvisible()
    px,py=s["peg_xy"]
    body(A,"peg",(px,py,Z),.035,(.000003,)*3)
    joint(A,"ResetSlide",base,"peg",(px-x,py-y,0),True,(-.007,0.),900.,4.,25.,.00055)
    disk(A,PARTS["peg"]+"/Red",(0,0,.010),.004,.006,red,pm)
    disk(A,PARTS["peg"]+"/Stem",(0,0,.003),.002,.010,brass,pm)
    disk(A,base+"/PegBushing",(px-x,py-y,-.013),.007,.030,dark,pm)

def yaw(q):
    w,x,y,z=q
    return math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))

def name_of(p):
    for path,name in [("/Guard","guard"),("/Adjuster","adjuster_guard"),("/Dial","dial"),("/Base/","stand"),("/Bench/","bench")]:
        if path in p:
            return name
    return None

def on_contact_wants(a, b):
    return bool({a, b}.intersection(("drum", "tab", "peg", "ring"))) and any(
        name.startswith(("robot:", "tool:")) for name in (a, b))


def contact_surface(collider, cache):
    """Resolve the actual collision mesh and physical finger once per collider."""
    if collider not in cache:
        path = str(PhysicsSchemaTools.intToSdfPath(collider))
        link = path.partition("/Franka/")[2].partition("/")[0]
        surface = POCKET_PATHS.get(path, LIP_PATHS.get(path))
        if surface is None and path.startswith(PARTS["drum"] + "/"):
            surface = "drum"
        for part in ("tab", "peg"):
            if path.startswith(PARTS[part] + "/"):
                surface = part
        cache[collider] = (surface, link)
    return cache[collider]


def on_contact(env, a, b, points, friction=()):
    # The ordinary hook coalesces all drum shapes and both printed fingers.
    # Inspect the same PhysX report once per active step, preserving collider IDs.
    step = env.world.current_time_step_index
    if getattr(env, "_load_step", None) == step:
        return
    env._load_step = step
    if not hasattr(env, "_load_surfaces"):
        env._load_surfaces = {}
    if not hasattr(env, "_lip_impulse"):
        env._lip_impulse, env._hand_impulse, env._side_impulse, env._wall_impulse = {}, {}, {}, {}
    pairs, contacts, anchors = env.sim_if.get_full_contact_report()
    cx, cy = env.spec["axis_xy"]
    for h in pairs:
        if not h.num_contact_data:
            continue
        s0, link0 = contact_surface(h.collider0, env._load_surfaces)
        s1, link1 = contact_surface(h.collider1, env._load_surfaces)
        if s0 is not None and link1:
            target, link, sign = s0, link1, 1.
        elif s1 is not None and link0:
            target, link, sign = s1, link0, -1.
        else:
            continue
        key = (target, link)
        for report, start, count, normal in (
                (contacts, h.contact_data_offset, h.num_contact_data, True),
                (anchors, h.friction_anchors_offset, h.num_friction_anchors_data, False)):
            for i in range(start, start + count):
                sample = report[i]
                impulse = sign * np.array(tuple(sample.impulse))
                if normal and (isinstance(target, int) or target == "drum"):
                    env._drum_impulse_z = getattr(env, "_drum_impulse_z", 0.) + impulse[2]
                if isinstance(target, str) and target.startswith("wall"):
                    if normal:
                        x, y, _ = sample.position
                        rx, ry = env.spec["ring_xy"]
                        dx, dy = x-rx, y-ry
                        push = (dx*impulse[1]-dy*impulse[0])/math.hypot(dx, dy)
                        counts = env._wall_impulse
                        counts[key] = counts.get(key, 0.) + push
                elif isinstance(target, int):
                    x, y, _ = sample.position
                    dx, dy = x-cx, y-cy
                    tangential = (dx*impulse[1]-dy*impulse[0])/math.hypot(dx, dy)
                    env._lip_impulse[key] = env._lip_impulse.get(key, 0.) + tangential
                elif target != "drum":
                    if normal:
                        env._hand_impulse.setdefault(key, np.zeros(3))[:] += impulse
                    if target == "tab" and getattr(env, "_tab_wall", True):
                        env._side_impulse.setdefault(key, np.zeros(2))[:] += impulse[:2]


def hand_push(env, part):
    return 30 * sum(np.linalg.norm(v) for (name, _), v in getattr(env, "_hand_impulse", {}).items() if name == part)


def check_damage(env, st, name, sample, limit, reading="median"):
    window=st.setdefault(name+"_window",[])
    window.append(sample)
    del window[:-3]
    if not st.get(name) and len(window)==3 and sorted(window)[1]>limit:
        st[name]=True
        env.event(name, **{reading: round(sorted(window)[1], 4)})
    return st.get(name,False)

def warning_lamp(env, st, name, path, load, threshold, **detail):
    previous = st.get(name, False)
    lit = bool(load >= threshold or (previous and st["lamp_reset"] == st["resets"]))
    if lit != previous:
        lamp = UsdGeom.Imageable(env.stage.GetPrimAtPath(path))
        if lit:
            lamp.MakeVisible()
            env.event(name, load_N=load, **detail)
        else:
            lamp.MakeInvisible()
    st[name] = lit
    return lit

def extra_state(env):
    s=env.spec
    if not hasattr(env,"_clutch"):
        env._clutch={"peak":0., "up":False, "home":0., "resets":0, "prev":{}, "angles":{},
                     "drives":{}, "values":{}}
    st=env._clutch
    def command(j,kind,attr,value):
        k=(j,attr)
        if abs(st["values"].get(k,-99999.)-value)<1.e-7:
            return
        if k not in st["drives"]:
            prim=env.stage.GetPrimAtPath(DECLARED_JOINTS[0]+"/"+j)
            st["drives"][k]=prim.GetAttribute("drive:"+kind+":physics:"+attr)
        st["drives"][k].Set(float(value))
        st["values"][k]=value
    for n in ["shaft","drum","ring"]:
        a=yaw(env.part_state(n)["quat_wxyz"])
        st["angles"][n]=st["angles"].get(n,0.)+(a-st["prev"].get(n,0.)+180)%360-180
        st["prev"][n]=a
    shaft,drum,ring=[st["angles"][n] for n in ["shaft","drum","ring"]]
    tab=env.part_state("tab")["pos"][2]-Z
    ear_load=hand_push(env,"tab")
    ear_bent=check_damage(env,st,"ear_folded",ear_load,EAR_LIMIT_N + FORCE_ALLOWANCE_N)
    upper = s["upper_detent_m"]
    # The spring keeper retains the upper plunger. Only a tool pulling the
    # carrier beyond the upper detent can stretch its rolled retaining edge.
    lift = 30 * sum(max(0., v[2]) for (name, _), v in getattr(env, "_hand_impulse", {}).items() if name=="tab")
    keeper_extra = round(1000*max(0., tab-upper), 5) if lift>.005 else 0.
    stripped = check_damage(env, st, "keeper_stripped", keeper_extra,
                            KEEPER_TRAVEL_MM + TRAVEL_ALLOWANCE_MM, "median_mm")
    if stripped and st["up"]:
        st["up"] = False
        st["home"] = round(ring/PITCH)*PITCH
    elif not ear_bent and st["up"] and tab<upper*.47:
        st["up"]=False
        st["home"]=round(ring/PITCH)*PITCH
        env.event("lock_entered",notch_deg=st["home"])
    elif not stripped and not ear_bent and not st["up"] and tab>upper-.0014:
        st["up"]=True
        st["home"]=None
        env.event("lock_released")
    command("TabSlide","linear","targetPosition",upper if st["up"] else 0.)
    # Match the detent spring to the throw. The keeper stiffens at the upper end.
    slide_k = 8./(.53*upper) if st["up"] else 8./(upper-.0014)
    command("TabSlide","linear","stiffness",7500. if st["up"] and tab>upper else slide_k)
    walls = [round(30 * sum(abs(v) for (wall, _), v in getattr(env, "_wall_impulse", {}).items()
                            if wall == f"wall{i}"), 4) for i in range(4)]
    for i, load in enumerate(walls):
        if check_damage(env, st, f"pocket_wall_{i}_rolled", load, s["insert_rating_N"] + FORCE_ALLOWANCE_N, "median_N"):
            st.setdefault("jam_angle", ring)
    jammed = "jam_angle" in st
    if st["up"]:
        st["seated"]=False
    elif abs(ring-st["home"])<.12:
        st["seated"]=True
    lock_cap=3. if st.get("seated") else .085
    if jammed:
        spring, damping, angle, cap = 1.5, .008, st["jam_angle"], 3.
    elif st["up"]:
        spring, damping, angle, cap = 0., 35., 0., brake_torque(s)
    else:
        spring, damping, angle, cap = .38, .004, st["home"], lock_cap
    command("Adjust","angular","stiffness",spring)
    command("Adjust","angular","damping",damping)
    command("Adjust","angular","targetPosition",angle)
    command("Adjust","angular","maxForce",cap)
    env._tab_wall=not st["up"] and tab<.005
    command("ThreadTravel","linear","targetPosition",.0000213-LEAD*ring/360)
    travel=float(env.part_state("sleeve")["pos"][2])-Z
    # Both jaws' axial normal impulses reach the same thrust washer. The
    # guard bypasses the pack. A flattened washer shortens the spring stack.
    thrust = round(float(max(0., -30 * getattr(env, "_drum_impulse_z", 0.))), 4)
    washer_set = check_damage(env, st, "thrust_washer_set", thrust, THRUST_LIMIT_N + FORCE_ALLOWANCE_N, "median_N")
    lost_height = .00045 if washer_set else 0.
    cap=max(0.,s["preload_m"]+travel-lost_height)*PACK_K*PACK_R*s["mu"]
    command("Pack","angular","maxForce",cap)
    torque=5*math.radians(shaft)
    indicated=5*math.radians(yaw(env.part_state("pointer")["quat_wxyz"]))/8
    depression=Z-env.part_state("peg")["pos"][2]
    # The return pawl changes track once per completed trip. The follower
    # stays on the same shoulder while the red spindle falls or the hand holds.
    if depression < .0001:
        st.pop("caught_gap", None)
        if st.pop("armed", False) and not st.get("reset_fork_set"):
            st["peak"]=max(0.,indicated)
            st["resets"]+=1
            st["deep_track"] = not st["deep_track"]
            env.event("drag_reset",torque_Nm=round(torque,4))
    deep = st.setdefault("deep_track", s["deep_track_first"])
    blade = math.radians(yaw(env.part_state("needle")["quat_wxyz"]))
    gap = st.get("caught_gap", (.0047 if deep else .0014) + .00055 * math.cos(s["cam_phase_rad"] + 2*blade))
    down = depression >= gap
    if down:
        st["caught_gap"] = gap
    peg_load = hand_push(env,"peg")
    overtravel = round(1000*max(0., depression-gap), 5) if peg_load>.005 else 0.
    rating = s["fork_rating_mm"]
    # Yellow follows mechanical pickup. At the white witness line the spring
    # arms the return pawl, leaving a further elastic reserve before set.
    flag = st.get("fork_flag", "dark")
    if "caught_gap" in st and not st.get("armed"):
        flag = "yellow"
        if overtravel >= FORK_ARM_FRACTION * rating:
            flag = "white"
            st["armed"] = True
            env.event("fork_warning", travel_mm=overtravel)
    elif "caught_gap" not in st and (depression>.00025 or flag=="yellow"):
        flag = "dark"
    if flag != st.get("fork_flag", "dark"):
        for path, colour in [(FORK_PICKUP,"yellow"), (FORK_WHITE,"white")]:
            face = UsdGeom.Imageable(env.stage.GetPrimAtPath(path))
            if flag == colour:
                face.MakeVisible()
            else:
                face.MakeInvisible()
    st["fork_flag"] = flag
    fork_bent=check_damage(env,st,"reset_fork_set",overtravel,rating + TRAVEL_ALLOWANCE_MM, "median_mm")
    engaged=down and not fork_bent
    stiffness=5900. if engaged else 900.
    target=(900.*.00055-5000.*gap)/stiffness if engaged else .00055
    # Seating the pawl brings its preloaded return spring onto the fork.
    # It stays engaged over the same shoulder during unloading.
    if engaged and st.get("armed"):
        target += PAWL_RETURN_N / stiffness
    command("ResetSlide","linear","stiffness",stiffness)
    command("ResetSlide","linear","targetPosition",target)
    st["peak"]=max(st["peak"],indicated)
    command("Pointer","angular","targetPosition",shaft*8)
    command("Needle","angular","targetPosition",8*math.degrees(st["peak"]/5))
    lip = np.zeros(8)
    for (dog, _), impulse in getattr(env, "_lip_impulse", {}).items():
        lip[dog] += 30 * abs(impulse)
    lip = lip.round(4)
    # The lamp responds before the damaging dwell, and stays visible between requests.
    lit = warning_lamp(env, st, "lip_warning", LIP_LAMP, float(max(lip)), LIP_WARNING_N, dog=int(lip.argmax()))
    history = st.setdefault("lip_window", [])
    history.append(lip)
    del history[:-3]
    if not st.get("chipped") and len(history) == 3:
        median = np.median(history, axis=0)
        crossed = np.flatnonzero(median > LIP_LIMIT_N + FORCE_ALLOWANCE_N)
        if len(crossed):
            dog = int(crossed[0])
            env.event("dog_lip_overload", dog=dog, median_N=float(median[dog]))
            st["chipped"] = True
    side=sum(np.linalg.norm(v) for v in getattr(env,"_side_impulse",{}).values())*30
    if env._tab_wall:
        # The notch reaction acts tangentially at the tongue, even during a push on the ring.
        rate=(ring-st.get("last_ring",ring))*30
        reaction=min(lock_cap,abs(.38*(st["home"]-ring)-.004*rate))/.0224
        side+=reaction
    st["last_ring"]=ring
    side = round(float(side), 4)
    tab_lit = warning_lamp(env, st, "tab_side_warning", TAB_LAMP, side, TAB_SIDE_WARNING_N)
    pocket_lit = warning_lamp(env, st, "pocket_warning", POCKET_LAMP, max(walls),
                              LINER_WARNING_FRACTION*s["insert_rating_N"], wall=walls.index(max(walls)))
    st["lamp_reset"] = st["resets"]
    check_damage(env, st, "tab_side_overload", side, TAB_SIDE_LIMIT_N + FORCE_ALLOWANCE_N, "median_N")
    env._wall_impulse = {}
    env._drum_impulse_z = 0.
    env._lip_impulse={}
    env._side_impulse={}
    env._hand_impulse={}
    return {"shaft_deg":round(shaft,5),"relative_deg":round(drum-shaft,5),"ring_deg":round(ring,4),
            "torque_Nm":round(torque,5),"indicated_Nm":round(indicated,5),"peak_Nm":round(st["peak"],5),"tab_lift_mm":round(tab*1000,3),
            "locked":bool(not st["up"] and tab<=.0011 and abs(ring-st["home"])<=.55),
            "released":bool(st["up"] and tab>=upper-.0014),"resets":st["resets"],"peg_down":"caught_gap" in st,
            "drum_thrust_N":thrust,"thrust_washer_set":washer_set,"reset_gap_mm":round(gap*1000,5),
            "keeper_overtravel_mm":keeper_extra,"keeper_stripped":stripped,"tab_lift_N":round(lift,5),
            "pocket_wall_N":walls, "pocket_warning":pocket_lit, "fork_flag":flag,
            "ring_jammed":jammed,
            "ear_N":ear_load,"ear_folded":ear_bent,"fork_overtravel_mm":overtravel,"reset_fork_set":fork_bent,
            "lip_N":lip.tolist(),"lip_warning":lit,"tab_side_N":side,"tab_side_warning":tab_lit}

def privileged_observation(env):
    s=env.spec
    row=env.trace[-1] if env.trace else {}
    return {"objects":{n:{"pos":env.part_state(n)["pos"],"quat_wxyz":env.part_state(n)["quat_wxyz"]} for n in PARTS},
            "fixtures":{"axis_xy":s["axis_xy"],"ring_xy":s["ring_xy"],"tab_xy":s["tab_xy"],"peg_xy":s["peg_xy"],
                        "datum_z":Z,"guard_top_z":Z+.021,"window_radii":[.021,.029],"window_half_angle_deg":32.5,
                        "dog_datum_deg":s["dog_phase_deg"],"deep_flank_z":[Z-.012,Z+.001],
                        "ring_pocket_radius":.0186,"notch_pitch_deg":PITCH,"ring_face_offset_z":.008,
                        "tab_ear_offset":[.004,0,.018],"peg_top_offset_z":.013,
                        "dial":{k:row.get(k,0.) for k in ["torque_Nm","peak_Nm","relative_deg","ring_deg","tab_lift_mm","resets","locked","released","pocket_warning","fork_flag"]}}}

def pip_focus(env):
    return env.focus if env.focus is not None else [*env.spec["axis_xy"],Z]

def CAMERAS(spec):
    gx,gy = spec["gauge_xy"]
    return {"overview":MAIN_CAM,"clutch":((.45,-.030,1.115),(.45,-.015,Z),52.),
            "adjuster":((.52,.08,1.12),(.45,.11,Z),43.),
            "dial":((gx-.022,gy,Z+.105),(gx,gy,Z+.015),17.)}
