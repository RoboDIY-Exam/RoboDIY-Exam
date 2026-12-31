"""Four-way harness connector on an open ESD repair stand."""
import math
import numpy as np
from pxr import Gf, PhysicsSchemaTools, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "replace-the-weak-terminal"
TITLE = "Replace the weak terminal"
GOAL = "Diagnose and replace the weak contact in the four-way harness connector."
LEVEL = "hard"
ROOT = S.ROOT
BT = 0.80
BIMANUAL = True
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
Q0_LEFT = list(Q0)
TOOL_NAMES = {"T00": "stock fingers"}
IK_SMOOTH = FAST_CONTACTS = FRICTION_ANCHORS = True
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
MAIN_CAM = ((1.18, -.67, 1.55), (.412, .00, .944), 31.)
PIP_OFF = (.068, -.090, .066)
PIP_FOCAL = 42.
INTRO_LINE = "Four identical contacts. One loses spring pressure under draw."
FOOTER = "Declared leaf springs, guide slide, retention lances and two-position lock."
TERMS = tuple("contact" + str(i+1) for i in range(4)) + ("spare",)
PARTS = {k: ROOT + "/Parts/" + k for k in TERMS + ("blade", "lock")}
SEALABLE = dict.fromkeys(PARTS, False)
MECH = ROOT + "/Mechanism/"
DECLARED_JOINTS = (
    [MECH+'BladeGuide', MECH+'SecondaryLock']
    + [MECH+'Lance_'+key for key in TERMS]
    + [MECH+'Leaf_'+key+side for key in TERMS for side in ('M','P')]
    + [MECH+'Seat_'+key for key in TERMS[:4]]
    + [MECH+'SpareSeat'+str(i) for i in range(4)]
)
PITCH = .015
HOME_DEPTH = .012
BLADE_REACH = .035
TAIL = .035
TRAVEL = .009
LANCE_K = 4200.
LANCE_SET_MM = .75
EYE_TEAR_N = 5.
BARREL_CRUSH_N = 9.
STOP_YIELD_N = 2.5
# Allow for settling and measurement resolution at the published limits.
TRAVEL_ALLOWANCE_MM = .02
LOAD_ALLOWANCE_N = .05
HOME_MM = .5
HOME_M = (HOME_MM + TRAVEL_ALLOWANCE_MM) / 1000
ENTRY_SIDE_M = (1. + TRAVEL_ALLOWANCE_MM) / 1000
ENTRY_HEIGHT_M = (1.5 + TRAVEL_ALLOWANCE_MM) / 1000

def make_spec(seed, variant=None):
    rng = np.random.default_rng(46300 + int(seed))
    x, y = np.round(rng.uniform([.435,-.009],[.459,.009]),5)
    z = BT + .077
    face = [float(x),float(y),z]
    seats = [[round(x + (i-1.5)*PITCH,6),float(y),z] for i in range(4)]
    weak = int(rng.integers(4))
    force = rng.uniform(5.85,6.05,5)
    force[weak] = rng.uniform(1.55,1.70)
    spare = [round(x + rng.uniform(.080,.094),5), round(y + rng.uniform(.070,.084),5),z]
    scrap = [round(x - rng.uniform(.085,.10),5), round(y+.095,5),BT+.004]
    lance_height = float(rng.choice([.0076, .0083, .0090, .0097]))
    # The box contact is common to several insulation diameters. Each lead
    # can have a different formed insulation-support barrel, including the spare.
    widths = rng.choice([.0024, .0041, .0058], len(TERMS))
    stop_depths = rng.uniform(.0124, .0166, len(TERMS)).round(5)
    stations = [{"center_xy":[-.05, s*.92],"top_z":BT+.30,"opening":[.25,.15],"depth":.27} for s in (-1,1)]
    bases = [[0,s*.32,BT+.012] for s in (-1,1)]
    return {"task":TASK_ID, "seed":int(seed), "units":"m", "worktop_z":BT, "clear_top_z":z+.03,
            "robot_base":bases[0], "arms":{"right":{"base":bases[0],"station_key":"station"},
            "left":{"base":bases[1],"station_key":"station_left"}}, "station":stations[0],"station_left":stations[1],
            "face":face, "seats":seats,"spare":spare,"scrap":scrap, "blade_start":[x,y-.044,z],
            "lock_home":[x+.040,y+.004,z+.013], "weak":weak, "preload_N":force.round(4).tolist(),
            "lance_height":lance_height, "barrel_widths":widths.tolist(),
            "stop_depths":stop_depths.tolist(),
            "hidden":["weak","preload_N","lance_height","barrel_widths","stop_depths"]}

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
    top = A.mat("BenchSteelTop", (.09, .17, .17), .82, .10)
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

def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))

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


def solid(A, path, center, size, visual, surface, bevel=.00024):
    A.box(path, center, size, visual, bevel)
    A.collider_box(path + "Col", center, size, surface, .00010)


def body(A, path, pos, mass, inertia=1e-5):
    b = S.rigid(A, path, pos, 0., mass)
    UsdPhysics.MassAPI(b).CreateDiagonalInertiaAttr(Gf.Vec3f(inertia,inertia,inertia))
    return b


def slide(A, name, part, anchor, axes, parent=None, enabled=True):
    """D6 joint in bench axes. An absent limit locks the axis."""
    j = UsdPhysics.Joint.Define(A.stage, MECH + name)
    if parent:
        j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([part])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float,anchor)))
    j.CreateLocalPos1Attr(Gf.Vec3f(0,0,0))
    for axis in ('transX','transY','transZ','rotX','rotY','rotZ'):
        lo, hi = axes.get(axis,(1.,-1.))
        lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(),axis)
        lim.CreateLowAttr(float(lo))
        lim.CreateHighAttr(float(hi))
    j.CreateCollisionEnabledAttr(False)
    j.CreateJointEnabledAttr(enabled)
    return j


def spring(j, axis, target, stiffness, damping, cap=1000.):
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), axis)
    d.CreateTypeAttr("force")
    d.CreateTargetPositionAttr(float(target))
    d.CreateStiffnessAttr(float(stiffness))
    d.CreateDampingAttr(float(damping))
    d.CreateMaxForceAttr(float(cap))


def terminal(A, spec, idx, pos, tin, steel):
    key = TERMS[idx]
    p = PARTS[key]
    body(A,p,pos,.029)
    # A rolled box with a rear connecting web and a crimp barrel with two collars.
    for sign in (-1,1):
        side = 'P' if sign==1 else 'M'
        solid(A,p+'/Wall'+side,(sign*.0035,.009,0),(.0007,.018,.0092),tin,steel)
        solid(A,p+'/Fold'+side,(0,.009,sign*.00465),(.0077,.018,.00065),tin,steel)
    solid(A,p+'/Web',(0,.0184,0),(.0076,.001,.0092),tin,steel)
    # A bent-up tang in the floor of the box stops the tip of the service blade.
    # The folded tang lies flat inside the floor, clear of the blade.
    stop = p+'/BladeStop'
    y = spec['stop_depths'][idx] + .0001
    solid(A,stop,(0,y,-.00225),(.0034,.0002,.0043),tin,steel,.00005)
    flat = p+'/FoldedStop'
    # Deep stops crumple against the rear web as they fold.
    length = min(.0043, .01785 - y)
    solid(A,flat,(0,y+length/2,-.00424),(.0034,length,.0002),tin,steel,.00005)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(flat)).MakeInvisible()
    UsdPhysics.CollisionAPI(A.stage.GetPrimAtPath(flat+'Col')).GetCollisionEnabledAttr().Set(False)
    solid(A,p+'/Lead',(0,.0235,0),(.003,.010,.003),tin,steel)
    solid(A,p+'/Crimp',(0,TAIL,0),(spec['barrel_widths'][idx],.014,.0046),tin,steel)
    # Prepare the yielded shape before physics starts so that switching
    # surfaces leaves the running articulation and its tensor views intact.
    buckled = p+'/BuckledCrimp'
    solid(A,buckled,(0,TAIL,0),(.72*spec['barrel_widths'][idx],.014,.0046),tin,steel)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(buckled)).MakeInvisible()
    UsdPhysics.CollisionAPI(A.stage.GetPrimAtPath(buckled+'Col')).GetCollisionEnabledAttr().Set(False)
    for i, y in enumerate([TAIL-.0065, TAIL+.0065]):
        solid(A,p+'/Collar'+str(i),(0,y,0),(.0070,.002,.0060),tin,steel)
    # The struck tongue flexes about its root. The small translation models
    # the vertical compliance at the accessible pad on its free end.
    pad = ROOT+'/Lances/'+key
    anchor = np.array([0., .003, spec['lance_height']-.0017])
    body(A,pad,np.asarray(pos)+anchor,.001,inertia=3e-9)
    solid(A,pad+'/Lance',(0,0,0),(.0026,.004,.0034),tin,steel)
    j = slide(A,'Lance_'+key,pad,anchor,{'transZ':(-.00135,0.)},p)
    spring(j,'transZ',0.,LANCE_K,1.5)
    # Opposed sliding contacts travel with the stamped box. The two flat faces
    # have a shallow entry taper and bear on the blade's .8 mm thickness.
    leaf_mat = A.pmat("mating_tin",.40,.40,combine="min")
    k = 380.
    for sign in (-1,1):
        side = 'P' if sign==1 else 'M'
        off = np.array([sign*.00075,.0065,0.])
        path = ROOT+'/Leaves/'+key+side
        body(A,path,np.asarray(pos)+off,.004)
        prof = [(.00065,-.0045),(.00065,.0045),(-.00065,.0045),(-.00065,-.0025),(.00016,-.0045)]
        points = [[sign*a,b,c] for a,b in prof for c in (-.00265,.00265)]
        h = A.hull(path+'/Leaf',points,tin)
        A.make_collider(h,leaf_mat,.00008)
        j = slide(A,'Leaf_'+key+side,path,off,{'transX':(0.,.0018) if sign>0 else (-.0018,0.)},p)
        spring(j,'transX',-sign*spec['preload_N'][idx]/k,k,2.)
    if idx < 4:
        seat_joint(A,'Seat_'+key,p,pos)
    else:
        for i, seat in enumerate(spec['seats']):
            seat_joint(A,'SpareSeat'+str(i),p,seat,enabled=False)


def add_task(A, spec):
    x,y,z = spec['face']
    tin = A.mat('Tin',(.68,.72,.72),.29,.75)
    dark = A.mat('ConnectorNylon',(.14,.20,.24),.43)
    blue = A.mat('StandBlue',(.11,.35,.53),.48,.35)
    amber = A.mat('ServiceOrange',(.92,.33,.045),.40)
    white = A.mat('Mark',(.94,.92,.77),.50)
    s = A.pmat('side_guide',.12,.10,combine='min')
    metal = A.pmat('tin',.45,.40)
    P = ROOT+'/Fixture'
    A.xform(P,(x,y,z))
    solid(A,P+'/Stand',(0,.008,-.041),(.121,.064,.066),blue,s,.002)
    solid(A,P+'/Foot',(0,.008,-.0755),(.129,.074,.003),blue,s,.0007)
    solid(A,P+'/ShellFloor',(0,.009,-.0069),(.068,.022,.0028),dark,s)
    for i, seat in enumerate(spec['seats']):
        a = seat[0]-x
        for sign in (-1,1):
            tag = str(i)+('P' if sign==1 else 'M')
            solid(A,P+'/Side'+tag,(a+sign*.0057,.009,0),(.0018,.022,.012),dark,s)
            solid(A,P+'/Slit'+tag,(a+sign*.0034,.001,.0089),(.0035,.007,.0064),dark,s)
        solid(A,P+'/Bridge'+str(i),(a,.008,.0109),(.012,.002,.0020),dark,s)
        A.box(P+'/Mark'+str(i),(a+.0034,-.0026,.0112),(.003,.0004,.0008),white,.0001)
    for i in range(5):
        solid(A,P+'/Comb'+str(i),((i-2)*PITCH,TAIL,.002),(.003,.018,.021),blue,s)
    for idx,pos in enumerate(spec['seats']+[spec['spare']]):
        terminal(A,spec,idx,pos,tin,metal)
    # Spare nest supports the full length with its keyed lance up.
    sx,sy,sz = spec['spare']
    solid(A,ROOT+'/Nest/Base',(sx,sy+.018,(BT+sz-.005)/2),(.018,.052,sz-.005-BT),blue,s,.001)
    solid(A,ROOT+'/Nest/TailSupport',(sx,sy+TAIL+.0065,sz-.004),(.007,.002,.002),blue,s)
    for sign in (-1,1):
        solid(A,ROOT+'/Nest/Rail'+('P' if sign>0 else 'M'),(sx+sign*.0057,sy+.009,sz-.002),(.002,.021,.006),blue,s)
    sx,sy,sz = spec['scrap']
    pp = ROOT+'/Scrap'
    A.xform(pp,(sx,sy,BT))
    red = A.mat('ScrapRed',(.56,.12,.075),.6)
    solid(A,pp+'/Floor',(0,0,.002),(.100,.092,.004),red,s)
    for i,sign in enumerate((-1,1)):
        solid(A,pp+'/Side'+str(i),(sign*.049,0,.008),(.002,.092,.016),red,s)
        solid(A,pp+'/End'+str(i),(0,sign*.045,.008),(.096,.002,.016),red,s)

    # The blade's cross slide is supported in the repair stand, at mating height.
    pos = spec['blade_start']
    p = PARTS['blade']
    body(A,p,pos,.090)
    j = slide(A,'BladeGuide',p,pos,{'transX':(-.042,.042),'transY':(-.038,.037)})
    # Cross ways are damped against lateral chatter while the leaves ride
    # over the lead-in. The measurement is along the lightly damped Y ways.
    spring(j,'transX',0.,0.,45.)
    spring(j,'transY',0.,0.,2.)
    solid(A,p+'/Sled',(0,0,-.006),(.012,.018,.003),blue,s)
    for sign in (-1,1):
        side = 'P' if sign==1 else 'M'
        solid(A,p+'/GripEnd'+side,(0,sign*.0055,-.0005),(.012,.003,.0085),blue,s)
        solid(A,p+'/GripSide'+side,(sign*.005,0,-.0005),(.002,.008,.0085),blue,s)
    solid(A,p+'/Tang',(0,.008,0),(.002,.004,.0063),tin,metal)
    # Radiused service tips are approximated by a shallow symmetric chamfer.
    profile = [(-.00040,.009),(.00040,.009),(.00040,BLADE_REACH-.0018),
               (.00008,BLADE_REACH),(-.00008,BLADE_REACH),(-.00040,BLADE_REACH-.0018)]
    blade = A.hull(p+'/Blade',[[u,v,w] for u,v in profile for w in (-.00315,.00315)],tin)
    A.make_collider(blade,A.pmat('test_blade',.4,.4),.00008)
    for i,d in enumerate((.008,.011,.012)):
        A.box(p+'/Witness'+str(i),(.00041,BLADE_REACH-d,0),(.00003,.00024,.0063),amber,.00001)
    solid(A,P+'/SlideBed',(0,-.043,-.0115),(.102,.092,.006),blue,s)
    for sign in (-1,1):
        solid(A,P+'/Rail'+('P' if sign>0 else 'M'),(sign*.051,-.043,-.003),(.004,.094,.016),blue,s)
    # Slotted keeper over the carriage. The transverse indexing lane joins
    # four longitudinal strokes; only the square drive well is accessible.
    for i in range(5):
        solid(A,P+'/Keeper'+str(i),((i-2)*PITCH,-.0245,.0055),
              (.0030,.027,.0016),blue,s)
    solid(A,P+'/KeeperBack',(0,-.067,.0055),(.102,.034,.0016),blue,s)
    for sign in (-1,1):
        solid(A,P+'/KeeperCheek'+('P' if sign>0 else 'M'),(sign*.042,-.0245,.0055),
              (.018,.027,.0016),blue,s)
    solid(A,P+'/KeeperSpine',(0,-.010,.0055),(.103,.003,.0016),blue,s)
    for i,dx in enumerate((-.050,.050)):
        A.prism(P+'/KeeperScrew'+str(i),(dx,-.010,.0065),.0014,.0006,tin,12)
    # Orange common lock. The recessed eye accepts a hook from above.
    lp = PARTS['lock']
    pos = spec['lock_home']
    body(A,lp,pos,.04)
    solid(A,lp+'/Bar',(-.036,.009,.001),(.071,.003,.003),amber,s)
    for sign in (-1,1):
        side = 'P' if sign>0 else 'M'
        solid(A,lp+'/Tab'+side,(sign*.0042,0,0),(.0024,.0068,.006),amber,s)
        # Two notched ligaments carry the bearing wall of the molded eye.
        for end,tag in ((-1,'Rear'),(1,'Front')):
            solid(A,lp+'/Tab'+side+tag,(sign*.00325,end*.00455,0),
                  (.00060,.0024,.0015),amber,s,.00008)
        solid(A,lp+'/Edge'+side,(0,sign*.0055,0),(.006,.002,.006),amber,s)
    solid(A,lp+'/EyeFoot',(-.001,.007,0),(.002,.0025,.003),amber,s)
    j = slide(A,'SecondaryLock',lp,pos,{'transX':(0.,TRAVEL)})
    spring(j,'transX',0.,600.,6.)
    return {'fixture':P, 'terminals':list(TERMS)}


def post_build(H,spec):
    from robodiy_sim import bimanual
    return bimanual.add_second_arm(H,spec,None)


def name_of(path):
    if any('/Fixture/'+tag in path for tag in ('SlideBed','Rail','Keeper')): return 'guide_bed'
    if '/Lances/' in path: return path.split('/Lances/')[1].split('/')[0]
    if '/Leaves/' in path: return path.split('/Leaves/')[1].split('/')[0]
    for k in ('Fixture','Bench','Nest','Scrap'):
        if '/'+k+'/' in path: return k.lower()
    return None


def CAMERAS(spec):
    return {'overview':MAIN_CAM,
            'mouths':((.489,-.125,.941),(.449,0,.879),40.),
            'comb':((.514,.158,.991),(.449,.029,.880),38.),
            'top':((.449,-.005,1.136),(.449,0,.875),29.)}


def privileged_observation(env):
    sp = env.spec
    objects = {k: {a:v for a,v in env.part_state(k).items() if a in ('pos','quat_wxyz')} for k in PARTS}
    for key in TERMS:
        objects[key].update(size_m=[.0077,.0425,.0147],
                            note="Maximum family envelope. Origin on the mating axis at the box mouth. Local +y runs toward its crimp.")
    objects['blade'].update(blade_section_m=[.0008,.0063],
                            note="Origin at the carriage well centre, at blade-axis height.")
    objects['lock'].update(eye_opening_m=[.006,.0086], note="Origin at the centre of the lock eye.")
    return {'objects':objects, 'fixtures':{'seats':sp['seats'],'blade_tip_dy':BLADE_REACH,
            'witness_m':HOME_DEPTH,'measuring_depth_m':[.008,.011],'crimp_dy':TAIL,
            'crimp_waist_m':[None,.011,.0046],'lance_pad_xy_local':[0,.003],
            'lock_home':sp['lock_home'],'lock_travel':TRAVEL,'scrap':sp['scrap'],
            'blade_well_m':[.008,.008,.0085],'worktop_z':BT,'spare_nest':sp['spare'],'service_slit_m':.0033}}


SEAT_K = 24000.

def seat_joint(A,name,part,anchor,enabled=True):
    j = slide(A,name,part,anchor,{'transY':(-.00065,.00065)},enabled=enabled)
    spring(j,'transY',0.,SEAT_K,8.)


class DrawGauge:
    """A hold display for the force measured as fresh blade travel crosses the band."""
    def __init__(self):
        self.part = None
        self.reading = None
        self.count = 0
        self.segments = []

    def measure(self, part, depth, on_leaves, pull, flush_and_home, stop_touch):
        # Each engraved line is 0.24 mm wide. Its near edge counts as a touch.
        if not flush_and_home or self.part != part:
            self.part = None
        if stop_touch and depth >= 12. - .12 and on_leaves and flush_and_home:
            self.part = part
            self.frontier = 11.
            self.segments = []
            self.reading = None
        if self.part is None or depth >= self.frontier:
            return None
        end = max(8. + .12, depth)
        if not on_leaves:
            self.part = None
            return None
        self.segments.append((pull, self.frontier - end))
        self.frontier = end
        if end > 8. + .12:
            return None
        # Weight by distance: a pause, settling jitter or a repeated bit of travel
        # cannot outweigh a genuine pull through the rest of the measuring band.
        half = sum(mm for _, mm in self.segments) / 2
        for force, mm in sorted(self.segments):
            half -= mm
            if half <= 0:
                self.reading = round(float(force), 3)
                break
        self.part = None
        self.count += 1
        return self.reading


def mechanism_state(env):
    if not hasattr(env,'_connector'):
        from isaacsim.core.prims import SingleRigidPrim
        pads = []
        for key in TERMS:
            pad = SingleRigidPrim(prim_path=ROOT+'/Lances/'+key, name='lance_pad_'+key)
            pad.initialize()
            pads.append(pad)
        gauge = DrawGauge()
        st = {'open':False,'engaged':[True]*4,'released':[False]*4,
              'pads':pads, 'flattened':set(), 'torn':None, 'eye_imp':0., 'delicate':[],
              'loads':[], 'spread':set(), 'folded':set(), 'buckled':set(),
              'barrel_imp':{}, 'barrel_load':0., 'stop_imp':dict.fromkeys(TERMS,0.),
              'folded_stops':set(), 'depth_mm':None,
              'free':[False]*4,'spare_slot':None,'rear_entry':set(),
              'tab_imp':dict.fromkeys(TERMS,0.),'tail_touch':set(),
              'tail_imp':dict.fromkeys(TERMS,0.),'changes':[],
              'gauge':gauge, 'tail_load':0., 'colliders':{}}
        env._connector = st
        # Wire this stand's instruments to this episode's existing arm display
        # and force guard. Both robot modes use these same per-arm interfaces.
        arm_state = env.arm_state
        def instrumented_arm(name):
            reading = arm_state(name)
            reading['blade_depth_mm'] = st['depth_mm']
            reading['draw_ready'] = gauge.part is not None
            reading['draw_N'] = gauge.reading
            reading['draw_count'] = gauge.count
            reading['engaged_tail_N'] = st['tail_load']
            reading['barrel_squeeze_N'] = st['barrel_load']
            return reading
        env.arm_state = instrumented_arm
        guard = env._guard
        def guarded_move(limit):
            held, force = guard(limit)
            return held, lambda: max(force(), st['tail_load'])
        env._guard = guarded_move
    return env._connector


def on_contact_wants(a,b):
    return ((a in TERMS or b in TERMS or 'lock' in (a,b))
            and any(n.startswith(('robot:','tool:')) for n in (a,b))) or (
                a == 'blade' and b in TERMS or b == 'blade' and a in TERMS)


def on_contact(env,a,b,points,friction=()):
    st = mechanism_state(env)
    step = env.world.current_time_step_index
    if st.get('contact_step') == step:
        return
    st['contact_step'] = step
    # The task callback sorts body names and loses collider order. Read the
    # original report once per step when a hand contacts a terminal or eye.
    headers, data, anchors = env.sim_if.get_full_contact_report()
    cache = st['colliders']
    def identify(collider):
        if collider not in cache:
            path = str(PhysicsSchemaTools.intToSdfPath(collider))
            cache[collider] = (env.name_of(path), path.rsplit('/', 1)[-1])
        return cache[collider]
    barrel_frames = {}
    for h in headers:
        if not h.num_contact_data:
            continue
        (n0, shape0), (n1, shape1) = identify(h.collider0), identify(h.collider1)
        if not on_contact_wants(n0,n1):
            continue
        if 'blade' in (n0,n1):
            key, shape, sign = (n1, shape1, -1.) if n0 == 'blade' else (n0, shape0, 1.)
            if shape == 'BladeStopCol':
                # The carriage constrains blade travel to the bench axes.
                start = h.contact_data_offset
                st['stop_imp'][key] += sign * sum(float(data[j].impulse[1])
                                                   for j in range(start, start + h.num_contact_data))
            continue
        key, shape, sign = (n0, shape0, 1.) if n0 in PARTS else (n1, shape1, -1.)
        begin = h.contact_data_offset
        contacts = range(begin, begin + h.num_contact_data)
        if key == 'lock' and shape.startswith(('Tab','Edge')):
            begin = h.friction_anchors_offset
            normal = sum(float(data[j].impulse[0]) for j in contacts)
            shear = sum(float(anchors[j].impulse[0]) for j in range(begin, begin + h.num_friction_anchors_data))
            st['eye_imp'] += sign * (normal + shear)
        elif shape == 'LanceCol':
            st['tab_imp'][key] -= sign * sum(float(data[j].impulse[2]) for j in contacts)
        elif shape in ('CrimpCol','BuckledCrimpCol','Collar0Col','Collar1Col','LeadCol'):
            if shape in ('CrimpCol','BuckledCrimpCol'):
                if key not in barrel_frames:
                    origin, (w,x,y,z) = env.parts[key].get_world_pose()
                    across = np.array([1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)])
                    barrel_frames[key] = origin, across
                origin, across = barrel_frames[key]
                # Resolve the net normal impulse on each side of the waist
                # separately. Equal and opposite jaw loads cancel at the wrist.
                faces = st['barrel_imp'].setdefault(key, [0., 0.])
                for j in contacts:
                    point = np.asarray(data[j].position) - origin
                    plus = bool(point @ across >= 0.)
                    inward = -sign if plus else sign
                    faces[int(plus)] += inward * float(np.asarray(data[j].impulse) @ across)
            normal_y = sum(float(data[j].impulse[1]) for j in contacts)
            begin = h.friction_anchors_offset
            shear_y = sum(float(anchors[j].impulse[1]) for j in range(begin, begin + h.num_friction_anchors_data))
            st['tail_imp'][key] += sign * (normal_y + shear_y)
            if any(any(data[j].impulse[k] != 0. for k in range(3)) for j in contacts):
                st['tail_touch'].add(key)


def note(env,st,path,change,**measured):
    st['changes'].append({'t':round(float(env.world.current_time),4),'joint':MECH+path,'change':change,**measured})
    env.event('connector_detent',joint=path,label=change,**measured)


def retain(env,st,key,slot,path,engaged):
    prim = env.stage.GetPrimAtPath(MECH+path)
    limit = UsdPhysics.LimitAPI(prim,'transY')
    limit.GetHighAttr().Set(.00065 if engaged else .025)
    d = UsdPhysics.DriveAPI(prim,'transY')
    d.GetStiffnessAttr().Set(SEAT_K if engaged else 0.)
    d.GetDampingAttr().Set(8. if engaged else 1.)
    note(env,st,path,('lance engaged in ' if engaged else 'lance depressed in ')+key)


def yield_shape(env, key, original, yielded):
    for name, enabled in ((original, False), (yielded, True)):
        path = PARTS[key]+'/'+name
        prim = env.stage.GetPrimAtPath(path+'Col')
        UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Set(enabled)
        visual = UsdGeom.Imageable(env.stage.GetPrimAtPath(path))
        if enabled:
            visual.MakeVisible()
        else:
            visual.MakeInvisible()


def apply_overloads(env, st, side, tail, mouth, squeeze, stops):
    """Apply permanent damage from sustained loads on individual terminals."""
    st['loads'].append(([side if k == mouth else 0. for k in TERMS], tail.copy(), squeeze, stops))
    if len(st['loads']) > 3:
        st['loads'].pop(0)
    if len(st['loads']) < 3:
        return
    for i, key in enumerate(TERMS):
        # At 30 Hz, the median of three exceeds the limit if two samples do.
        if key not in st['folded_stops'] and sum(v[3][i] > STOP_YIELD_N + LOAD_ALLOWANCE_N for v in st['loads']) >= 2:
            st['folded_stops'].add(key)
            yield_shape(env,key,'BladeStop','FoldedStop')
            env.event('blade_stop_folded', part=key,
                      axial_N=round(float(np.median([v[3][i] for v in st['loads']])),3))
        if key not in st['buckled'] and sum(v[2][i] > BARREL_CRUSH_N + LOAD_ALLOWANCE_N for v in st['loads']) >= 2:
            st['buckled'].add(key)
            yield_shape(env,key,'Crimp','BuckledCrimp')
            env.event('crimp_buckled', part=key,
                      squeeze_N=round(float(np.median([v[2][i] for v in st['loads']])),3))
        if key not in st['spread'] and sum(v[0][i] > 6. + LOAD_ALLOWANCE_N for v in st['loads']) >= 2:
            st['spread'].add(key)
            for sign, suffix in ((-1,'M'),(1,'P')):
                path = 'Leaf_' + key + suffix
                drive = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH+path),'transX')
                drive.GetTargetPositionAttr().Set(sign*.0008)
                note(env,st,path,'socket mouth permanently spread')
        if key not in st['folded'] and sum(v[1][i] > 12. + LOAD_ALLOWANCE_N for v in st['loads']) >= 2:
            st['folded'].add(key)
            if i < 4:
                st['engaged'][i] = False
                st['released'][i] = True
                path = 'Seat_' + key
            elif st['spare_slot'] is not None:
                path = 'SpareSeat' + str(st['spare_slot'])
            else:
                continue
            prim = env.stage.GetPrimAtPath(MECH+path)
            UsdPhysics.LimitAPI(prim,'transY').GetHighAttr().Set(.025)
            UsdPhysics.DriveAPI(prim,'transY').GetStiffnessAttr().Set(0.)
            note(env,st,path,'stamped shoulder permanently folded',
                 rearward_N=round(float(np.median([v[1][i] for v in st['loads']])),3))


def delicate_loads(env, st, states, tab, lock_mm):
    # Use terminal-local height. Rigid translation or tilt leaves the spring
    # travel unchanged, including while carrying or dropping the terminal.
    stroke = []
    for key, pad in zip(TERMS, st['pads']):
        w,x,y,z = states[key]['quat_wxyz']
        up = np.array([2*(x*z+y*w), 2*(y*z-x*w), 1-2*(x*x+y*y)])
        offset = np.asarray(pad.get_world_pose()[0])-states[key]['pos']
        stroke.append(round(float((env.spec['lance_height']-.0017 - offset @ up)*1000),3))
    eye = round(30*st['eye_imp'],3)
    st['eye_imp'] = 0.
    # Load into each hard stop is independent of a load in the other direction.
    ends = [max(-eye,0.) if lock_mm <= .10 else 0.,
            max(eye,0.) if lock_mm >= 1000*TRAVEL-.10 else 0.]
    loaded = [d if f > .005 else 0. for d,f in zip(stroke,tab)]
    recent = st['delicate']
    recent.append((loaded,ends))
    if len(recent) > 3: recent.pop(0)
    if len(recent) == 3:
        for i,key in enumerate(TERMS):
            if key not in st['flattened'] and sum(row[0][i] > LANCE_SET_MM + TRAVEL_ALLOWANCE_MM for row in recent)>=2:
                st['flattened'].add(key)
                path = 'Lance_'+key
                drive = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH+path),'transZ')
                drive.GetTargetPositionAttr().Set(-.0011)
                note(env,st,path,'lance permanently set',travel_mm=float(np.median([r[0][i] for r in recent])))
        for j,edge in enumerate(('M','P')):
            if st['torn'] is None and sum(row[1][j] > EYE_TEAR_N + LOAD_ALLOWANCE_N for row in recent)>=2:
                st['torn'] = edge
                wall = PARTS['lock']+'/Tab'+edge
                UsdPhysics.CollisionAPI(env.stage.GetPrimAtPath(wall+'Col')).GetCollisionEnabledAttr().Set(False)
                UsdGeom.Imageable(env.stage.GetPrimAtPath(wall)).MakeInvisible()
                note(env,st,'SecondaryLock','lock eye torn at stop',edge=edge,
                     load_N=float(np.median([r[1][j] for r in recent])))
    return stroke,eye


def extra_state(env):
    sp = env.spec
    st = mechanism_state(env)
    states = {k:env.part_state(k) for k in PARTS}
    pos = {k:np.asarray(v['pos']) for k,v in states.items()}
    lock_mm = round(float(1000*(pos['lock'][0]-sp['lock_home'][0])),3)
    opened = lock_mm > 500*TRAVEL
    if opened != st['open']:
        st['open'] = bool(opened)
        d = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH+'SecondaryLock'),'transX')
        d.GetTargetPositionAttr().Set(TRAVEL if opened else 0.)
        note(env,st,'SecondaryLock','service detent' if opened else 'flush detent')
    tab = [max(0.,30*st['tab_imp'][k]) for k in TERMS]
    stroke, eye = delicate_loads(env,st,states,tab,lock_mm)
    tail = [0.]*5
    for i,k in enumerate(TERMS[:4]):
        dy = pos[k][1]-sp['seats'][i][1]
        if not st['free'][i]:
            if st['engaged'][i]:
                tail[i] = max(0.,30*st['tail_imp'][k])
            pressed = tab[i] >= 1. - LOAD_ALLOWANCE_N and stroke[i] >= .22 - TRAVEL_ALLOWANCE_MM
            if st['engaged'][i] and opened and (k in st['flattened'] or pressed):
                retain(env,st,k,i,'Seat_'+k,False)
                st['engaged'][i] = False
            elif not st['engaged'][i]:
                if dy > .0015: st['released'][i] = True
                if dy > .020:
                    UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH+'Seat_'+k)).GetJointEnabledAttr().Set(False)
                    st['free'][i] = True
                    note(env,st,'Seat_'+k,'terminal clear of guide')
                elif k not in st['folded'] and k not in st['flattened'] and (not st['released'][i] or dy < .00045) and (not opened or tab[i]<.7 or stroke[i]<.15):
                    retain(env,st,k,i,'Seat_'+k,True)
                    st['engaged'][i] = True
                    st['released'][i] = False
    if 'spare' in st['flattened'] and opened and st['spare_slot'] is not None:
        path = 'SpareSeat'+str(st['spare_slot'])
        UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH+path)).GetJointEnabledAttr().Set(False)
        st['spare_slot'] = None
        note(env,st,path,'set lance cannot retain replacement')
    prev_spare = st.get('previous_spare', pos['spare'])
    for i,seat in enumerate(sp['seats']):
        off = pos['spare'] - seat
        prev = prev_spare - seat
        # Intersect the approach segment with the rear edge of the seating
        # tolerance. There is no waypoint at which a moving part must pause.
        if not opened or not st['free'][i] or abs(off[1]) > HOME_M or abs(off[0]) > ENTRY_SIDE_M or abs(off[2]) > ENTRY_HEIGHT_M:
            st['rear_entry'].discard(i)
        elif prev[1] > HOME_MM / 1000 and off[1] < prev[1]:
            # A part may finish aligning anywhere in the allowance before
            # reaching the nominal entry plane.
            entry_y = max(off[1], HOME_MM / 1000)
            entry = prev + (off-prev)*((prev[1]-entry_y)/(prev[1]-off[1]))
            if abs(entry[0]) <= ENTRY_SIDE_M and abs(entry[2]) <= ENTRY_HEIGHT_M:
                st['rear_entry'].add(i)
        if st['spare_slot'] is None and 'spare' not in st['flattened'] and opened and i in st['rear_entry'] and st['free'][i]:
            quat = np.asarray(states['spare']['quat_wxyz'])
            angle = math.degrees(2*math.atan2(np.linalg.norm(quat[1:]), abs(quat[0])))
            if np.linalg.norm(off) <= HOME_M and angle <= 6. + .1:
                UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH+'SpareSeat'+str(i))).GetJointEnabledAttr().Set(True)
                st['spare_slot'] = i
                note(env,st,'SpareSeat'+str(i),'replacement shoulder clicked home')
        if st['spare_slot']==i:
            tail[-1] = max(0.,30*st['tail_imp']['spare'])
    st['previous_spare'] = pos['spare']
    tail = [round(float(v),3) for v in tail]
    st['tail_load'] = max(tail)
    st['tab_imp'] = dict.fromkeys(TERMS,0.)
    tail_touch = sorted(st['tail_touch'])
    st['tail_touch'].clear()
    st['tail_imp'] = dict.fromkeys(TERMS,0.)
    # The platform accumulates the normal impulse vector ON the first named
    # body, divided by dt, over eight physics steps. Opposed leaf normals cancel.
    mouth = np.zeros(3)
    carrier = np.zeros(3)
    engaged_leaves = []
    for pair,data in env.contact_tick.items():
        names = pair.split('|')
        if 'blade' not in names: continue
        k = names[1-names.index('blade')]
        v = np.asarray(data.get('net',[0.,0.,0.])) * ((1. if names[0]=='blade' else -1.)/8.)
        if k.startswith(('tool:','robot:')): carrier -= v
        elif k not in ('bench','nest','scrap','guide_bed'):
            mouth += v
            if k.endswith(('P','M')) and k[:-1] in TERMS and np.linalg.norm(v)>.005:
                engaged_leaves.append(k)
    side = round(float(np.linalg.norm(mouth[[0,2]])),3)
    i = min(range(4), key=lambda i: abs(pos['blade'][0] - sp['seats'][i][0]))
    part = 'spare' if st['spare_slot']==i else TERMS[i]
    squeeze = [round(30*sum(max(0., imp) for imp in st['barrel_imp'].get(key, ())),3) for key in TERMS]
    st['barrel_imp'].clear()
    st['barrel_load'] = max(squeeze)
    stops = [round(max(0.,30*st['stop_imp'][key]),3) for key in TERMS]
    st['stop_imp'] = dict.fromkeys(TERMS,0.)
    apply_overloads(env,st,side,tail,part,squeeze,stops)
    seat = sp['seats'][i]
    depth = round(float(1000*(pos['blade'][1]+BLADE_REACH-seat[1])),3)
    on_leaves = all(part+suffix in engaged_leaves for suffix in ('P','M'))
    st['depth_mm'] = round(depth,2)
    draw = st['gauge'].measure(part, depth, on_leaves, carrier[1],
                               abs(lock_mm) <= .5 + TRAVEL_ALLOWANCE_MM and np.linalg.norm(pos[part]-seat) <= HOME_M,
                               stops[TERMS.index(part)] > .005)
    return {'draw':None if draw is None else {'slot':i, 'part':part, 'N':draw},
            'other_vacuum':env.other('vacuum'), 'other_attached':env.other('attached'),
            'blade_mouth':part, 'spread':sorted(st['spread']), 'folded':sorted(st['folded']),
            'service_open':bool(opened),'lock_mm':lock_mm,'original_engaged':st['engaged'][:],
            'removed':st['free'][:],'spare_slot':st['spare_slot'],'lance_N':tab,
            'tail_touch':tail_touch,'tail_N':tail, 'lance_mm':stroke, 'eye_axial_N':eye,
            'set_lances':sorted(st['flattened']), 'torn_eye':st['torn'],
            'barrel_squeeze_N':squeeze, 'buckled_barrels':sorted(st['buckled']),
            'blade_side_N':side, 'blade_stop_N':stops, 'folded_stops':sorted(st['folded_stops']),
            'blade_pull_N':round(float(carrier[1]),3),'leaves':sorted(engaged_leaves)}


def audit_extra(env):
    return {'declared_joint_changes':mechanism_state(env)['changes']}
