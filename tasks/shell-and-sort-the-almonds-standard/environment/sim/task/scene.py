"""Twin-arm confectionery bench. Geometry helpers use millimetres in the cracker frame.
The guides represent spring clips riding on the two rails. They let go at the
rail ends. Only the shells are clipped. Both kernels are free throughout.
"""
import math
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "shell-and-sort-the-almonds"
TITLE = "Shell and sort almonds"
GOAL = "Recover two whole brown-skinned kernels and sort the shells for the confectioner."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = .800
Z = .913
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
Q0_LEFT = list(Q0)
BIMANUAL = IK_SMOOTH = FAST_CONTACTS = True
MAIN_CAM = ((1.28, -.66, 1.55), (.37, -.04, .92), 31.)
PIP_OFF = (.052, -.078, .088)
PIP_FOCAL = 42.
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
M = ROOT + "/Mechanism"
J = M + "/Guides/"
PARTS = {"wheel": M+"/Wheel/Rotor", "anvil": M+"/Anvil", "land": M+"/Land", "paddle": M+"/Paddle"}
for i in "12":
    for n in ("north", "south", "kernel"):
        PARTS[n+i] = ROOT + "/Almond" + i + "/" + n
SEALABLE = dict.fromkeys(PARTS, False)
DECLARED_JOINTS = [M+"/"]
SIDES = [("north", 1), ("south", -1)]
FEED = 114.
LOW = -6.
OPEN = 45.5
STOP = -22.
WHEEL = [0, -255, 12]
PADDLE = [94, -112, 15]


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    def rand(a,b):
        return round(float(rng.uniform(a,b)), 3)
    origin = [.431 + rand(-10,10)/1000, rand(-9,9)/1000, Z]
    lot = []
    for large in rng.permutation(2):
        w = rand(13,16) + large*8.
        l = rand(26,30) + large*10.
        a = int(rng.choice([-1,1]))
        lot.append(dict(w=float(w), l=float(l), x=float(STOP+l/2+.25),
                        bias=rand(-1.4,1.4), weak=a, crack=rand(35,55), peel=rand(.025,.040),
                        strong=rand(62,74)))
    drag = rand(.055,.085)
    for n in lot:
        # The inner lining can cling to either side of the seed coat.
        n["bound"] = int(rng.choice([-1,1]))
    for n in lot:
        # Residual curvature of the wood is independent of skin adhesion.
        n["set_mm"] = rand(-.60,.60)
    # The covered feed plunger bears on the cap through a crossed flexure.
    # The load line and the two bending rates vary independently of the lot.
    phi = rng.uniform(-math.pi,math.pi)
    radius = rand(7.2,9.5)
    pivot = [round(radius*math.cos(phi),3),round(min(radius,7.9)*math.sin(phi),3)]
    rates = [rand(1.65,2.85)*.001 for _ in range(2)]
    def station(s):
        return dict(center_xy=[-.05, s*.92], top_z=1.1, opening=[.25,.15], depth=.27)
    return dict(seed=int(seed), task=TASK_ID, units="m", worktop_z=BT,
                robot_base=[0.,-.32,.812], clear_top_z=1.00, origin=origin,
                arms={"right":dict(base=[0.,-.32,.812],station_key="station"),
                      "left":dict(base=[0.,.32,.812],station_key="station_left")},
                station=station(-1),station_left=station(1), nuts=lot, drag=drag,
                pivot=pivot, rates=rates,
                hidden=["pivot","rates","nuts[].set_mm","nuts[].bound","nuts[].weak","nuts[].crack","nuts[].strong","nuts[].peel","nuts[1] before feed","drag"])


def world(sp, mm):
    return (np.array(sp["origin"])+np.array(mm)*.001).tolist()


def mm(v):
    return np.array(v,dtype=float)*.001


def vec(v):
    return Gf.Vec3f(*map(float,v))


def box(A,p,c,sz,mat,pm=None,b=.5):
    A.box(p,mm(c),mm(sz),mat,b*.001)
    if pm is not None:
        A.collider_box(p+"Col",mm(c),mm(sz),pm,.00025)


def hull(A,p,pts,mat,pm):
    h = A.hull(p,mm(pts),mat)
    A.make_collider(h,pm,.00022)


def body(A,sp,n,c,mass,inertia):
    p = PARTS[n]
    r = S.rigid(A,p,world(sp,c),0.,mass)
    PhysxSchema.PhysxRigidBodyAPI(r).GetMaxDepenetrationVelocityAttr().Set(2.0)
    m = UsdPhysics.MassAPI(r)
    m.CreateDiagonalInertiaAttr(vec([inertia]*3))
    m.CreateCenterOfMassAttr(vec([0,0,0]))
    return p


def guide(A,name,part,place,drives,locked,other=None,anchor=(0,0,0)):
    j = UsdPhysics.Joint.Define(A.stage,J+name)
    if other:
        j.CreateBody0Rel().SetTargets([PARTS[other]])
    j.CreateBody1Rel().SetTargets([PARTS[part]])
    j.CreateLocalPos0Attr(vec(place))
    j.CreateLocalPos1Attr(vec(mm(anchor)))
    j.CreateLocalRot0Attr(Gf.Quatf(1,0,0,0))
    j.CreateLocalRot1Attr(Gf.Quatf(1,0,0,0))
    j.CreateCollisionEnabledAttr(True)
    j.CreateJointEnabledAttr(True)
    p = j.GetPrim()
    PhysxSchema.PhysxJointAPI.Apply(p)
    for ax in locked.split():
        a = UsdPhysics.LimitAPI.Apply(p,ax)
        a.CreateLowAttr(1.); a.CreateHighAttr(-1.)
    for ax,(k,d,t) in drives.items():
        a = UsdPhysics.DriveAPI.Apply(p,ax)
        a.CreateTypeAttr("force")
        a.CreateStiffnessAttr(float(k)); a.CreateDampingAttr(float(d))
        a.CreateTargetPositionAttr(float(t))
    return p


def almond(A,sp,i,n):
    l,r,x = n["l"],n["w"]/2,n["x"]
    h = .75*r+2.6
    y,z = (FEED,16.) if i=="2" else (n["bias"],LOW)
    skin = A.mat("Cinnamon",(.38,.108,.042),.58)
    pale = A.mat("Ivory",(.98,.81,.52),.72)
    shell = A.mat("Honey",(.72,.415,.166),.72)
    grain = A.mat("Grain",(.42,.205,.072),.71)
    pm = A.pmat("husk",.34,.26)
    # The thin curved wall yields locally under a point load. Keep the
    # flat end lands rigid along the path of the screw load.
    wood = A.pmat("wood",.34,.26)
    surface = PhysxSchema.PhysxMaterialAPI(wood.GetPrim())
    surface.CreateCompliantContactStiffnessAttr(35000.)
    surface.CreateCompliantContactDampingAttr(12.)
    # Truncated oval, flat end bearing surfaces inside the two lands.
    p = body(A,sp,"kernel"+i,[x,y,z-1],.002 if r<9 else .0035,4.e-7)
    kr,kh = r-(2.85 if r<9 else 3.35),h-3.55
    kl = l/2-2.53
    pts = [[u*kl,kr*s*math.cos(a),kh*s*math.sin(a)] for u,s in
           [(-1,.58),(-.67,.91),(-.2,1),(.25,.99),(.72,.82),(1,.51)]
           for a in np.arange(12)*math.pi/6]
    hull(A,p+"/Seed",pts,skin,A.pmat("skin",.27,.21))
    for base,s in SIDES:
        name = base+i
        p = body(A,sp,name,[x,y,z],.014 if r<9 else .017,4.5e-6)
        # A tool edge can straddle the meeting edges of two convex sectors.
        # Bound solver corrections there, before impulses reach the arm.
        rb = PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(p))
        # A free half can fall farther than the wall thickness in one
        # step. Detect the collision before two thin shells interlock.
        rb.CreateEnableSpeculativeCCDAttr(True)
        rb.GetMaxDepenetrationVelocityAttr().Set(.5)
        rb.CreateMaxContactImpulseAttr(60./240.)  # per point, per physics step
        # Convex sectors around the kernel, with a pale edge along the split.
        # Split longitudinally as well, so the convex inner chord at the
        # taper cannot intrude into the larger cavity under the shoulders.
        profile = [[(-1,.665),(-.84,.84),(-.62,.95)],
                   [(-.62,.95),(-.28,1),(.26,1),(.62,.932)],
                   [(.62,.932),(.81,.78),(1,.555)]]
        for k in range(8):
            for j,stations in enumerate(profile):
                pts = []
                for u,f in stations:
                    for a in [k*math.pi/8,(k+1)*math.pi/8]:
                        for d in (0,1.32):
                            pts.append([u*(l/2-.25),s*(.32+(r-.32-d)*f*math.sin(a)),(h-d)*f*math.cos(a)])
                hull(A,p+f"/Arc{k}_{j}",pts,shell,wood)
        # Blunt end caps with space between the nose ribs for the yielding land.
        for a in (-1,1):
            inset = .32 if a<0 else 2.1
            outer = (.65 if a<0 else .555)*r
            box(A,p+("/Stem" if a<0 else "/Nose"),[a*(l/2-.8),s*(inset+outer)/2,0],
                [1.6,outer-inset,1.0*h],shell,pm)
        box(A,p+"/Edge",[0,s*.55,h-.2],[l*.68,.5,.35],pale)
        for k in range(11):
            a = .25+k*.21
            # Short, staggered pits along the grain.
            for j in range(4):
                u = -.48+j*.29+.09*math.sin(k*7+j*4)
                f = 1.-max(0,abs(u)-.26)*.16
                box(A,p+f"/Pore{k}_{j}",[u*l/2,s*(.32+(r-.32)*f*math.sin(a)),h*f*math.cos(a)],
                    [1.25+.46*math.cos(k*2+j),.27,.31],grain,b=.12)
        # A guided cradle shoe and the husk it supports share one body.
        springs = {"transX":(3600,7,0), "transY":(290,3,y*.001), "transZ":(950,4,z*.001),
                   "rotZ":(.00035,.00004,0)}
        # The small nut has play across the cradle. The lips of the shoes
        # can rock until they climb the ramp and meet the upper detent.
        if r<9:
            springs["rotX"] = (.0018,.000045,n["bias"]*4)
        guide(A,name,name,world(sp,[x,0,0]),springs, "rotY" if r<9 else "rotX rotY")
    for sign,tag in [(-1,"stem"),(1,"nose")]:
        a = [sign*.41*l,0,0]
        lock = "transY transZ" if sign<0 else "transY"
        if r<9 and sign<0: lock += " rotX"
        guide(A,tag+i,"north"+i,mm(a),{},lock,"south"+i,a)


def wheel(A,sp,metal,accent,pm):
    # Fixed-base revolute with the saturated velocity drive of the recessed bolt.
    path = M+"/Wheel"
    root = A.xform(path).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(root)
    art = PhysxSchema.PhysxArticulationAPI.Apply(root)
    art.CreateSolverPositionIterationCountAttr(64)
    art.CreateSolverVelocityIterationCountAttr(4)
    pos = world(sp,WHEEL)
    b = A.xform(path+"/Base",pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(b)
    m = UsdPhysics.MassAPI.Apply(b)
    m.CreateMassAttr(.5); m.CreateDiagonalInertiaAttr(vec([1.e-4]*3))
    j = UsdPhysics.FixedJoint.Define(A.stage,path+"/Fix")
    j.CreateBody1Rel().SetTargets([path+"/Base"])
    j.CreateLocalPos0Attr(vec(pos))
    p = body(A,sp,"wheel",WHEEL,.15,.00012)
    j = UsdPhysics.RevoluteJoint.Define(A.stage,path+"/Thread")
    j.CreateBody0Rel().SetTargets([path+"/Base"])
    j.CreateBody1Rel().SetTargets([p]); j.CreateAxisAttr("Z")
    j.CreateLowerLimitAttr(-.3); j.CreateUpperLimitAttr(5300.)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(),"angular")
    d.CreateTypeAttr("force"); d.CreateDampingAttr(100.)
    d.CreateStiffnessAttr(0.); d.CreateTargetVelocityAttr(0.)
    d.CreateMaxForceAttr(sp["drag"])
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(720.)
    # Six radial index holes. Long radial relief allows a short chord at each stroke.
    for a,b,z0,z1,nm in [(0,36,-17,-13,"Floor"),(0,10,-13,0,"Hub")]:
        pts = [[b*math.cos(t),b*math.sin(t),z] for t in np.arange(36)*math.pi/18 for z in (z0,z1)]
        hull(A,p+"/"+nm,pts,metal,pm)
    S.ring_colliders(A,p+"/Rim",(0,0),.031,.036,-.013,0,pm,n=24,visual_mat=metal)
    for k in range(6):
        a = math.pi*k/3
        pts = []
        for x in (9,32):
            for u,v in [(x,5.1),(.5*x+4.417,.8660254*x-2.55)]:
                for z in (-13,0):
                    pts.append([u*math.cos(a)-v*math.sin(a),u*math.sin(a)+v*math.cos(a),z])
        hull(A,p+f"/Spoke{k}",pts,accent if k==0 else metal,pm)


def add_task(A,sp):
    p = ROOT+"/Cracker"
    A.xform(p,sp["origin"])
    brass = A.mat("SatinBrass",(.8,.47,.155),.32,.72)
    metal = A.mat("Stainless",(.68,.71,.73),.29,.84)
    enamel = A.mat("Juniper",(.045,.235,.206),.39,.19)
    cream = A.mat("Porcelain",(.97,.90,.72),.28)
    blue = A.mat("BlueWare",(.071,.32,.51),.3)
    red = A.mat("Coral",(.81,.125,.046),.34)
    pm = A.pmat("steel",.18,.14,"min")
    china = A.pmat("china",.58,.43)
    def solid(n,c,sz,m=enamel):
        box(A,p+"/"+n,c,sz,m,pm,1.5)
    # A central dish nested in a two-wing waste bowl.
    for nm,y,w,m in [("Serve",0,44,cream),("Near",-63,74,blue),("Far",63,74,blue)]:
        b = p+"/"+nm
        box(A,b+"/Base",[0,y,-109],[116,w+4,8],m,china,2.)
        for a,d in [(-1,"L"),(1,"R")]:
            box(A,b+"/End"+d,[56*a,y,-81],[4,w+4,50],m,china,1.5)
            box(A,b+"/Wall"+d,[0,y+a*(w/2+1),-81],[108,2,50],m,china,1.)
    solid("Block",[0,-255,-61],[100,96,104])
    solid("Bridge",[64,-110,-93],[10,248,32])
    solid("Column",[76,0,-55],[26,41,116])
    solid("Tail",[-73,0,-56],[21,36,114])
    solid("Bed",[-50,0,-4],[27,17,12],metal)
    solid("Stop",[-29.5,0,0],[15,15,10],brass)
    solid("Bar",[48,0,-9],[39,18,8],metal)
    solid("Scale",[41,12,-6],[34,6,1],metal)
    solid("Transmission",[59,-236,-93],[12,72,32])
    solid("Axle",[0,-255,-7.5],[12,12,3],brass)
    for k in range(24):
        box(A,p+f"/Mark{k}",[48.5-k,12,-5.25],[.35,3 if k%5 else 6,.3],red if k==2 else brass)
    # Short cheeks leave a central 7 mm access window at each shoulder.
    for a,t in [(-1,"A"),(1,"B")]:
        for side,d in SIDES:
            solid("Rail"+t+side,[-5+a*13,d*20,-19],[19,4,13],brass)
            solid("Beam"+t+side,[-5+a*13,d*20,-27],[19,4,4])
    # Brackets under the two rails and the throat of the covered magazine.
    for side,d in SIDES:
        solid("Bearer"+side,[-3,d*20,-30],[133,4,4],metal)
        solid("Post"+side,[-67,d*14,-17],[6,15,28])
        solid("Tie"+side,[60,d*13,-17],[6,16,28])
    solid("HopperTop",[0,103,34],[70,102,6])
    solid("HopperSill",[0,117,-2],[60,68,4],metal)
    solid("HopperBack",[0,152,-24],[70,6,125])
    for s,d in [("L",-1),("R",1)]:
        solid("Cheek"+s,[d*32,101,7],[6,98,54])
        solid("Leg"+s,[d*32,143,-62],[6,20,102])
    solid("FeedBase",[94,-112,-58],[43,40,110])
    wheel(A,sp,metal,red,pm)
    S.ring_colliders(A,p+"/Guard",(0,-.255),.038,.046,-.009,.016,pm,n=32,visual_mat=enamel)
    # Telescopic end shoe. The two cheeks carry the woody shell load.
    # The narrow middle land bottoms on the kernel if travel continues.
    for name,k in [("anvil",44000),("land",90000)]:
        q = body(A,sp,name,[OPEN+STOP,0,0],.105,.00004)
        guide(A,name,name,world(sp,[OPEN+STOP,0,0]),{"transX":(k,110,0)}, "transY transZ rotX rotY rotZ")
        if name=="anvil":
            for side,d in SIDES:
                box(A,q+"/"+side,[14,d*5,0],[28,6,9],brass,pm)
            box(A,q+"/Band",[24,0,6],[7,17,3],metal,pm)
            box(A,q+"/Index",[25,9,0],[1,5,2],red,pm)
        else:
            box(A,q+"/Plug",[18,0,-.5],[36,2.2,2.8],cream,pm)
    q = body(A,sp,"paddle",PADDLE,.045,.00001)
    box(A,q+"/Button",[0,0,-5],[26,21,10],red,pm)
    box(A,q+"/Stem",[0,0,-16],[10,10,14],metal)
    # Balance the moving mass on the plunger. Gravity alone must not
    # indicate its position. The visible stem is a concentric shroud.
    seat = [*sp["pivot"],0.]
    UsdPhysics.MassAPI(A.stage.GetPrimAtPath(q)).GetCenterOfMassAttr().Set(vec(mm([*sp["pivot"],-6.])))
    guide(A,"paddle","paddle",world(sp,np.add(PADDLE,seat)),
          {"transZ":(1400,12,0), "rotX":(sp["rates"][0],.000065,0),
           "rotY":(sp["rates"][1],.000065,0)}, "transX transY rotZ",anchor=seat)
    for i,n in zip("12",sp["nuts"]):
        almond(A,sp,i,n)
    # Optical overload telltale on the fixed brass face. Visual geometry only.
    lens = [-29.5,-2.,5.2]
    A.prism(p+"/LoadLens",mm(lens),.0037,.0004,A.mat("DarkGlass",(.06,.045,.025),.25))
    lamp = A.prism(p+"/LoadLamp",mm([-29.5,-2.,5.5]),.0032,.0003,
                   A.mat("AmberGlass",(.95,.48,.025),.24,0,emissive=(4.,1.5,.04)))
    UsdGeom.Imageable(lamp).MakeInvisible()
    return dict(PARTS)


def post_build(H,spec):
    from robodiy_sim import bimanual
    return bimanual.add_second_arm(H,spec,None)


def add_backdrop(A,spec):
    p = "/World/Patisserie"
    ivory = A.mat("Tile",(.91,.87,.76),.37)
    warm = A.mat("Maple",(.60,.35,.182),.52)
    glaze = A.mat("Glaze",(.16,.34,.34),.32)
    A.box(p+"/Floor",(0,0,-.01),(7,7,.02),warm)
    A.box(p+"/Wall",(-1.24,0,1.6),(.05,7,3.2),ivory)
    A.box(p+"/Side",(0,2,1.6),(7,.05,3.2),glaze)
    for i in range(3):
        z = .83+i*.39
        A.box(p+f"/Shelf{i}",(-1.05,0,z),(.36,3.5,.036),warm)
        for k in range(12):
            y = -1.55+k*.28
            A.prism(p+f"/Jar{i}_{k}",(-1.04,y,z+.116),.088,.20,glaze if k%3 else ivory,32)
            A.prism(p+f"/Lid{i}_{k}",(-1.04,y,z+.225),.089,.021,warm,32)
    return {"room":p}


def name_of(p):
    for label in ("Serve","Near","Far","Rail","Stop","Guard","Hopper"):
        if "/Cracker/"+label in p:
            return label
    if "/Cracker/" in p: return "cracker"
    if "/Bench/" in p: return "bench"
    return None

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


def add_bench(A, spec):
    """Maple counter with a lower shelf and two risers."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.71, .49, .29), .48, .06)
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
    return {"bench_xy":[x0,x1,y0,y1]}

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
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 2 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]



def CAMERAS(spec):
    return {"overview":MAIN_CAM,
            "seam":((.435,-.044,1.095),(.426,0,.91),59.),
            "wheel":((.433,-.283,1.19),(.431,-.255,.925),43.),
            "feed":((.72,-.16,1.21),(.47,-.03,.91),31.),
            "dishes":((.72,.128,.935),(.43,0,.84),38.)}


def pip_focus(env):
    return env.focus if env.focus is not None else env.spec["origin"]


def privileged_observation(env):
    sp = env.spec
    objs = {}
    for k in PARTS:
        if k.endswith("2") and not getattr(env,"_cracker",{}).get("fed"): continue
        a = env.part_state(k)
        o = {t:np.round(a[t],6).tolist() for t in ("pos","quat_wxyz")}
        if k.startswith(("north","south")):
            n = sp["nuts"][int(k[-1])-1]
            o["size_m"] = mm([n["l"],n["w"],.75*n["w"]+5.2]).tolist()
        objs[k] = o
    return {"objects":objs,"fixtures":{"origin":sp["origin"],"wheel_top":world(sp,WHEEL),
             "paddle_top":world(sp,PADDLE),"fixed_face":world(sp,[STOP,0,0]),
             "slot_pitch_deg":60,"slot_radius_m":.021,"slot_width_m":.0102,
             "worktop_z":BT,"note":"Shell frames at the centre of the whole almond. Local +x toward screw."}}


def drive(env,name,axis,target,k=None,damping=None):
    a = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(J+name),axis)
    a.GetTargetPositionAttr().Set(float(target))
    if k is not None: a.GetStiffnessAttr().Set(float(k))
    if damping is not None: a.GetDampingAttr().Set(float(damping))


def release(env,name):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(J+name)).GetJointEnabledAttr().Set(False)
    env.event("released",joint=J+name)


def angle(q):
    w,x,y,z = q
    return math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))


def on_contact_wants(a,b):
    if a.startswith(("robot:","tool:")):
        a,b = b,a
    return a.startswith(("north","south","kernel","paddle")) and b.startswith(("robot:","tool:"))


def on_contact(env,a,b,points,friction=()):
    # Impulses passed by the platform are unsigned with respect to sorted names.
    # Count transverse load only on an inside edge, about the intact end.
    if a.startswith(("robot:","tool:")):
        a,b = b,a
    s = getattr(env,"_cracker",None)
    if s and (a.startswith(("kernel","paddle")) or
              (a.startswith(("north","south")) and a[-1]==s["i"] and not s["split"])):
        # Only finger pairs share a name across two bodies. Split them at
        # the hand's midplane, not by contact normal: a single jaw can
        # bear against several facets of the same curved shoulder.
        if b.startswith("tool:"):
            arm = "left" if b.startswith("tool:L.") else "right"
            stamp = env.world.current_time
            cache = s.setdefault("planes",{})
            if arm not in cache or cache[arm][0]!=stamp:
                hand = env.arm_state(arm)
                plane = None
                if hand["jaw_opening_m"] is not None:
                    w,x,y,z = hand["hand_quat_wxyz"]
                    axis = np.array([2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)])
                    plane = axis, np.dot(axis,hand["hand_flange_xyz"])
                cache[arm] = stamp,plane
            plane = cache[arm][1]
            if plane is not None:
                axis,centre = plane
                for point,impulse in points:
                    side = np.dot(point,axis)>centre
                    v = s["patches"].setdefault((a,b,side),np.zeros(3))
                    v += np.asarray(impulse)*30
    if not a.startswith(("north","south")) or not s or not s["split"] or s["peeled"] or a[-1]!=s["i"]: return
    n = env.spec["nuts"][int(a[-1])-1]
    ox,oy,oz = env.spec["origin"]
    end = s["split"]
    for (x,y,z),(_,iy,_) in points:
        u = (x-ox)*1000-n["x"]
        if end*u>n["l"]*.15 and abs(y-oy)<.009 and z>oz+.003:
            pair = a+"|"+b
            arm = abs(u+end*.41*n["l"])*.001
            patch = s["moments"].setdefault(pair,[0.,0.])
            patch[0] += 30*abs(iy)
            patch[1] += 30*abs(iy)*arm


def extra_state(env):
    sp = env.spec
    def pos(k):
        return (np.asarray(env.part_state(k)["pos"])-sp["origin"])*1000
    def axial_on(face):
        # Both face names sort before either shell. net acts on the face.
        return sum(env.contact_tick.get(face+"|"+k,{}).get("net",(0.,))[0] for k in names)/8
    yaw = angle(env.part_state("wheel")["quat_wxyz"])
    if not hasattr(env,"_cracker"):
        env._cracker = dict(prev=0.,degrees=0.,fed=False,i="1",up=False,registered=False,
                            split=0,peeled=False,loose=[],moments={},bend=[],past=[],feed=0,patches={},drag=0.,lamp=False)
    s = env._cracker
    da = (yaw-s["prev"]+180)%360-180
    s["degrees"] += da
    s["prev"] = yaw
    advance = s["degrees"]/240
    if abs(da)>1.e-5:
        for name in ("anvil","land"):
            drive(env,name,"transX",-advance*.001)
    # Stroke at the plunger, not the dipping edge of the cap.
    qw,qx,qy,qz = env.part_state("paddle")["quat_wxyz"]
    dx,dy = sp["pivot"]
    drop = PADDLE[2]-pos("paddle")[2]-2*((qx*qz-qw*qy)*dx+(qy*qz+qw*qx)*dy)
    if not s["fed"] and len(s["loose"])==2 and drop>=2.98 and advance<=2.52:
        s.update(fed=True,i="2",up=False,registered=False,split=0,peeled=False,loose=[],feed=1,bend=[],past=[])
        env.event("feed")
    i = s["i"]
    n = sp["nuts"][int(i)-1]
    names = [a+i for a,_ in SIDES]
    a,b = [pos(k) for k in names]
    if s["feed"]:
        # Damped escapement along the hopper, then down into the lower seat.
        step = s["feed"]
        u = min(step/33.,1.)
        y = FEED+(n["bias"]-FEED)*u*u*(3-2*u)
        z = 16.+(LOW-16.)*max(0.,min((step-33)/13.,1.))
        for k in names:
            drive(env,k,"transY",y*.001)
            drive(env,k,"transZ",z*.001)
        s["feed"] = 0 if step>=48 else step+1
    elif not s["registered"]:
        # Before the axial load seats the shoes the lift is spring-return.
        # Dropping one shoulder takes the pair back below the anvil line.
        up = min(a[2],b[2])>=-3.25 and abs(a[1]+b[1])<=3.3
        if up!=s["up"]:
            # Past the ramp the return spring has a shorter moment arm.
            for k in names:
                drive(env,k,"transZ",LOW*.001,165 if up else 950,4)
                drive(env,k,"transY",0 if up else n["bias"]*.001)
                if n["w"]<18:
                    drive(env,k,"rotX",0 if up else n["bias"]*4,.02 if up else .0018,.000045)
            s["up"] = bool(up)
    axial = max(0.,min(axial_on("anvil"),-axial_on("Stop")))
    s["past"] = (s["past"]+[axial])[-3:]
    pressure = sorted(s["past"])[len(s["past"])//2]
    if s["up"] and not s["registered"] and pressure>1.:
        s["registered"] = True
        for k in names:
            drive(env,k,"transZ",0,7200,12)
            drive(env,k,"transY",0)
        env.event("bilateral_contact",nut=i,mm=advance)
    # The two eccentric shell lands have the same lever arm. The weaker
    # bond parts first, relieving the bending load on the other one.
    if s["registered"] and not s["split"] and pressure*.0008 >= min(n["crack"],n["strong"])*.0008:
        s["split"] = n["weak"]
        release(env,("nose" if s["split"]>0 else "stem")+i)
        env.event("first_crack",nut=i,load=pressure,mm=advance)
        for k,d in SIDES:
            # Grain sets the relaxed opening. A taut strip of testa
            # stiffens one side against small changes around that pose.
            reach = 2.05+d*n["set_mm"]
            turn = math.degrees(math.asin(reach/(.41*n["l"])))
            stiff = 6. if d==n["bound"] else 1.
            drive(env,k+i,"transY",d*reach*.001,980*stiff,6*math.sqrt(stiff))
            drive(env,k+i,"rotZ",s["split"]*d*turn,.0045*stiff,.00009*math.sqrt(stiff))
    # Use the net outward component of each pair, capped by the load
    # actually on the upper lip. Opposite shells have separate load paths.
    moments = {1:0., -1:0.}
    for pair,(impulse,torque) in s["moments"].items():
        side = 1 if pair.startswith("north") else -1
        shell,tool = pair.split("|")
        key = "|".join(sorted((shell,tool)))
        outward = side*(1 if shell<tool else -1)*env.contact_tick[key]["net"][1]/8
        if impulse>0 and outward>0:
            moments[side] += torque*min(1.,outward/impulse)
    s["moments"].clear()
    moment = sum(moments.values())
    s["bend"] = (s["bend"]+[moment if pressure<2 else 0.])[-3:]
    bend = sorted(s["bend"])[1] if len(s["bend"])==3 else 0.
    if s["split"] and not s["peeled"] and pressure<2 and bend>n["peel"]:
        s["peeled"] = True
        release(env,("stem" if s["split"]>0 else "nose")+i)
        env.event("peel",nut=i,moment=bend)
        for k,d in SIDES:
            drive(env,k+i,"transY",d*.009,65,2.)
            drive(env,k+i,"rotZ",0,.004,.00009)
    # A common spring strip floats between the two ejector shoes.
    # Equal opposed travel leaves it centred. It comes free when either
    # shoe runs out. Sample before unclipping and never follow a falling half.
    skew = 0.
    if s["peeled"]:
        if not s["loose"]:
            skew = a[1]+b[1]
            for k,d in SIDES:
                drive(env,k+i,"transY",.009*d-.001*skew*20/65)
        for k,d in SIDES:
            if k not in s["loose"] and pos(k+i)[1]*d>32:
                if not s["loose"]:
                    for shoe,sign in SIDES:
                        drive(env,shoe+i,"transY",.009*sign)
                s["loose"].append(k)
                release(env,k+i)
    # The clutch feels the axial load, then relaxes as the shell yields.
    # Quantisation keeps a resting screw from chattering.
    drag = sp["drag"] + min(100,round(pressure/2)*2)*(.00045 if s["split"] else .0016)
    if abs(drag-s["drag"])>.002:
        thread = env.stage.GetPrimAtPath(M+"/Wheel/Thread")
        UsdPhysics.DriveAPI(thread,"angular").GetMaxForceAttr().Set(float(drag))
        s["drag"] = drag
    # Compare the same pair pushes as the split-kernel check. Read both nuts,
    # including one still in the magazine, whether or not the shoes are seated.
    walls = [0.,0.]
    for pair,v in env.contact_tick.items():
        left,right = pair.split("|")
        kernel,other = (left,right) if left.startswith("kernel") else (right,left)
        if kernel.startswith("kernel") and (other.startswith(("north","south")) or other in ("Stop","anvil","land")):
            walls[int(kernel[-1])-1] += round(math.hypot(*v["net"])/8,3)
    # A misplaced shell may catch on the centre land, then slip under the
    # stored spring load. Warn before that load transfers to the kernel.
    unseated = axial if not s["registered"] else 0.
    warning = max(*walls,unseated)>=8.
    if warning!=s["lamp"]:
        lamp = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/Cracker/LoadLamp"))
        if warning: lamp.MakeVisible()
        else: lamp.MakeInvisible()
        s["lamp"] = warning
        env.event("kernel_load_lamp",lit=warning,wall_N=[round(v,3) for v in walls],unseated_N=round(unseated,3))
    # Use the platform net for single bodies. Supplement it only when
    # both fingers actually touch the same part in this interval.
    loads = {}
    for pair,v in env.contact_tick.items():
        a,b = pair.split("|")
        if on_contact_wants(a,b):
            loads[pair] = math.hypot(*v["net"])/8
    for (name,tool,patch),v in s["patches"].items():
        pair = "|".join(sorted((name,tool)))
        if patch and (name,tool,False) in s["patches"]:
            other = s["patches"][name,tool,False]
            loads[pair] = max(loads.get(pair,0.),math.hypot(*v)+math.hypot(*other))
    def contact_load(name):
        return round(sum(v for k,v in loads.items() if k.split("|")[0]==name),4)
    s["patches"].clear()
    return dict(stroke_mm=round(drop,5),skew_mm=round(abs(skew),4),north_Nm=round(moments[1],7),south_Nm=round(moments[-1],7),
                skin_N1=contact_load("kernel1"),skin_N2=contact_load("kernel2"),
                patch_N={k:round(v,4) for k,v in loads.items()},paddle_N=contact_load("paddle"),current=i,advance_mm=round(advance,4),
                axial_N=round(axial,3),peel_Nm=round(moment,5),
                registered=s["registered"],raised=s["up"],cracked=s["split"],peeled=s["peeled"],
                off_rails=len(s["loose"]),feeding=bool(s["feed"]))
