"""Two-mirror beam walk on a ruled optical bench. Lengths are in metres."""
import math
from statistics import median

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S

TASK_ID = "align-the-light-beam"
TITLE = "Align a light beam with two mirrors"
GOAL = "Replace the second mirror and align the clamped beam through both target circles."
LEVEL = "hard"
ROOT = S.ROOT
MECH = ROOT + "/Mechanisms"
BENCH_Z, Z = .86, .958
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
TOOL_NAMES = {"T00": "stock fingers"}
MAIN_CAM = ((1.05, -.80, 1.68), (.38, .0, .97), 30.)
PIP_OFF, PIP_FOCAL = (-.055, -.12, .205), 45.
HDRI = S.SKIES + "/Indoor/ZetoCG_com_WarehouseInterior2b.hdr"
PARTS = {"blank": ROOT + "/Blank", "flag": MECH + "/Flag/Link", "keeper": MECH + "/M2/Keeper"}
for i in (1, 2):
    for key, link in (("mirror","Carrier"), ("stem","Head"), ("clamp","Slide")):
        root = {"mirror":"M", "stem":"Adjuster", "clamp":"Clamp"}[key]
        PARTS[key+str(i)] = f"{MECH}/{root}{i}/{link}"
PARTS["keeper_ear"] = MECH + "/M2/Ear"
BUTTONS = ("lower_button","raise_button")
STOP_TONGUES = ("lower_stop","raise_stop")
PLUNGERS = ("LowerPlunger","RaisePlunger")
for name,root in zip(BUTTONS,PLUNGERS):
    PARTS[name]=f"{MECH}/{root}/Cap"
for name,root in zip(STOP_TONGUES,PLUNGERS):
    PARTS[name]=f"{MECH}/{root}/Tongue"
SEALABLE = {k: False for k in PARTS}
# The M2 articulation includes EarFlex. Both Adjuster roots include ThrustFlex.
DECLARED_JOINTS = [MECH + "/" + k for k in ("Flag", "M1", "M2", "Adjuster1", "Adjuster2",
                                           "Clamp1", "Clamp2", "Shoe1", "Shoe2", "Tip1", "Tip2", *PLUNGERS)]
IK_SMOOTH = True
FAST_CONTACTS = True
FRICTION_ANCHORS = True
FOOTER = "Measured reflection from two finite faces | sprung screw tips, clamp shoes and toggle detents"
INTRO_LINE = "Fit the glass, walk the beam, then qualify both locked readings."
PAD_XZ = [(-.012,-.007), (.012,-.007), (0.,.008)]
# The panel is a visual instrument with no collision geometry.
PANEL = ROOT + "/LoadPanel"
SILVER_LIMIT_N = 0.50
LOAD_LIMITS = np.array([8., .10, .10, SILVER_LIMIT_N])
TAB_PANEL = ROOT + "/TabPanel"
TAB_LIMITS = np.array([2., .004, .004])
BACKING_HALF_M = .002
INDEX_X = (-.008, 0., .008)
LAND_HALF_M = .0022
SCUFF_HALF_M = (.0008,.0003)
PIN_ARM = .0016  # Separation of the hinge axis and sacrificial retaining pin.
STOP_LIMIT_N = .40
BUTTON_PANEL = ROOT + "/ButtonPanel"
CAP_REST = .062
NOSE_STOP = .0004
STEM_ARM = .006
ARM = .030
# Mirror 1 has its ear to the left, mirror 2 to the right.
def lever(i):
    return (2*i-3)*ARM


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    x, y = .376 + rng.uniform(-.009,.009), -.066 + rng.uniform(-.012,.012)
    spec={"seed": int(seed), "robot_base":[0.,0.,.872], "clear_top_z":1.015,
            "station":{"center_xy":[-.02,-.60],"top_z":1.18,"opening":[.25,.15],"depth":.27},
            "mirrors":[[x,y,Z],[x+.120,y,Z]], "comb":[.448+rng.uniform(-.015,.015),-.205+rng.uniform(-.009,.009),Z],
            "comb_yaw":rng.uniform(-12.,12.), "source_offset":rng.uniform(-.003,.003),
            "source_deg":rng.uniform(-1.,1.), "lead":[rng.uniform(.0018,.0024) for _ in (1,2)],
            "takeup_deg":[rng.uniform(.17,.28) for _ in (1,2)], "drag":[rng.uniform(.00024,.00038) for _ in (1,2)],
            "hidden":["source_offset","source_deg","lead","takeup_deg","drag","backing_x","return_x","striker_reach"]}
    bearings=rng.choice(INDEX_X,size=(2,2))
    spec["backing_x"]=bearings[:,0].tolist()
    spec["return_x"]=bearings[:,1].tolist()
    spec["striker_reach"]=rng.choice([.014,.021,.028,.035],size=2).tolist()
    spec["bevel_rating_N"]=round(5.5*rng.uniform(.7,1.3),5)
    spec["pin_rating_N"]=np.round(5.*rng.uniform(.7,1.3,size=2),5).tolist()
    spec["cap_axis_y"]=rng.uniform(-.009,.009,size=2).tolist()
    spec["hidden"].extend(["bevel_rating_N","pin_rating_N","cap_axis_y"])
    spec["ear_rating_N"]=round(1.25*rng.uniform(.7,1.3),5)
    spec["stem_rating_Nm"]=np.round(.012*rng.uniform(.7,1.3,size=2),7).tolist()
    spec["head_rise"]=rng.uniform(-.001,.009,size=2).tolist()
    spec["hidden"].extend(["ear_rating_N","stem_rating_Nm","head_rise"])
    return spec


def workspace(spec):
    return {"x":[-.35,.95],"y":[-.80,.85],"z":[.86,1.56]}


def room(A):
    wall=A.mat("Wall",(.68,.74,.73),.85)
    A.box("/World/Room/Floor",(.3,0,-.008),(6,6,.016),A.mat("Floor",(.23,.28,.30)),.002)
    A.box("/World/Room/Back",(-1.3,0,1.5),(.10,6,3),wall)
    A.box("/World/Room/Side",(.4,1.8,1.5),(5,.1,3),wall)
    for i in range(4):
        A.box("/World/Room/Cab%d"%i,(-.97,-.9+.45*i,.99),(.32,.44,.72),A.mat("Cab",(.28,.38,.40)))
        A.box("/World/Room/Pull%d"%i,(-.804,-.80+.45*i,.94),(.012,.008,.10),A.mat("Pull",(.6,.65,.66),.3,.7))


def CAMERAS(spec):
    return {"overview":MAIN_CAM,"comb":((.45,-.32,1.12),(.448,-.206,Z),46.),
            "mounts":((.46,-.15,1.29),(.445,-.066,Z),42.),
            "near_target":((.491,-.115,1.051),(.496,-.041,Z),42.),
            "far_target":((.496,.037,1.030),(.496,.159,Z),35.),
            "flag_drive":((.682,-.132,1.031),(.567,-.038,.962),24.),
            "flag_panel":((.685,.064,.982),(.685,.108,.889),38.),
            "tab_panel":((.625,.064,.982),(.625,.108,.889),39.),
            "load_panel":((.565,.064,.982),(.565,.108,.889),37.)}


def add_lights(A,spec):
    return S.add_rect_lights(A,[("Ceiling",(.1,.2,2.45),(1.25,1.),1950.,5100.),
        ("Front",(1.,-.7,1.8),(.65,.55),1250.,4800.)],(.44,0,.94),dome=(HDRI,750.,50.))


def _fixed_base_articulation(A, path, base_pos):
    st = A.stage
    root = UsdGeom.Xform.Define(st, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim())
    pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(48)
    pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base)
    mb.CreateMassAttr(0.5)
    mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, path + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([path + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos)))
    fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return path + "/Base"


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        room(A)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("ShopFloor", (.42, .45, .47), .4), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    # setup bench: steel frame, beech worktop, robot riser
    beech = A.mat("Laminate", (.28, .32, .34), .55)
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
    build_bench_optics(A,spec)
    return info


def solid(A,path,pos,size,mat,pm):
    A.box(path+"Vis",pos,size,mat,.00035)
    A.collider_box(path+"Col",pos,size,pm,.00012)


def link(A,path,pos,yaw,mass,inertia):
    body = S._rigid(A,path,pos,yaw,mass)
    UsdPhysics.MassAPI(body).CreateDiagonalInertiaAttr(Gf.Vec3f(inertia,inertia,inertia))
    UsdPhysics.MassAPI(body).CreateCenterOfMassAttr(Gf.Vec3f(0.,0.,0.))


def rotz(yaw):
    a=math.radians(yaw)/2
    return Gf.Quatf(math.cos(a),0,0,math.sin(a))


def joint(A,path,parent,child,axis,limits,k,d,f,target=0.,linear=False,offset=(0,0,0),rotation=0.):
    typ = UsdPhysics.PrismaticJoint if linear else UsdPhysics.RevoluteJoint
    j = typ.Define(A.stage,path)
    j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([child])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float,offset)))
    j.CreateLocalRot0Attr(rotz(rotation))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.,0.,0.))
    j.CreateLocalRot1Attr(Gf.Quatf(1.,0.,0.,0.))
    j.CreateCollisionEnabledAttr(False)
    j.CreateAxisAttr(axis)
    j.CreateLowerLimitAttr(float(limits[0]))
    j.CreateUpperLimitAttr(float(limits[1]))
    drive=UsdPhysics.DriveAPI.Apply(j.GetPrim(),"linear" if linear else "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(float(k))
    drive.CreateDampingAttr(float(d))
    drive.CreateMaxForceAttr(float(f))
    drive.CreateTargetPositionAttr(float(target))
    drive.CreateTargetVelocityAttr(0.)
    return j


def actuator(A,root,part,pos,axis,limits,k,d,f,target,linear=True,mass=.035):
    base=_fixed_base_articulation(A,root,pos)
    link(A,part,pos,0.,mass,1.e-5)
    joint(A,root+"/Drive",base,part,axis,limits,k,d,f,target,linear)


def build_bench_optics(A,sp):
    x,y,z=sp["mirrors"][0]
    blue=A.mat("Anodised",(.12,.30,.39),.42,.28)
    dark=A.mat("Gunmetal",(.16,.19,.21),.42,.32)
    silver=A.mat("Ground",(.62,.68,.69),.29,.50)
    brass=A.mat("Brass",(.85,.55,.17),.34,.40)
    frost=A.mat("Frosted",(.79,.84,.81),.83)
    edge=A.mat("GroundGlass",(.22,.54,.48),.35,.2)
    coating=A.mat("FrontSilver",(.86,.91,.96),.12,.87)
    pm=A.pmat("metal",.32,.26)
    slip=A.pmat("polished",.035,.025,combine="min")
    glass=A.pmat("ground_flats",.48,.40)
    p=ROOT+"/Board"
    solid(A,p,(.456,-.005,.874),(.36,.50,.028),blue,pm)
    for i in range(13):
        for j in range(19):
            A.prism(p+f"/Tap{i}_{j}",(.306+i*.025,-.230+j*.025,.88813),.0018,.00025,dark,12)
    solid(A,ROOT+"/Rail",(x+.12,y+.113,.897),(.036,.258,.014),silver,pm)
    hood=ROOT+"/Source"
    solid(A,hood,(x,y-.089,z-.016),(.034,.045,.048),dark,pm)
    A.prism(hood+"/Port",(x,y-.0662,z),.009,.002,blue,32,axis="Y")
    A.prism(hood+"/Filter",(x,y-.0649,z),.0047,.0007,A.mat("LED",(.72,.025,.015),.4,0,emissive=(1.,.01,.003)),24,axis="Y")
    solid(A,hood+"/Foot",(x,y-.089,.904),(.052,.056,.032),blue,pm)
    for i,pos in enumerate(sp["mirrors"],1):
        make_mount(A,sp,i,pos,blue,dark,silver,brass,edge,coating,pm,slip)
    # Ground stock stands in a comb with a 5 mm channel at each end.
    c=sp["comb"]
    yaw=sp["comb_yaw"]
    p=ROOT+"/Comb"
    A.xform(p,c,yaw)
    solid(A,p+"/Plinth",(0,0,-.041),(.060,.039,.058),dark,pm)
    for side in (-1,1):
        solid(A,p+f"/Cheek{side}",(0,side*.0085,.001),(.049,.012,.029),blue,pm)
        # A short register keeps the thin glass upright at the centre.
        solid(A,p+f"/Register{side}",(0,side*.00164,-.007),(.019,.00158,.010),silver,pm)
    link(A,PARTS["blank"],c,yaw,.004,4.e-7)
    b=PARTS["blank"]
    A.box(b+"/Substrate",(0,0,0),(.029,.0015,.024),edge,.00022)
    # Analytic flats give the three-point seat an exact plane. A single cooked convex
    # hull of this thin optic can acquire a spurious wedge across the clear aperture.
    A.collider_box(b+"/PolishedFaces",(0,0,0),(.02856,.0015,.02356),glass,.00010)
    A.collider_box(b+"/EdgeWeb",(0,0,0),(.029,.00106,.024),glass,.00010)
    for axis,half,span in ((0,.0145,.01178),(2,.012,.01428)):
        for side in (-1,1):
            points=[]
            for depth,thick in ((half-.00022,.00075),(half,.00053)):
                for t in (-span,span):
                    for face in (-thick,thick):
                        points.append([side*depth,face,t] if axis==0 else [t,face,side*depth])
            shape=A.hull(b+f"/Bevel{axis}_{side}",points)
            A.make_collider(shape,glass,.00010)
            UsdGeom.Imageable(shape).MakeInvisible()
    for side in (-1,1):
        solid(A,b+f"/Flat{side}",(side*.01525,0,.0040),(.0015,.0015,.009),edge,glass)
    A.box(b+"/Coating",(0,.000755,0),(.028,.00001,.0235),coating,.000001)
    # The three unsilvered islands are the keeper's bearing lands.
    for j,(px,pz) in enumerate(PAD_XZ):
        A.box(b+f"/BareLand{j}",(px,.000763,pz),(2*LAND_HALF_M,.000004,2*LAND_HALF_M),edge)
    A.xform(b+"/Blemish",(0.,0.,0.))
    A.box(b+"/Blemish/Scuff",(0.,0.,0.),(2*SCUFF_HALF_M[0],.000006,2*SCUFF_HALF_M[1]),dark,.00002)
    A.xform(b+"/EdgeChip",(0,0,0))
    A.mesh(b+"/EdgeChip/Flake",[(-.00065,0,-.0004),(.00065,0,0),(-.0002,0,.0006)],
           [(0,1,2)],A.mat("Fracture",(.88,.89,.82),.9),double=True)
    # A peak witness on the upper ground rim stays visible after release.
    warning_patch(A,b,(0.,.0008,.0117),(.008,.0001,.00055))
    make_targets(A,sp,frost,blue,brass,pm)
    make_load_panel(A, dark, PANEL, .565, 4)
    make_load_panel(A, dark, TAB_PANEL, .625)
    make_load_panel(A, dark, BUTTON_PANEL, .685, 4)


def warning_patch(A,body,pos,size):
    white=A.mat("TrippedWitness",(.98,.98,.98),.8,emissive=(.65,.65,.65))
    A.box(body+"/WhiteWitness",pos,size,white)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(body+"/WhiteWitness")).MakeInvisible()


def trip_witness(st,index,load,rating):
    if load>=.55*rating and not st["warned"][index]:
        for patch in st["witnesses"][index]:
            patch.MakeVisible()
        st["warned"][index]=True


def gauge_x(i, count):
    return (i-(count-1)/2)*(.012 if count==4 else .016)


def make_load_panel(A, dark, path, centre_x, count=3):
    A.xform(path,(centre_x,.108,.8881))
    A.box(path+"/Face",(0,0,.0004),(.052,.041,.0008),dark)
    bands = [(0.,.55,A.mat("LoadGreen",(.03,.42,.17))),
             (.55,1.,A.mat("LoadAmber",(.92,.44,.018))),
             (1.,1.15,A.mat("LoadRed",(.75,.035,.018)))]
    white=A.mat("Pointer",(.94,.94,.94))
    for i in range(count):
        x=gauge_x(i,count)
        for j,(lo,hi,mat) in enumerate(bands):
            y=-.016+.028*(lo+hi)/2
            A.box(path+f"/Band{i}_{j}",(x,y,.001),(.010 if count==4 else .012,.028*(hi-lo),.0004),mat,.0001)
        if (path==PANEL and i<3) or (path==BUTTON_PANEL and i<2) or (path==TAB_PANEL and i==0):
            # An enlarged duplicate of the local telltale sits beside its scale.
            socket=path+f"/Witness{i}"
            A.xform(socket,(x,-.0188,.0009))
            A.box(socket+"/Window",(0,0,0),(.009,.0026,.0003),A.mat("WindowBlack",(.008,.008,.012)))
            warning_patch(A,socket,(0,0,.0003),(.008,.0023,.0002))
        for label,side in (("Now",-1),("Peak",1)):
            pointer=path+f"/{label}{i}"
            A.xform(pointer,(x+side*.003,-.016,.0016))
            A.box(pointer+"/Mark",(0,0,0),(.0055,.0013,.0006),white,.0001)


def update_load_panel(st, pairs, bend, silver):
    history=st["history"]
    history.append((pairs,bend,silver))
    if len(history)==3:
        for channel,index in ((0,0),(2,3)):
            bodies=set().union(*(row[channel] for row in history))
            for body in bodies:
                load=median(row[channel].get(body,0.) for row in history)
                if index==0 and st["peak"][0]<=st["optic_limits"][0]<load:
                    x,z=st["edge_points"][body]
                    st["chip"].Set(Gf.Vec3d(np.clip(x,-.014,.014),.00080,np.clip(z,-.0116,.0116)))
                if index==3 and load>SILVER_LIMIT_N and st["peak"][3]<=SILVER_LIMIT_N:
                    x,z=st["silver_point"][body]
                    st["scuff"]=(x,z)
                    st["blemish"].Set(Gf.Vec3d(x,.00078,z))
                st["peak"][index]=max(st["peak"][index],load)
        for i in range(2):
            bodies=set().union(*(row[1][i] for row in history))
            peak=max((median(row[1][i].get(body,0.) for row in history) for body in bodies),default=0.)
            st["peak"][i+1]=max(st["peak"][i+1],peak)
            trip_witness(st,4+i,peak,st["optic_limits"][i+1])
        history.pop(0)
    live=np.array([max(pairs.values(),default=0.),*(max(ch.values(),default=0.) for ch in bend),max(silver.values(),default=0.)])
    trip_witness(st,0,st["peak"][0],st["optic_limits"][0])
    draw_pointers(st["pointers"],live,st["peak"],st["optic_limits"])


def draw_pointers(pointers, live, peak, limits):
    for side,values in enumerate((live, peak)):
        for i,ratio in enumerate(np.clip(values/limits,0.,1.12)):
            y=round(-.016+.028*float(ratio),5)
            attr,previous=pointers[side][i]
            if y!=previous:
                attr.Set(Gf.Vec3d(gauge_x(i,len(limits))+(2*side-1)*.003,y,.0016))
                pointers[side][i]=(attr,y)


def keeper_land(A,path,x,z,mat,pm):
    # The flat nose bears over a rear pad. Four bevels guide an offset rim into its seat.
    hull=A.hull(path,[[x+sx*w,y,z+sz*w] for y,w in
                      ((.00128,.0010),(.0018,.0015),(.00325,.0015))
                      for sx in (-1,1) for sz in (-1,1)],mat)
    A.make_collider(hull,pm,.00012)
    solid(A,path+"Nose",(x,.00104,z),(.002,.00058,.002),mat,pm)


def make_mount(A,sp,i,pos,blue,dark,silver,brass,edge,coating,pm,slip):
    x,y,z=pos
    r=lever(i)
    suffix=str(i)
    basepath=MECH+"/M"+suffix
    fixture=ROOT+"/Mount"+suffix
    solid(A,fixture+"/Pillar",(x,y,z-.049),(.030,.034,.041),dark,pm)
    solid(A,fixture+"/Foot",(x+r*.22,y-.002,.895),(.100,.068,.014),blue,pm)
    # One torsion spring keeps the lever in bearing on its fine screw tip.
    car=PARTS["mirror"+suffix]
    actuator(A,basepath,car,pos,"Z",(-6,6),.00018,.00008,.004,(-1 if r>0 else 1)*12.,False,.085)
    A.prism(fixture+"/Bearing",(x,y,z-.0268),.006,.004,brass,24)
    A.prism(car+"/Spindle",(0,0,-.016),.0034,.017,silver,24)
    solid(A,car+"/Arm",(r/2,0,-.022),(abs(r)+.006,.005,.006),silver,slip)
    plate=car+"/Optic"
    A.xform(plate,(0,0,0),45.)
    if i==1:
        solid(A,plate+"/Seat",(0,.003,0),(.033,.006,.025),blue,pm)
        A.box(plate+"/Silver",(0,-.00002,0),(.031,.00004,.024),coating,.00001)
    else:
        solid(A,plate+"/Back",(0,-.0045,-.001),(.031,.005,.023),blue,pm)
        for j,(px,pz) in enumerate(PAD_XZ):
            solid(A,plate+f"/Pad{j}",(px,-.00138,pz),(.003,.00126,.003),brass,slip)
        # A sprung rest under the ground edge lets bevel load build progressively.
        sill=basepath+"/Sill"
        sill_offset=np.array([-.0008*CS,.0008*CS,-.0135])
        link(A,sill,np.array(pos)+sill_offset,45.,.004,4.e-7)
        joint(A,basepath+"/SillSpring",car,sill,"Z",(-.008,.0001),1200.,1.2,12.,
              .000033,True,sill_offset,45.)
        solid(A,sill+"/Rest",(0,0,0),(.029,.008,.003),silver,pm)
        solid(A,plate+"/Toe",(0,.0030,-.010),(.022,.0015,.004),brass,slip)
        # Bistable keeper slides along the face normal. Its two lands back onto the lower seat pads.
        keep=PARTS["keeper"]
        u=np.array([-.5**.5,.5**.5,0])
        offset=u*.009
        link(A,keep,np.array(pos)+offset,45.,.018,4.e-6)
        joint(A,basepath+"/KeeperGuide",car,keep,"Y",(-.0094,0),280.,4.,.42,0.,True,offset,45.)
        solid(A,keep+"/Bridge",(0,.0042,-.007),(.027,.0025,.003),blue,pm)
        for j,s in enumerate((-1,1)):
            keeper_land(A,keep+f"/Land{j}",s*.012,-.007,brass,slip)
        solid(A,keep+"/Upright",(-.012,.0042,.0005),(.0025,.0025,.017),blue,pm)
        solid(A,keep+"/Brow",(-.006,.0042,.008),(.014,.0025,.0025),blue,pm)
        keeper_land(A,keep+"/TopLand",0.,.008,brass,slip)
        ear=PARTS["keeper_ear"]
        link(A,ear,np.array(pos)+offset,45.,.002,4.e-7)
        joint(A,basepath+"/EarFlex",keep,ear,"Y",(-.005,.005),450.,.8,4.,linear=True)
        solid(A,ear+"/Tab",(-.01675,.0043,-.002),(.0045,.003,.012),brass,pm)
        solid(A,keep+"/EarRoot",(-.0138,.0043,-.002),(.0016,.00025,.004),brass,pm)
        warning_patch(A,ear,(-.01675,.00585,.001),(.0035,.0001,.003))
        A.box(plate+"/Witness",(-.017,.002,-.012),(.003,.001,.001),brass)
    # The micrometer head runs in a frictional revolute. A right-angle thread transmits
    # measured rotation to the horizontal spring-supported tip.
    ap=MECH+"/Adjuster"+suffix
    hp=[x+r,y-.030,z-.004]
    head=PARTS["stem"+suffix]
    base=_fixed_base_articulation(A,ap,hp)
    support=ap+"/Flexure"
    link(A,support,hp,0.,.032,1.e-5)
    joint(A,ap+"/StemFlex",base,support,"Y",(-.00045,.00045),8500.,12.,12.,linear=True)
    # The sprung thrust bearing sits on the free end of a thin bracket.
    # Axial thrust and sideways contact both bend its fixed root.
    rise=sp["head_rise"][i-1]
    cradle=ap+"/Cradle"
    link(A,cradle,hp,0.,.005,1.e-6)
    joint(A,ap+"/ThrustFlex",support,cradle,"Z",(-.010,.0005),600.,1.4,10.,
          target=.040*9.81/600.,linear=True)
    A.box(base+"/Bracket",(STEM_ARM/2,0,rise-.014),(STEM_ARM,.003,.00044),brass)
    A.prism(base+"/SpringGuide",(0,0,rise-.012),.0021,.004,brass,20)
    A.box(base+"/Heel",(STEM_ARM,0,rise-.0155),(.0025,.004,.003),blue)
    link(A,head,hp,0.,.035,1.e-5)
    joint(A,ap+"/Thread",cradle,head,"Z",(-1260,1260),0.,100.,sp["drag"][i-1])
    for j,s in enumerate((-1,1)):
        solid(A,head+f"/Lug{j}",(0,s*.00200,rise-.002),(.0032,.00140,.004),silver,slip)
    solid(A,head+"/Hub",(0,0,rise-.0055),(.0040,.0038,.003),brass,slip)
    A.prism(head+"/Spindle",(0,0,rise-.010),.0017,.008,silver,20)
    depth=.010 if i==1 else .006
    S.ring_colliders(A,fixture+"/Guard",hp,.0035,.009,z-.017,hp[2]+max(depth,rise+.003),pm,n=20,visual_mat=blue)
    # The stationary setting ledge is flush with the unloaded slot lips.
    # Its top is accessible outside the guard, including on the deeper head.
    top=hp[2]+rise
    solid(A,fixture+"/HeightCollar",(x+r,y-.047,(top+z-.021)/2),(.009,.006,top-z+.021),brass,pm)
    A.xform(fixture+"/StrainWindow",(x+r,y-.047,top))
    warning_patch(A,fixture+"/StrainWindow",(0,0,.0001),(.006,.004,.00015))
    solid(A,fixture+"/Gearbox",(x+r,y-.031,z-.027),(.018,.031,.013),dark,pm)
    tp=MECH+"/Tip"+suffix
    tip=tp+"/Link"
    actuator(A,tp,tip,(x+r,y-.005,z-.022),"Y",(-.0035,.0035),4500.,6.,18.,0.)
    solid(A,tip+"/Button",(0,0,0),(.004,.005,.004),silver,slip)
    # Clamp pressure on the opposite face of the lever takes up the compliance of the screw seat.
    shoe=MECH+"/Shoe"+suffix
    force=4500.*abs(r)*math.radians(sp["takeup_deg"][i-1])
    actuator(A,shoe,shoe+"/Link",(x+r,y+.010,z-.022),"Y",(-.009,.005),3200.,4.,force,0.)
    solid(A,shoe+"/Link/Pad",(0,0,0),(.005,.006,.004),brass,slip)
    cp=MECH+"/Clamp"+suffix
    cp0=[x+r+(1 if r>0 else -1)*.017,y+.009,z+.008]
    actuator(A,cp,PARTS["clamp"+suffix],cp0,"Z",(-.010,0.),580.,5.,1.2,0.)
    tab=PARTS["clamp"+suffix]
    backing=sp["backing_x"][i-1]
    lift=sp["return_x"][i-1]
    # Opposed bearing fingers capture the folded leaf at the back of the yoke.
    # The thrust finger bears from below and the return finger from above.
    solid(A,tab+"/Post",(backing,.004,-.007),(.003,.003,.014),blue,pm)
    solid(A,tab+"/Yoke",(0,.0065,0),(.023,.003,.0046),blue,pm)
    for label,offset,sz in (("Thrust",backing,-1),("Return",lift,1)):
        solid(A,tab+"/"+label,(offset,.0035,sz*.00105),(.004,.004,.0009),silver,pm)
    A.box(tab+"/Leaf",(0,0,.00055),(.024,.010,.0001),brass,.00004)
    for j,side in enumerate((-1,1)):
        A.box(tab+f"/Hem{j}",(0,side*.0047,0),(.024,.0006,.0012),brass,.00008)
    A.collider_box(tab+"/TabCol",(0,0,0),(.024,.010,.0012),pm,.00012)
    for j,side in enumerate((-1,1)):
        solid(A,fixture+f"/ClampGuide{j}",(cp0[0]+backing+side*.005,cp0[1]+.004,cp0[2]-.0185),
              (.003,.005,.011),dark,pm)
    for label,dy,offset,metal in (("Thrust",.017,backing,silver),("Return",.026,lift,brass)):
        for j,station in enumerate(INDEX_X):
            height=.010 if station==offset else .003
            base=cp0[2]-.007
            solid(A,fixture+f"/{label}Index{j}",(cp0[0]+station,cp0[1]+dy,base+height/2),
                  (.004,.004,height),metal if station==offset else dark,pm)
        solid(A,fixture+"/"+label+"Block",(cp0[0],cp0[1]+dy,cp0[2]-.012),(.023,.006,.010),blue,pm)


def target_face(A,path,mat,pm):
    # Local origin is the bullseye; the incident face and all rulings face -y.
    solid(A,path+"/Screen",(0,.001,0),(.050,.002,.031),mat,pm)
    ink=A.mat("Graphite",(.08,.12,.13),.7)
    for k in range(-24,25):
        h=.004 if k%5==0 else .0019
        A.box(path+f"/Tick{k}",(.001*k,-.00003,-.006-h/2),(.00014,.00006,h),ink,.00001)
    for j,r in enumerate((.001,.005)):
        a=np.arange(65)*math.pi/32
        A.curve(path+f"/Ring{j}",[(r*math.cos(v),-.00007,r*math.sin(v)) for v in a],.00014,ink)
    A.box(path+"/Datum",(0,-.00005,-.005),(.00016,.0001,.008),ink,.00001)


def make_plunger(A,sp,index,hinge,blue,brass,pm):
    # The nose bears on the existing rocker. The adjustable nose and travel
    # collar are a matched cartridge. Both buttons park at the same height.
    sign=(1,-1)[index]
    reach=sp["striker_reach"][index]
    rest=hinge+np.array([.0725,sign*.0205,CAP_REST])
    root=f"{MECH}/{PLUNGERS[index]}"
    shaft=root+"/Slide"
    stop=reach+NOSE_STOP-CAP_REST
    actuator(A,root,shaft,rest,"Z",(stop-.008,0.),8.,.4,.70,.029,mass=.009)
    PhysxSchema.PhysxArticulationAPI(A.stage.GetPrimAtPath(root)).GetEnabledSelfCollisionsAttr().Set(True)
    # The shoulder below the cap meets the travel collar. Its outboard
    # witness is flush with the top of the button at the mechanical stop.
    solid(A,shaft+"/Shoulder",(.011,0,-.0035),(.009,.006,.003),blue,pm)
    solid(A,shaft+"/Rod",(.0075,0,-reach/2),(.003,.003,reach-.002),brass,pm)
    solid(A,shaft+"/Foot",(.0035,0,-reach+.001),(.010,.0035,.002),brass,pm)
    block=ROOT+"/FlagGuide"+str(index)
    x,y,z=rest
    axis=sp["cap_axis_y"][index]
    # Contact at the end of the stroke bends a spring-bronze stop leaf.
    # A guided tip with the beam's tip stiffness models its small deflection.
    tongue=PARTS[STOP_TONGUES[index]]
    tip_offset=(.0135,0,stop-.00525)
    link(A,tongue,rest+tip_offset,0.,.001,5.e-8)
    joint(A,root+"/StopLeaf",root+"/Base",tongue,"Z",(-.007,.0001),240.,.4,2.,.00004,
          linear=True,offset=tip_offset)
    solid(A,tongue+"/Contact",(0,0,0),(.005,.004,.0005),brass,pm)
    A.box(tongue+"/Leaf",(.0027,0,-.00020),(.009,.004,.00010),brass,.00004)
    solid(A,block+"/Witness",(x+.021,y+axis,z+stop-.005),(.008,.005,.010),brass,pm)
    base_z=.888
    solid(A,block+"/Stand",(x+.021,y+axis,(base_z+z+stop-.010)/2),
          (.008,.005,z+stop-.010-base_z),blue,pm)
    # The acetal shear pin normally locks this cap to its pivot. Gravity
    # folds the cap around the remaining pivot if that pin fails.
    cap=PARTS[BUTTONS[index]]
    centre=rest+[0.,0.,-.001]
    link(A,cap,centre,0.,.005,5.e-7)
    pivot=joint(A,root+"/CapPivot",shaft,cap,"X",(-17.,17.),.00085,.000025,.027,offset=(0.,axis,-.001))
    pivot.GetLocalPos1Attr().Set(Gf.Vec3f(0.,axis,0.))
    solid(A,cap+"/Button",(0,0,0),(.015,.024,.002),brass,pm)
    A.box(cap+"/Face",(0,0,.00105),(.014,.023,.0001),blue,.00005)
    # The outboard cheek joins the offset hinge bearing to the moving rod.
    A.box(shaft+"/BearingCheek",(.008,axis/2,-.0037),(.0025,abs(axis)+.003,.0036),blue,.0002)
    A.prism(shaft+"/BearingBoss",(.008,axis,-.001),.0022,.0025,blue,20,axis="X")
    A.prism(shaft+"/Axle",(0,axis,-.001),.0013,.0188,brass,16,axis="X")
    A.box(cap+"/BearingLine",(0,axis,.00115),(.014,.0013,.0001),brass)
    warning_patch(A,cap,(.005,0,.00126),(.003,.018,.0001))


def make_targets(A,sp,frost,blue,brass,pm):
    x,y,z=sp["mirrors"][1]
    for name,dy in (("Near",.025),("Far",.225)):
        path=ROOT+"/"+name
        solid(A,path+"/Post",(x,y+dy,z-.040),(.018,.012,.029),blue,pm)
        if name=="Far":
            solid(A,path+"/Socket",(x,y+dy+.002,z-.021),(.012,.006,.015),brass,pm)
        else:
            # The pivot runs in a pair of bushings on the post crown.
            for j,side in enumerate((-1,1)):
                A.prism(path+f"/Bushing{j}",(x+side*.006,y+dy,z-.021),.0051,.005,blue,24,axis="X")
        if name=="Near":
            p=PARTS["flag"]
            actuator(A,MECH+"/Flag",p,(x,y+dy,z-.021),"X",(-90,0),.00085,.0002,.016,0.,False)
            screen=p+"/Face"
            A.xform(screen,(0,0,.021))
            solid(A,p+"/Axle",(.024,0,0),(.104,.004,.004),brass,pm)
            for j,s in enumerate((-1,1)):
                # Opposed pedals on a rocker make either flag position accessible from above.
                hull=A.hull(p+f"/Rocker{j}",[[u,s*v+w,s*v-w] for u in (.069,.076)
                               for v in (0.,.018) for w in (-.0015,.0015)],blue)
                A.make_collider(hull,pm,.0002)
                solid(A,p+f"/Pedal{j}",(.0725,s*.018,s*.018),(.011,.012,.004),brass,pm)
            for index in range(2):
                make_plunger(A,sp,index,np.array([x,y+dy,z-.021]),blue,brass,pm)
        else:
            screen=path+"/Face"
            A.xform(screen,(x,y+dy,z))
        target_face(A,screen,frost,pm)
    # Purely visual spot. No moving collider or coupling to the robot.
    dot=ROOT+"/Spot"
    dot_xform=A.xform(dot,(0,0,-1))
    UsdGeom.XformCommonAPI(dot_xform).SetRotate(Gf.Vec3f(0.,0.,0.))
    A.prism(dot+"/Diffuse",(0,0,0),.00047,.000018,A.mat("DiffuseRed",(.96,.007,.002),.76,0,
            emissive=(1.4,.002,.001)),32,axis="Y")
def rotation(q):
    w,x,y,z=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])


def yaw(R):
    return math.degrees(math.atan2(R[1,0],R[0,0]))


CS=math.sqrt(.5)
LOCAL=np.array([[CS,-CS,0],[CS,CS,0],[0,0,1.]])


def measured(env):
    poses={}
    for k,v in env.parts.items():
        p,q=v.get_world_pose()
        poses[k]=(np.asarray(p,float),rotation(q))
    return poses


def ray_hit(origin,ray,p,n):
    d=ray@n
    if d>=-1.e-6:
        return None
    t=(p-origin)@n/d
    return origin+t*ray if t>0 else None


def on_silver(x,z):
    return abs(x)<=.014 and abs(z)<=.01175 and not any(
        abs(x-px)<=LAND_HALF_M and abs(z-pz)<=LAND_HALF_M for px,pz in PAD_XZ)


def optics(sp,poses,scuff=None):
    x,y,z=sp["mirrors"][0]
    a=math.radians(sp["source_deg"])
    origin=np.array([x+sp["source_offset"],y-.065,z])
    ray=np.array([math.sin(a),math.cos(a),0.])
    for i,name in enumerate(("mirror1","blank")):
        p,R=poses[name]
        if i==0:
            R=R@LOCAL
        front=R[:,1]*(1 if i else -1)
        face=p+front*(.000755 if i else .00004)
        h=ray_hit(origin,ray,face,front)
        if h is None:
            return None,None,None
        loc=(h-face)@R
        if i and (not on_silver(loc[0],loc[2]) or
                  (scuff and abs(loc[0]-scuff[0])<=SCUFF_HALF_M[0] and abs(loc[2]-scuff[1])<=SCUFF_HALF_M[1])):
            return None,None,None
        if abs(loc[0])>.0155 or abs(loc[2])>.01175:
            return None,None,None
        ray=ray-2*(ray@front)*front
        origin=h
    # Clip to the actual swung flag before intersecting the fixed far screen.
    fp,fr=poses["flag"]
    m2=np.array(sp["mirrors"][1])
    for screen,p,R in (("near",fp+fr[:,2]*.021,fr),("far",m2+[0,.225,0],np.eye(3))):
        n=-R[:,1]
        h=ray_hit(origin,ray,p,n)
        if h is not None:
            loc=(h-p)@R
            if abs(loc[0])<=.025 and abs(loc[2])<=.0155:
                return screen,[round(float(loc[0])*1000,4),round(float(loc[2])*1000,4)],h+.000120*n
    return None,None,None


def seat(poses):
    p,R=poses["mirror2"]
    R=R@LOCAL
    b,B=poses["blank"]
    normal=R[:,1]@B
    loc=(b-p)@R
    gaps=[]
    covered=[]
    for x,z in PAD_XZ:
        # Intersect the pad centre line with the measured rear face.
        u=(p+R@np.array([x,-.00075,z])-b)@B
        if abs(normal[1])<1e-8:
            gaps.append(None)
            covered.append(False)
            continue
        d=(-.00075-u[1])/normal[1]
        hit=u+d*normal
        covered.append(bool(abs(hit[0])<=.01433 and abs(hit[2])<=.01183))
        gaps.append(round(float(d)*1000,4))
    # A small allowance covers pose readout and settling at the stated limits.
    seated=(normal[1]>0 and all(covered) and abs(loc[0])<=.00155 and abs(loc[2])<=.00075
            and all(g is not None and abs(g)<=.45 for g in gaps))
    return {"seated":bool(seated),"gaps_mm":gaps,"pads_covered":covered,"front_out":bool(normal[1]>0),
            "lateral_mm":round(float(loc[0])*1000,4),"height_mm":round(float(loc[2])*1000,4)}


def keep_travel(poses):
    p,R=poses["mirror2"]
    kp,_=poses["keeper"]
    return float((kp-p)@(R@LOCAL)[:,1])


def on_contact_wants(a,b):
    return any(k in ("blank","stem1","stem2","keeper_ear","clamp1","clamp2",*BUTTONS,*STOP_TONGUES) for k in (a,b))


def jaw_frame(env, st, other):
    if not other.startswith("tool:") or (env.tool!="T00" and
            env.printed.get(env.tool,{}).get("mount")!="finger_pair"):
        return None
    tick=env.world.current_time_step_index
    if tick!=st["jaw_tick"]:
        hand,q=env.hand_pose()
        axis=rotation(q)[:,1]
        left,right=env.robot.get_joint_positions()[7:9]
        st["jaw_frame"]=(hand+axis*(left-right)/2,axis)
        st["jaw_tick"]=tick
    return st["jaw_frame"]


def tab_contact(env,st,name,other,points,friction):
    # Resolve the net axial push on the ear, or the bending moment about
    # each outer edge of the backing rib. Never combine independent wings.
    tick=env.world.current_time_step_index
    if st["tab_poses"].get(name,(None,))[0]!=tick:
        p,q=env.parts[name].get_world_pose()
        st["tab_poses"][name]=(tick,np.asarray(p,float),rotation(q))
    _,p,R=st["tab_poses"][name]
    jaws=jaw_frame(env,st,other)
    channel=("keeper_ear","clamp1","clamp2").index(name)
    if channel:
        # The report is for one collider pair and all impulses act on collider 0.
        # Recover the sign onto the tab from the bearing face of the strongest
        # normal. Its friction anchors have the same collider order.
        if not points:
            return
        pt,normal=max(points,key=lambda sample: np.dot(sample[1],sample[1]))
        local=R.T@normal
        axis=int(np.argmax(np.abs(local)))
        sign=-1. if local[axis]*((np.asarray(pt)-p)@R)[axis]>0 else 1.
        points=(*points,*friction)
    for pt,impulse in points:
        x,y,z=(np.asarray(pt)-p)@R
        side=int((np.asarray(pt)-jaws[0])@jaws[1]>0) if jaws else 0
        loads=st["tab_impulses"][channel]
        if channel==0:
            if x>-.013 or abs(y-.0043)>.0025 or abs(z+.002)>.007:
                continue
            # Resolve the two possible ear bearing faces in the same frame.
            value=math.copysign(abs(float(R[:,1]@impulse)),y-.0043)
            loads.setdefault(other,[0.,0.])[side]+=value
        elif abs(z)<=.0018 and y<=.0055:
            # A side grip transmits vertical traction too. Integrate signed
            # moments about each candidate support before selecting the loaded
            # direction. Opposing impulses on the same jaw and wing cancel.
            vertical=sign*float(R[:,2]@impulse)
            for support,label,direction in (("backing_x","thrust",-1.),("return_x","return",1.)):
                offset=x-env.spec[support][channel-1]
                arm=abs(offset)-BACKING_HALF_M
                if arm>0:
                    key=other+"/"+label+("/left" if offset<0 else "/right")
                    loads.setdefault(key,[0.,0.])[side]+=direction*vertical*arm



def on_contact(env,a,b,points,friction=()):
    st=getattr(env,"_optic",None)
    if st is None:
        return
    for name in ("keeper_ear","clamp1","clamp2"):
        if name in (a,b):
            tab_contact(env,st,name,b if a==name else a,points,friction)
    for i,name in enumerate((*BUTTONS,*STOP_TONGUES)):
        if name not in (a,b):
            continue
        other=b if a==name else a
        jaws=jaw_frame(env,st,other)
        # Cap and stop are separate bodies. Resolve the axial normal onto
        # each face before taking the net component per jaw and other body.
        p,q=env.parts[name].get_world_pose()
        R=rotation(q)
        for pt,impulse in points:
            pt=np.asarray(pt)
            axial=float(R[:,2]@impulse)
            side=int((pt-jaws[0])@jaws[1]>0) if jaws else 0
            normal=math.copysign(abs(axial),(pt-p)@R[:,2])
            if i<2:
                # Static moment balance about the X hinge. Load directly over
                # the bearing bypasses the retaining pin. Opposite moments cancel.
                normal*=((pt-p)@R[:,1]-env.spec["cap_axis_y"][i])/PIN_ARM
            st["button_impulses"][i].setdefault(other,[0.,0.])[side]+=normal
    if "blank" in (a,b):
        # Exclude the two ground end flats and the supported land under each keeper shoe.
        # Point reports refer to this physics step. During a lift, the last
        # trace pose can be several millimetres behind the glass.
        tick=env.world.current_time_step_index
        if tick!=st["blank_tick"]:
            p,q=env.parts["blank"].get_world_pose()
            st["blank"]=(np.asarray(p,float),rotation(q))
            st["blank_tick"]=tick
        p,R=st["blank"]
        other=b if a=="blank" else a
        jaws=jaw_frame(env, st, other)
        for pt,impulse in points:
            x,y,z=(np.asarray(pt)-p)@R
            if y>0. and on_silver(x,z):
                # Bearing normals from both jaws on this plane point into the glass.
                normal=abs(float(R[:,1]@impulse))
                if normal:
                    st["silver"][other]=st["silver"].get(other,0.)+normal
                    st["silver_point"][other]=(float(x),float(z))
            if abs(x)>.01445 and -.0011<z<.0091:
                continue
            if abs(abs(x)-.012)<.0021 and abs(z+.007)<.0021:
                continue
            # The ground bevel starts at the rim of the polished plane.
            # Allow 0.05 mm at that boundary for contact-point resolution.
            if abs(z)>=.01173 or (abs(x)>=.01423 and abs(y)>=.00048):
                # The contact hook sorts body names. Orient each impulse onto
                # the glass before taking the net push from this body.
                st["edge_points"][other]=(float(x),float(z))
                push=np.asarray(impulse)
                local=R.T@push
                axis=int(np.argmax(np.abs(local)))
                if local[axis]*(x,y,z)[axis]>0:
                    push=-push
                side=0
                if jaws:
                    mid,closing_axis=jaws
                    side=int((np.asarray(pt)-mid)@closing_axis>0)
                if other not in st["load"]:
                    st["load"][other]=np.zeros((2,3))
                st["load"][other][side]+=push
    for i,name in enumerate(("stem1","stem2")):
        if name in (a,b) and points:
            stem_contact(env,st,i,name,b if a==name else a,points,friction)


def stem_contact(env,st,i,name,other,points,friction):
    p,q=env.parts[name].get_world_pose()
    R=rotation(q)
    rise=env.spec["head_rise"][i]
    # A report is one collider pair. Its strongest normal identifies the
    # loaded face. Tangential anchors use the same collider order.
    pt,normal=max(points,key=lambda pair: np.dot(pair[1],pair[1]))
    local=(np.asarray(pt)-p)@R
    local[2]-=rise
    direction=R.T@normal
    axis=int(np.argmax(np.abs(direction)))
    if axis==2:
        # Exposed horizontal faces are the lug tops and the slot floor.
        outward=1. if local[2]>-.006 else -1.
    elif axis==1 and local[2]>-.0041 and abs(local[1])>.0011:
        outward=local[1]-math.copysign(.002,local[1])
    else:
        outward=local[axis]
    sign=-1. if outward*direction[axis]>0 else 1.
    jaws=jaw_frame(env,st,other)
    root=st["root"][i]+[STEM_ARM,0.,rise]
    moments=st["mom"][i].setdefault(other,np.zeros((2,2)))
    for pt,impulse in (*points,*friction):
        side=int((np.asarray(pt)-jaws[0])@jaws[1]>0) if jaws else 0
        moments[side]+=sign*np.cross(np.asarray(pt)-root,impulse)[:2]


def runtime(env,poses):
    st=getattr(env,"_optic",None)
    if st is not None:
        return st
    drives={}
    for key,field in [(f"{k}{i}/Drive","linear") for i in (1,2) for k in ("Tip","Shoe","Clamp")]+[
        ("M2/KeeperGuide","linear"),("Flag/Drive","angular")]:
        drives[key]=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH+"/"+key),field).GetTargetPositionAttr()
    brakes=[]
    for i in (1,2):
        axle=UsdPhysics.RevoluteJoint(env.stage.GetPrimAtPath(f"{MECH}/M{i}/Drive"))
        brakes.append((axle.GetLowerLimitAttr(),axle.GetUpperLimitAttr()))
    st=env._optic={"brakes":brakes,"close_time":[None,None],"braked":[False,False],"drives":drives,"values":{},"previous":[0.,0.],"turn":[0.,0.],"locked":[False,False],
        "keeper":False,"down":False,"blank":poses["blank"],"root":[poses[f"stem{i}"][0]-[0,0,.014] for i in (1,2)],
        "spot":env.stage.GetPrimAtPath(ROOT+"/Spot").GetAttribute("xformOp:translate"),
        "spot_rotation":env.stage.GetPrimAtPath(ROOT+"/Spot").GetAttribute("xformOp:rotateXYZ"),
        "last_angle":None,"last_dot":None,"blank_tick":None,"jaw_tick":None,"load":{},"mom":[{},{}],
        "silver":{},"silver_point":{},"scuff":None,"blemish":env.stage.GetPrimAtPath(PARTS["blank"]+"/Blemish").GetAttribute("xformOp:translate"),
        "history":[],"peak":np.zeros(4),"pointers":[[
            (env.stage.GetPrimAtPath(PANEL+f"/{label}{i}").GetAttribute("xformOp:translate"),None)
            for i in range(4)] for label in ("Now","Peak")]}
    st.update(tab_poses={},tab_impulses=[{}, {}, {}], tab_history=[], tab_peak=np.zeros(3),
              tab_pointers=[[(env.stage.GetPrimAtPath(TAB_PANEL+f"/{label}{i}").GetAttribute("xformOp:translate"),None)
                             for i in range(3)] for label in ("Now","Peak")])
    st["edge_points"]={}
    st["chip"]=env.stage.GetPrimAtPath(PARTS["blank"]+"/EdgeChip").GetAttribute("xformOp:translate")
    st["optic_limits"]=LOAD_LIMITS.copy()
    st["optic_limits"][0]=env.spec["bevel_rating_N"]
    st["flag_limits"]=np.array([*env.spec["pin_rating_N"],STOP_LIMIT_N,STOP_LIMIT_N])
    st["optic_limits"][1:3]=env.spec["stem_rating_Nm"]
    st["tab_limits"]=TAB_LIMITS.copy()
    st["tab_limits"][0]=env.spec["ear_rating_N"]
    st["warned"]=[False]*6
    st["witnesses"]=[[UsdGeom.Imageable(env.stage.GetPrimAtPath(path+"/WhiteWitness"))
                      for path in (PARTS[body],panel+f"/Witness{gauge}")]
                     for body,panel,gauge in (("blank",PANEL,0),(BUTTONS[0],BUTTON_PANEL,0),
                                              (BUTTONS[1],BUTTON_PANEL,1))]
    for local,panel,index in ((PARTS["keeper_ear"],TAB_PANEL,0),
                              (ROOT+"/Mount1/StrainWindow",PANEL,1),(ROOT+"/Mount2/StrainWindow",PANEL,2)):
        st["witnesses"].append([UsdGeom.Imageable(env.stage.GetPrimAtPath(path+"/WhiteWitness"))
                                for path in (local,panel+f"/Witness{index}")])
    st.update(button_impulses=[{} for _ in range(4)],button_history=[],button_peak=np.zeros(4),
              stop_drives=[UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(f"{MECH}/{name}/StopLeaf"),"linear")
                           .GetTargetPositionAttr() for name in PLUNGERS],
              cap_joints=[UsdPhysics.RevoluteJoint(env.stage.GetPrimAtPath(f"{MECH}/{name}/CapPivot"))
                          for name in PLUNGERS],
              button_pointers=[[(env.stage.GetPrimAtPath(BUTTON_PANEL+f"/{label}{i}")
                                 .GetAttribute("xformOp:translate"),None) for i in range(4)]
                               for label in ("Now","Peak")])
    return st


def button_readings(st):
    pairs=[]
    for channel in st["button_impulses"]:
        pairs.append({body:round(30.*sum(map(abs,jaws)),7) for body,jaws in channel.items()})
        channel.clear()
    history=st["button_history"]
    history.append(pairs)
    if len(history)==3:
        for i,limit in enumerate(st["flag_limits"]):
            bodies=set().union(*(sample[i] for sample in history))
            sustained=max((median(sample[i].get(b,0.) for sample in history) for b in bodies),default=0.)
            if i<2:
                trip_witness(st,i+1,sustained,limit)
            if st["button_peak"][i]<=limit<sustained:
                if i<2:
                    pivot=st["cap_joints"][i]
                    UsdPhysics.DriveAPI(pivot.GetPrim(),"angular").GetMaxForceAttr().Set(0.)
                    pivot.GetLowerLimitAttr().Set(-92.)
                    pivot.GetUpperLimitAttr().Set(92.)
                else:
                    st["stop_drives"][i-2].Set(-.004)
            st["button_peak"][i]=max(st["button_peak"][i],sustained)
        history.pop(0)
    draw_pointers(st["button_pointers"],[max(c.values(),default=0.) for c in pairs],
                  st["button_peak"],st["flag_limits"])
    return pairs


def tab_readings(st):
    pairs=[]
    for i,channel in enumerate(st["tab_impulses"]):
        if i==0:
            readings={k:sum(map(abs,jaws)) for k,jaws in channel.items()}
        else:
            readings={k:sum(max(v,0.) for v in jaws) for k,jaws in channel.items()}
        pairs.append({k:round(30.*v,7) for k,v in readings.items() if v>0})
        channel.clear()
    history=st["tab_history"]
    history.append(pairs)
    if len(history)==3:
        for i in range(3):
            keys=set().union(*(sample[i] for sample in history))
            load=max((median(sample[i].get(k,0.) for sample in history) for k in keys),default=0.)
            st["tab_peak"][i]=max(st["tab_peak"][i],load)
        history.pop(0)
    draw_pointers(st["tab_pointers"],[max(c.values(),default=0.) for c in pairs],st["tab_peak"],st["tab_limits"])
    trip_witness(st,3,st["tab_peak"][0],st["tab_limits"][0])
    return pairs


def set_target(st,key,target):
    val=round(float(target),8)
    if val!=st["values"].get(key):
        st["drives"][key].Set(val)
        st["values"][key]=val


def extra_state(env):
    poses=measured(env)
    sp=env.spec
    st=runtime(env,poses)
    buttons=button_readings(st)
    tabs=tab_readings(st)
    damaged=st["tab_peak"]>st["tab_limits"]
    for k in range(2):
        i=k+1
        ang=yaw(poses[f"stem{i}"][1])
        st["turn"][k]+=(ang-st["previous"][k]+180)%360-180
        st["previous"][k]=ang
        close=poses[f"clamp{i}"][0][2] < Z+.003 and not damaged[i]
        st["locked"][k]=bool(close)
        set_target(st,f"Clamp{i}/Drive",-.0106 if close else .0006)
        set_target(st,f"Shoe{i}/Drive",-.010 if close else .0005)
        flex=poses[f"stem{i}"][0][1]-st["root"][k][1]
        if st["peak"][i]<=st["optic_limits"][i]:
            set_target(st,f"Tip{i}/Drive",sp["lead"][k]*st["turn"][k]/360.+flex)
        # The shoe first compresses the spring-supported tip; the brake then grips the
        # measured carrier angle at the end of take-up. Opening the tab frees it again.
        if not close:
            st["close_time"][k]=None
            if st["braked"][k]:
                lo,hi=st["brakes"][k]
                lo.Set(-6.)
                hi.Set(6.)
                st["braked"][k]=False
        elif st["close_time"][k] is None:
            st["close_time"][k]=float(env.world.current_time)
        elif not st["braked"][k] and float(env.world.current_time)-st["close_time"][k]>.30:
            a=yaw(poses[f"mirror{i}"][1])
            lo,hi=st["brakes"][k]
            lo.Set(a-.0005)
            hi.Set(a+.0005)
            st["braked"][k]=True
    h=keep_travel(poses)
    st["keeper"]=bool(h<.0045 and not damaged[0])
    set_target(st,"M2/KeeperGuide",-.011 if st["keeper"] else .001)
    R=poses["flag"][1]
    angle=math.degrees(math.atan2(R[2,1],R[1,1]))
    st["down"]=angle< -45
    set_target(st,"Flag/Drive",-95. if st["down"] else 5.)
    fit=seat(poses)
    # Sum the two jaws of one gripper. A fixture's reaction is a separate
    # contact pair and must not be added to the push that caused it.
    pair_loads={part:round(float(np.linalg.norm(impulses,axis=1).sum())*30,4)
                for part,impulses in st["load"].items()}
    bevel=max(pair_loads.values(),default=0.)
    bend=[{body:round(float(np.linalg.norm(jaws,axis=1).sum())*30,7)
           for body,jaws in channel.items()} for channel in st["mom"]]
    silver={k:round(v*30,7) for k,v in st["silver"].items()}
    st["silver"].clear()
    update_load_panel(st,pair_loads,bend,silver)
    target,spot,dot=optics(sp,poses,st["scuff"])
    xyz=(0.,0.,-1.) if dot is None else tuple(np.round(dot,7))
    if xyz!=st["last_dot"]:
        st["spot"].Set(Gf.Vec3d(*xyz))
        st["last_dot"]=xyz
    dot_angle=round(angle,3) if target=="near" else 0.
    if dot_angle!=st["last_angle"]:
        st["spot_rotation"].Set(Gf.Vec3f(dot_angle,0.,0.))
        st["last_angle"]=dot_angle
    witness=round(h*1000,4)
    row={**fit,"white_windows":list(st["warned"]),"button_pairs_N":buttons[:2],"stop_pairs_N":buttons[2:],"silver_pairs_N":silver,"tab_pairs":tabs,"witness_mm":witness,"keeper_closed":abs(witness)<=.45,
         "locked":list(st["braked"]),"clamps_open":not any(st["locked"]),
         "flag_deg":round(angle,3),"target":target,"spot_mm":spot,
         "adjust_deg":[round(v,3) for v in st["turn"]],"bevel_N":bevel,"bevel_pairs_N":pair_loads,"bend_pairs_Nm":bend,"bend_Nm":[max(ch.values(),default=0.) for ch in bend]}
    st["load"].clear()
    for ch in st["mom"]:
        ch.clear()
    st["row"]=row
    return row


def privileged_observation(env):
    poses=measured(env)
    st=env._optic
    row=st["row"]
    # Report the visible cap centres at bench readout resolution. At rest,
    # sub-micrometre transverse sag could otherwise identify the hidden hinge.
    hinge=poses["flag"][0]
    objects={}
    for k,(p,R) in poses.items():
        if k in STOP_TONGUES or k=="keeper_ear":
            continue
        if k in BUTTONS:
            p=hinge+np.round((p-hinge)/.0005)*.0005
        objects[k]={"pos":p.tolist(),"yaw_deg":yaw(R)}
    # Preserve the numeric out-of-seat reading expected by existing controllers.
    gaps=row["gaps_mm"] if row["front_out"] and all(row["pads_covered"]) else [99.]*3
    return {"objects":objects,"fixtures":{"comb_yaw_deg":env.spec["comb_yaw"],"blank_m":[.032,.0015,.024],
        "target":row["target"],"spot_mm":row["spot_mm"],"flag_deg":row["flag_deg"],
        "adjust_deg":row["adjust_deg"],"keeper_closed":row["keeper_closed"],"locked":row["locked"],
        "white_windows":list(st["warned"]),"gaps_mm":gaps}}


def name_of(p):
    if "/M2/Sill/" in p: return "mount2"
    if "/FlagGuide" in p: return "flag guide"
    if any("/"+n+"/Slide/" in p for n in PLUNGERS): return "flag striker"
    if "/Comb" in p: return "comb"
    if "/Mount1" in p: return "mount1"
    if "/Mount2" in p: return "mount2"
    if "/Tip" in p or "/Shoe" in p: return "mount hardware"
    if "/Bench" in p or "/Board" in p: return "bench"
    if "/Rail" in p: return "rail"
    return None


def public_inventory(open_set=True):
    return [{"id":"T00","form":"Franka Hand stock parallel fingers","stroke_mm":[0,80],"grip_force_limit_N":70},
            {"id":"printer","form":"3D printer at the tool station","notes":"Two prints, 60 simulated seconds each."}]


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()
